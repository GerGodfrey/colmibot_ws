"""Nodo alinear_aruco: inspección de un grupo de cajas marcado con un ArUco."""
import json
import math
import os
import time

import cv2
import rclpy
from aruco_opencv_msgs.msg import ArucoDetection
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

from colmibotbasics.alineacion import normalize_angle, plan_alignment
from colmibotbasics.box_detector import detect_boxes


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class AlinearAruco(Node):
    def __init__(self):
        super().__init__("alinear_aruco")

        p = self.declare_parameter
        self.marker_ids = list(p("marker_ids", [0, 1]).value)       # marcadores = puntos de inspección
        self.target_distance = p("target_distance", 0.35).value       # m, cámara-marcador
        self.camera_offset = p("camera_offset", 0.056).value          # m, base_link -> cámara (URDF)
        self.camera_pitch = p("camera_pitch", 0.106).value            # rad, inclinación (URDF)
        self.tol_position = p("tol_position", 0.015).value            # m
        self.tol_angle = math.radians(p("tol_angle_deg", 3.0).value)  # rad
        self.max_intentos = p("max_intentos", 5).value
        self.muestras = p("muestras", 3).value                        # detecciones a promediar
        self.max_linear = p("max_linear", 0.06).value                 # m/s
        self.max_angular = p("max_angular", 0.4).value                # rad/s
        # Minimos para vencer la zona muerta de los motores y tolerancias al moverse.
        # Gazebo: 0.02 m/s, 0.08 rad/s, 5 mm, 1.5 grados. Robot real: mas altos.
        self.min_linear = p("min_linear", 0.02).value                 # m/s
        self.min_angular = p("min_angular", 0.08).value               # rad/s
        self.tol_mover = p("tol_mover", 0.005).value                  # m
        self.tol_giro_mover = math.radians(p("tol_giro_mover_deg", 1.5).value)
        # Cámara a 1.25 m: ve el grupo completo (1 m de ancho, 0.60 m de alto).
        # Más cerca no alcanza la fila de arriba (la cámara está a 13.8 cm, 6° hacia abajo).
        self.distancia_foto = p("distancia_foto", 1.25).value         # m, cámara-cajas para la foto
        self.velocidad_traslado = p("velocidad_traslado", 0.12).value # m/s al retroceder y regresar
        self.regresar = p("regresar", True).value                     # volver a la pose inicial
        self.auto_start = p("auto_start", True).value                 # empezar al ver un marcador
        self.foto_en_fallo = p("foto_en_fallo", False).value          # tomar foto aunque agote intentos
        self.foto_dir = os.path.expanduser(p("foto_dir", "~/colmibot_fotos").value)
        cmd_topic = p("cmd_vel_topic", "/cmd_vel").value
        foto_topic = p("foto_topic", "/inspeccion/foto").value         # para box_detector u otros

        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.foto_pub = self.create_publisher(Image, foto_topic, 10)
        self.resultado_pub = self.create_publisher(String, "/inspeccion/resultado", 10)
        self.estado_pub = self.create_publisher(String, "~/estado", 10)
        self.create_subscription(ArucoDetection, "/aruco_detections", self.on_detection, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(Image, "/camera/image_raw", self.on_image, qos_profile_sensor_data)
        self.create_service(Trigger, "~/iniciar", self.on_iniciar)

        self.bridge = CvBridge()
        self.odom = None            # (x, y, yaw)
        self.last_image = None
        self.ultimo_visto = {}      # id -> (stamp_s, marker)
        self.estado = "BUSCANDO"
        self.marker_id = None
        self.alineado_id = None     # último marcador ya inspeccionado (no se repite solo)
        self.muestras_buf = []
        self.intento = 0
        self.medir_desde = 0.0
        self.meta = None            # (x, y, yaw) en el frame de odom
        self.paso = None
        self.al_llegar = None       # qué hacer al terminar un movimiento
        self.velocidad = self.max_linear
        self.inicio = None          # pose (x, y, yaw) donde empezó la inspección
        self.foto_desde = 0.0
        self.aviso_reloj = False

        self.create_timer(0.05, self.loop)  # 20 Hz, con el reloj de Gazebo si use_sim_time
        self.get_logger().info(
            f"Esperando marcadores {self.marker_ids}; publicando velocidades en {cmd_topic}")

    # ------------------------------------------------------------------ callbacks
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))

    def on_image(self, msg):
        self.last_image = msg

    def on_detection(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if abs(self.now_s() - stamp) > 60.0 and not self.aviso_reloj:
            self.aviso_reloj = True
            self.get_logger().warn(
                "El reloj del nodo y el de las imágenes difieren más de 60 s: "
                "¿falta '--ros-args -p use_sim_time:=true'?")
        for m in msg.markers:
            if m.marker_id not in self.marker_ids:
                continue
            self.ultimo_visto[m.marker_id] = (stamp, m)
            if self.estado == "MIDIENDO" and m.marker_id == self.marker_id and stamp >= self.medir_desde:
                self.muestras_buf.append(m)

    def on_iniciar(self, request, response):
        visibles = self.marcadores_visibles()
        if not visibles:
            response.success, response.message = False, "No veo ningún marcador conocido"
            return response
        self.empezar(visibles[0])
        response.success, response.message = True, f"Alineando con el marcador {visibles[0]}"
        return response

    # ------------------------------------------------------------------ lógica
    def marcadores_visibles(self, max_age=1.0):
        now = self.now_s()
        return [i for i, (stamp, _) in self.ultimo_visto.items() if now - stamp <= max_age]

    def set_estado(self, estado, detalle=""):
        if estado != self.estado or detalle:
            self.get_logger().info(f"{estado} {detalle}".strip())
        self.estado = estado
        self.estado_pub.publish(String(data=estado))

    def empezar(self, marker_id):
        self.marker_id = marker_id
        self.intento = 0
        self.inicio = self.odom     # para regresar aquí al final
        self.iniciar_medicion()

    def iniciar_medicion(self):
        self.stop()
        self.muestras_buf = []
        # Medir solo con imágenes tomadas 0.5 s después de detenerse (robot quieto).
        self.medir_desde = self.now_s() + 0.5
        self.medir_limite = self.now_s() + 8.0
        self.set_estado("MIDIENDO", f"marcador {self.marker_id}, intento {self.intento + 1}")

    def loop(self):
        if self.odom is None:
            return
        if self.estado == "BUSCANDO":
            visibles = [i for i in self.marcadores_visibles() if i != self.alineado_id]
            if self.auto_start and visibles:
                self.empezar(visibles[0])
        elif self.estado == "MIDIENDO":
            self.medir()
        elif self.estado in ("MOVIENDO", "RETROCEDIENDO", "REGRESANDO"):
            self.mover()
        elif self.estado == "FOTO":
            self.esperar_foto()

    def medir(self):
        if len(self.muestras_buf) < self.muestras:
            if self.now_s() > self.medir_limite:
                self.abortar(f"perdí el marcador {self.marker_id}")
            return

        n = len(self.muestras_buf)
        pos = [sum(getattr(m.pose.position, a) for m in self.muestras_buf) / n for a in "xyz"]
        q = self.muestras_buf[-1].pose.orientation   # cuaterniones: se usa la última muestra
        plan = plan_alignment(pos, (q.x, q.y, q.z, q.w), self.target_distance,
                              self.camera_offset, self.camera_pitch)
        self.get_logger().info(
            f"medición: distancia {plan.distance:.3f} m, ángulo {math.degrees(plan.facing):+.1f}°, "
            f"falta mover {plan.offset * 100:.1f} cm y girar {math.degrees(plan.goal_yaw):+.1f}°")

        if plan.offset < self.tol_position and abs(plan.goal_yaw) < self.tol_angle:
            self.terminar(plan)
            return
        self.intento += 1
        if self.intento > self.max_intentos:
            self.abortar(f"no logré alinearme en {self.max_intentos} intentos")
            return

        self.ir_a(self.a_odom(plan.goal_f, plan.goal_l, plan.goal_yaw),
                  "MOVIENDO", self.max_linear, self.iniciar_medicion)

    def a_odom(self, f, l, dyaw):
        """Pose relativa al robot (adelante, izquierda, giro) -> pose en el frame de odom."""
        x0, y0, yaw0 = self.odom
        return (x0 + f * math.cos(yaw0) - l * math.sin(yaw0),
                y0 + f * math.sin(yaw0) + l * math.cos(yaw0),
                normalize_angle(yaw0 + dyaw))

    def ir_a(self, meta, estado, velocidad, al_llegar):
        """Girar hacia la meta -> avanzar (o retroceder) -> girar a la orientación final."""
        x, y, _ = self.odom
        lejos = math.hypot(meta[0] - x, meta[1] - y) >= 0.005
        self.meta, self.velocidad, self.al_llegar = meta, velocidad, al_llegar
        self.paso = "GIRAR_HACIA_META" if lejos else "GIRAR_FINAL"
        self.set_estado(estado)

    def mover(self):
        x, y, yaw = self.odom
        gx, gy, gyaw = self.meta
        cmd = Twist()

        if self.paso == "GIRAR_HACIA_META":
            # Apuntar hacia la meta; si está atrás, apuntar de espaldas y retroceder.
            rumbo = math.atan2(gy - y, gx - x)
            err = normalize_angle(rumbo - yaw)
            if abs(err) > math.pi / 2:
                err = normalize_angle(err - math.pi)
            if abs(err) < self.tol_giro_mover:
                self.paso = "AVANZAR"
            else:
                cmd.angular.z = self.limitar(1.5 * err, self.max_angular, self.min_angular)

        elif self.paso == "AVANZAR":
            # Distancia restante proyectada sobre la dirección actual (negativa = retroceder).
            resto = (gx - x) * math.cos(yaw) + (gy - y) * math.sin(yaw)
            if abs(resto) < self.tol_mover:
                self.paso = "GIRAR_FINAL"
            else:
                cmd.linear.x = self.limitar(1.0 * resto, self.velocidad, self.min_linear)

        elif self.paso == "GIRAR_FINAL":
            err = normalize_angle(gyaw - yaw)
            if abs(err) < self.tol_giro_mover:
                self.stop()
                self.al_llegar()
                return
            cmd.angular.z = self.limitar(1.5 * err, self.max_angular, self.min_angular)

        self.cmd_pub.publish(cmd)

    def terminar(self, plan):
        """Alineado con el marcador: retroceder en línea recta hasta distancia_foto."""
        self.stop()
        self.alineado_id = self.marker_id
        self.get_logger().info(
            f"ALINEADO con el marcador {self.marker_id} a {plan.distance:.3f} m, "
            f"ángulo {math.degrees(plan.facing):+.1f}°")
        atras = self.distancia_foto - plan.distance
        self.ir_a(self.a_odom(-atras, 0.0, 0.0), "RETROCEDIENDO",
                  self.velocidad_traslado, self.empezar_foto)

    def empezar_foto(self):
        # Usar solo una imagen tomada 1 s después de detenerse (sin movimiento).
        self.foto_desde = self.now_s() + 1.0
        self.foto_limite = self.now_s() + 10.0
        self.set_estado("FOTO", f"a {self.distancia_foto:.2f} m de las cajas")

    def esperar_foto(self):
        img = self.last_image
        listo = img is not None and (
            img.header.stamp.sec + img.header.stamp.nanosec * 1e-9 >= self.foto_desde)
        if not listo and self.now_s() < self.foto_limite:
            return
        if listo:
            self.tomar_foto()
        else:
            self.get_logger().warn("No llegó una imagen nueva para la foto")
        if self.regresar and self.inicio is not None:
            self.ir_a(self.inicio, "REGRESANDO", self.velocidad_traslado, self.fin)
        else:
            self.fin()

    def fin(self):
        self.stop()
        self.set_estado("LISTO", f"inspección del marcador {self.marker_id} terminada")
        self.estado = "BUSCANDO"   # en espera de otro marcador o de ~/iniciar

    def abortar(self, motivo):
     """Falla la inspección: toma foto de respaldo si está habilitada o regresa."""
     self.stop()
     self.alineado_id = self.marker_id   # con auto_start, no reintentar este marcador solo
     self.get_logger().warn(f"ERROR {motivo}")
     if self.foto_en_fallo and self.marker_id in self.ultimo_visto:
         _, m = self.ultimo_visto[self.marker_id]
         dist_actual = math.hypot(m.pose.position.x, m.pose.position.z)
         atras = max(0.0, self.distancia_foto - dist_actual)
         self.get_logger().info("Tomando foto de respaldo desde la posición actual...")
         self.ir_a(self.a_odom(-atras, 0.0, 0.0), "RETROCEDIENDO",
                   self.velocidad_traslado, self.empezar_foto)
         return
     if self.regresar and self.inicio is not None:
         self.ir_a(self.inicio, "REGRESANDO", self.velocidad_traslado, self.fin_fallo)
     else:
         self.fin_fallo()

    def fin_fallo(self):
        self.stop()
        self.set_estado("FALLO", f"inspección del marcador {self.marker_id} sin foto")
        self.estado = "BUSCANDO"

    def tomar_foto(self):
        if self.last_image is None:
            self.get_logger().warn("No hay imagen de la cámara para la foto")
            return
        # Publicar la foto: box_detector (image_topic:=/inspeccion/foto) la procesa
        # y muestra sus ventanas; cualquier otro nodo también puede suscribirse.
        self.foto_pub.publish(self.last_image)

        frame = self.bridge.imgmsg_to_cv2(self.last_image, desired_encoding="bgr8")
        anotada, _, cajas = detect_boxes(frame)
        os.makedirs(self.foto_dir, exist_ok=True)
        base = os.path.join(self.foto_dir, f"pc_{self.marker_id}_{time.strftime('%Y%m%d_%H%M%S')}")
        cv2.imwrite(base + ".png", frame)
        cv2.imwrite(base + "_cajas.png", anotada)
        resumen = [(c["center"], c["score"]) for c in cajas]
        self.get_logger().info(f"Foto: {base}.png — {len(cajas)} caja(s): {resumen}")
        # Resultado para el panel u otros nodos (JSON en un String)
        self.resultado_pub.publish(String(data=json.dumps({
            "marker_id": self.marker_id, "cajas": len(cajas), "foto": base + ".png"})))

    # ------------------------------------------------------------------ utilidades
    @staticmethod
    def limitar(valor, maximo, minimo):
        """Satura a ±maximo y asegura un mínimo para vencer la fricción."""
        valor = max(-maximo, min(maximo, valor))
        if 0 < abs(valor) < minimo:
            valor = math.copysign(minimo, valor)
        return valor

    def stop(self):
        self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = AlinearAruco()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
