import math
import os
import time
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger


def normalizar_angulo(angulo):
    while angulo > math.pi:
        angulo -= 2.0 * math.pi
    while angulo < -math.pi:
        angulo += 2.0 * math.pi
    return angulo


def quaternion_a_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class RutaEscenario1(Node):
    def __init__(self):
        super().__init__('ruta_escenario1')

        # Pose inicial en el mundo (coincide con gazebo_escenario1.launch.py)
        self.spawn_x = 6.5
        self.spawn_y = 4.5
        self.spawn_yaw = -1.5708

        # Formato: (wp_x, wp_y, objetivo_xy, ticks_tarea, usar_aruco)
        self.waypoints = [
            (6.5,    3.05, None, 0, False),                 # 1. Salir al pasillo superior
            (0.55,   3.05, (0.55, 4.35), 60, True),         # 2. Punto amarillo 1 (ArUco 0 - grupo_sup_4)
            (-6.0,   3.05, None, 0, False),                 # 3. Recorrer pasillo superior (caja roja 1)
            (-6.0,  -3.05, None, 0, False),                 # 4. Bajar por pasillo izquierdo
            (-3.05, -3.05, None, 0, False),                 # 5. Entrar al pasillo central
            (-3.05, -1.20, (-4.35, -1.20), 60, True),       # 6. Punto amarillo 2 (ArUco 1 - grupo_isla1_2)
            (-3.05,  3.05, None, 0, False),                 # 7. Subir por pasillo central
            (-0.10,  3.05, None, 0, False),                 # 8. Cruzar al pasillo de Empaquetamiento
            (-0.10,  0.00, (2.00, 0.00), 60, False),        # 9. Punto verde: foto a Zona de Empaquetamiento (+X)
            (-0.10, -3.05, None, 0, False),                 # 10. Bajar al pasillo inferior
            (-3.0,  -3.05, None, 0, False),                 # 11. Regresar a la izquierda
            (0.80,  -3.05, (0.80, -4.35), 60, True),        # 12. Punto amarillo 3 (ArUco 2 - grupo_inf_4, tras caja roja 2)
            (7.2,   -3.05, None, 0, False),                 # 13. Salir hacia la derecha
        ]

        self.indice_wp = 0
        self.estado = 'GIRAR'
        self.contador_pausa = 0
        self.contador_tarea = 0
        self.foto_tomada_en_tarea = False

        # Sensores y odometria
        self.odom_recibida = False
        self.imu_recibida = False
        self.imu_yaw_inicial = None
        self.yaw = self.spawn_yaw

        self.odom_x_prev = None
        self.odom_y_prev = None
        self.x = self.spawn_x
        self.y = self.spawn_y

        self.obstaculo_detectado = False
        self.distancia_min_tof = 4.0
        self.ultima_imagen = None
        self.bridge = CvBridge()

        # Parametros de inspeccion con ArUco
        self.inspeccion_aruco = self.declare_parameter('inspeccion_aruco', True).value
        servicio = self.declare_parameter('servicio_inspeccion', '/alinear_aruco/iniciar').value
        topico_estado = self.declare_parameter('estado_inspeccion', '/alinear_aruco/estado').value
        self.timeout_inspeccion = self.declare_parameter('timeout_inspeccion', 300.0).value
        self.inspeccion_cli = self.create_client(Trigger, servicio)
        self.create_subscription(String, topico_estado, self.inspeccion_callback, 10)
        self.inspeccion_aceptada = False
        self.contador_inspeccion = 0
        self.ticks_tarea_actual = 0

        # Estado de la ruta para panel_inspeccion
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.estado_pub = self.create_publisher(String, '/ruta/estado', latched)
        self.estado_publicado = None

        # Publicador de velocidad y suscriptores
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(LaserScan, '/tof/center/scan', self.tof_callback, 10)
        self.create_subscription(Image, '/camera/image_raw', self.camara_callback, 10)

        self.timer = self.create_timer(0.05, self.ciclo_control)
        self.get_logger().info('Nodo ruta_escenario1 iniciado.')

    def imu_callback(self, msg):
        yaw_crudo = quaternion_a_yaw(msg.orientation)
        if self.imu_yaw_inicial is None:
            self.imu_yaw_inicial = yaw_crudo
        delta_yaw = normalizar_angulo(yaw_crudo - self.imu_yaw_inicial)
        self.yaw = normalizar_angulo(self.spawn_yaw + delta_yaw)
        self.imu_recibida = True

    def odom_callback(self, msg):
        if not self.imu_recibida:
            return

        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y

        if self.odom_x_prev is None:
            self.odom_x_prev = ox
            self.odom_y_prev = oy
            self.odom_recibida = True
            return

        dx_odom = ox - self.odom_x_prev
        dy_odom = oy - self.odom_y_prev
        paso = math.hypot(dx_odom, dy_odom)

        oyaw = quaternion_a_yaw(msg.pose.pose.orientation)
        direccion = math.cos(math.atan2(dy_odom, dx_odom) - oyaw) if paso > 1e-5 else 1.0
        signo = 1.0 if direccion >= 0 else -1.0

        self.x += signo * paso * math.cos(self.yaw)
        self.y += signo * paso * math.sin(self.yaw)

        self.odom_x_prev = ox
        self.odom_y_prev = oy
        self.odom_recibida = True

    def tof_callback(self, msg):
        validos = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        if validos:
            self.distancia_min_tof = min(validos)

    def camara_callback(self, msg):
        self.ultima_imagen = msg

    def guardar_foto_empaquetamiento(self):
        if self.ultima_imagen is None:
            self.get_logger().warn('No hay imagen disponible para foto de empaquetamiento.')
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(self.ultima_imagen, desired_encoding='bgr8')
            carpeta = os.path.expanduser('~/colmibot_fotos')
            os.makedirs(carpeta, exist_ok=True)
            ts = time.strftime('%Y%m%d_%H%M%S')
            ruta_foto = os.path.join(carpeta, f'zona_empaquetamiento_{ts}.png')
            cv2.imwrite(ruta_foto, frame)
            self.get_logger().info(f'Foto de zona de empaquetamiento guardada: {ruta_foto}')
        except Exception as exc:
            self.get_logger().error(f'Error al guardar foto de empaquetamiento: {exc}')

    def avanzar_siguiente_waypoint(self):
        self.indice_wp += 1
        if self.indice_wp >= len(self.waypoints):
            self.estado = 'FIN'
            self.get_logger().info('Ruta completada con exito.')
        else:
            self.estado = 'GIRAR'

    def iniciar_inspeccion(self, ticks_tarea):
        self.ticks_tarea_actual = ticks_tarea
        if not self.inspeccion_cli.service_is_ready():
            self.get_logger().warn('alinear_aruco no disponible: esperando en punto...')
            self.empezar_tarea()
            return
        self.estado = 'INSPECCION'
        self.inspeccion_aceptada = False
        self.contador_inspeccion = int(self.timeout_inspeccion / 0.05)
        self.cmd_pub.publish(Twist())
        self.get_logger().info('Punto de control: pidiendo alineacion a alinear_aruco...')
        self.inspeccion_cli.call_async(Trigger.Request()).add_done_callback(self.respuesta_inspeccion)

    def respuesta_inspeccion(self, future):
        if self.estado != 'INSPECCION':
            return
        res = future.result()
        if res is not None and res.success:
            self.inspeccion_aceptada = True
            self.get_logger().info(f'alinear_aruco: {res.message}')
        else:
            motivo = res.message if res is not None else 'sin respuesta'
            self.get_logger().warn(f'alinear_aruco no inicio ({motivo}): esperando en punto...')
            self.empezar_tarea()

    def inspeccion_callback(self, msg):
        if self.estado == 'INSPECCION' and self.inspeccion_aceptada and msg.data in ('LISTO', 'FALLO'):
            self.get_logger().info(f'Inspeccion terminada ({msg.data}). Continuando ruta...')
            self.avanzar_siguiente_waypoint()

    def empezar_tarea(self):
        self.estado = 'TAREA'
        self.contador_tarea = self.ticks_tarea_actual
        self.foto_tomada_en_tarea = False

    def publicar_estado(self):
        texto = f'{self.estado} wp={self.indice_wp + 1}'
        if texto != self.estado_publicado:
            self.estado_publicado = texto
            self.estado_pub.publish(String(data=texto))

    def ciclo_control(self):
        self.publicar_estado()
        if not (self.odom_recibida and self.imu_recibida) or self.estado == 'FIN':
            return

        if self.estado == 'INSPECCION':
            self.contador_inspeccion -= 1
            if self.contador_inspeccion <= 0:
                self.get_logger().warn('Timeout de inspeccion. Continuando ruta...')
                self.avanzar_siguiente_waypoint()
            return

        cmd = Twist()

        if self.obstaculo_detectado:
            self.cmd_pub.publish(cmd)
            return

        objetivo_x, objetivo_y, caja_xy, ticks_tarea, usar_aruco = self.waypoints[self.indice_wp]
        dx = objetivo_x - self.x
        dy = objetivo_y - self.y
        distancia = math.hypot(dx, dy)
        angulo_deseado = math.atan2(dy, dx)
        error_angular = normalizar_angulo(angulo_deseado - self.yaw)

        if self.estado == 'GIRAR':
            if abs(error_angular) > 0.025:
                vel_angular = max(min(1.4 * error_angular, 0.55), -0.55)
                if abs(vel_angular) < 0.20:
                    vel_angular = 0.20 if vel_angular > 0 else -0.20
                cmd.angular.z = vel_angular
            else:
                self.estado = 'PAUSA'
                self.contador_pausa = 5
                self.get_logger().info(
                    f'Alineado (IMU) hacia WP {self.indice_wp + 1}: ({objetivo_x}, {objetivo_y})'
                )

        elif self.estado == 'PAUSA':
            if self.contador_pausa > 0:
                self.contador_pausa -= 1
            else:
                self.estado = 'AVANZAR'

        elif self.estado == 'AVANZAR':
            tolerancia = 0.04 if caja_xy is not None else 0.07
            if distancia > tolerancia:
                if abs(error_angular) > 0.21:
                    self.estado = 'GIRAR'
                else:
                    cmd.linear.x = min(0.30, max(0.14, 0.55 * distancia))
                    cmd.angular.z = max(min(1.5 * error_angular, 0.35), -0.35)
            else:
                self.get_logger().info(
                    f'Waypoint {self.indice_wp + 1} alcanzado en ({self.x:.2f}, {self.y:.2f})'
                )
                if caja_xy is not None:
                    self.estado = 'GIRAR_A_OBJETIVO'
                else:
                    self.avanzar_siguiente_waypoint()

        elif self.estado == 'GIRAR_A_OBJETIVO':
            obj_x, obj_y = caja_xy
            angulo_objetivo = math.atan2(obj_y - self.y, obj_x - self.x)
            error_obj = normalizar_angulo(angulo_objetivo - self.yaw)

            if abs(error_obj) > 0.025:
                vel_angular = max(min(1.4 * error_obj, 0.55), -0.55)
                if abs(vel_angular) < 0.20:
                    vel_angular = 0.20 if vel_angular > 0 else -0.20
                cmd.angular.z = vel_angular
            else:
                if ticks_tarea > 0 and usar_aruco and self.inspeccion_aruco:
                    self.iniciar_inspeccion(ticks_tarea)
                    return
                if ticks_tarea > 0:
                    self.ticks_tarea_actual = ticks_tarea
                    self.empezar_tarea()
                    self.get_logger().info(
                        f'Camara apuntando a {caja_xy}. Tomando foto sin ArUco...'
                    )
                else:
                    self.avanzar_siguiente_waypoint()

        elif self.estado == 'TAREA':
            if self.contador_tarea > 0:
                if not self.foto_tomada_en_tarea and not usar_aruco and self.contador_tarea <= (self.ticks_tarea_actual // 2):
                    self.foto_tomada_en_tarea = True
                    self.guardar_foto_empaquetamiento()
                self.contador_tarea -= 1
            else:
                self.get_logger().info('Tarea completada. Continuando ruta...')
                self.avanzar_siguiente_waypoint()

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    nodo = RutaEscenario1()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.cmd_pub.publish(Twist())
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()