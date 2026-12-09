import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, LaserScan, Image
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


class RutaEscenarioLab(Node):
    def __init__(self):
        super().__init__('ruta_escenarioLab')

        # Pose inicial en el mundo (coincide con gazebo_escenarioLab.launch.py)
        self.spawn_x = 5.50
        self.spawn_y = 0.25
        self.spawn_yaw = -1.5708

        # Formato de waypoint: (wp_x, wp_y, objetivo_xy, ticks_tarea)
        # A 20 Hz (0.05 s por ciclo): 60 ticks = 3.0 segundos detenido
        self.waypoints = [
            # 1. Salir del almacen al centro del pasillo (Y = -0.25)
            (5.50, -0.25, None, 0),

            # 2. Detenerse frente al Grupo 2 de cajas, apuntar camara y esperar 3s
            (3.00, -0.25, (3.00, 0.35), 60),

            # 3. Detenerse frente al Grupo 1 de cajas, apuntar camara y esperar 3s
            (0.50, -0.25, (0.50, 0.35), 60),

            # 4. Avanzar al final del pasillo (margen de 25 cm antes de X=0.0 para girar)
            (0.25, -0.25, None, 0),

            # 5. Regresar en linea recta hasta la entrada del almacen sin detenerse en cajas
            (5.50, -0.25, None, 0),

            # 6. Entrar al almacen y girar hacia el sur (5.50, -1.00) para quedar como al inicio
            (5.50,  0.25, (5.50, -1.00), 0),
        ]

        self.indice_wp = 0
        self.estado = 'GIRAR'  # 'GIRAR', 'PAUSA', 'AVANZAR', 'GIRAR_A_OBJETIVO', 'TAREA', 'INSPECCION', 'FIN'
        self.contador_pausa = 0
        self.contador_tarea = 0

        # Variables de estado de sensores
        self.odom_recibida = False
        self.imu_recibida = False
        self.imu_yaw_inicial = None
        self.yaw = self.spawn_yaw

        self.odom_x_prev = None
        self.odom_y_prev = None
        self.x = self.spawn_x
        self.y = self.spawn_y

        # Banderas listas para futuras integraciones (camara / ToF)
        self.obstaculo_detectado = False
        self.distancia_min_tof = 4.0

        # Inspeccion con ArUco en los puntos de control (Elena). Apagada por defecto:
        # la ruta se comporta igual que antes (espera ticks_tarea quieta).
        # Encendida: en vez de esperar, llama a alinear_aruco (~/iniciar), deja de
        # publicar velocidades (para no pelear /cmd_vel_auto con alinear_aruco) y
        # sigue cuando alinear_aruco publica LISTO o FALLO en ~/estado.
        self.inspeccion_aruco = self.declare_parameter('inspeccion_aruco', False).value
        servicio = self.declare_parameter('servicio_inspeccion', '/alinear_aruco/iniciar').value
        topico_estado = self.declare_parameter('estado_inspeccion', '/alinear_aruco/estado').value
        # Limite en segundos de reloj real (el timer no usa el reloj de la simulacion)
        self.timeout_inspeccion = self.declare_parameter('timeout_inspeccion', 300.0).value
        self.inspeccion_cli = self.create_client(Trigger, servicio)

        # Velocidades de avance (m/s). Los valores por defecto son los de Gazebo.
        # En el robot real colmibot_real.launch.py los sube: con menos de ~0.09 m/s
        # los motores no tienen fuerza para avanzar (lazo abierto, sin PID).
        self.vel_min = float(self.declare_parameter('vel_lineal_min', 0.10).value)
        self.vel_max = float(self.declare_parameter('vel_lineal_max', 0.25).value)
        # Correccion de rumbo al avanzar (rad/s). Mucha correccion frena la llanta
        # de adentro y en el robot real esa llanta se queda sin fuerza.
        self.correccion_max = float(self.declare_parameter('correccion_max', 0.35).value)
        self.create_subscription(String, topico_estado, self.inspeccion_callback, 10)
        self.inspeccion_aceptada = False
        self.contador_inspeccion = 0
        self.ticks_tarea_actual = 0

        # Estado de la ruta para otros nodos (inspector de Ger): "<ESTADO> wp=<n>".
        # transient_local: quien se suscriba tarde recibe el ultimo valor.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.estado_pub = self.create_publisher(String, '/ruta/estado', latched)
        self.estado_publicado = None

        # Publicador y suscriptores
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(LaserScan, '/tof/center/scan', self.tof_callback, 10)
        self.create_subscription(Image, '/camera/image_raw', self.camara_callback, 10)

        # Bucle de control a 20 Hz
        self.timer = self.create_timer(0.05, self.ciclo_control)
        self.get_logger().info('Nodo ruta_escenarioLab iniciado (modo fusion IMU + Odometria).')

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

        # Distancia recorrida en el ultimo paso segun encoders
        dx_odom = ox - self.odom_x_prev
        dy_odom = oy - self.odom_y_prev
        paso = math.hypot(dx_odom, dy_odom)

        # Detectar si el movimiento fue hacia adelante o hacia atras respecto al yaw de odom
        oyaw = quaternion_a_yaw(msg.pose.pose.orientation)
        direccion = math.cos(math.atan2(dy_odom, dx_odom) - oyaw) if paso > 1e-5 else 1.0
        signo = 1.0 if direccion >= 0 else -1.0

        # Proyectar el avance usando el rumbo real de la IMU (evita deriva angular)
        self.x += signo * paso * math.cos(self.yaw)
        self.y += signo * paso * math.sin(self.yaw)

        self.odom_x_prev = ox
        self.odom_y_prev = oy
        self.odom_recibida = True

    def tof_callback(self, msg):
        validos = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        if validos:
            self.distancia_min_tof = min(validos)
        # En el futuro se puede activar:
        # self.obstaculo_detectado = (self.distancia_min_tof < 0.35)

    def camara_callback(self, msg):
        # Espacio reservado para procesamiento de vision o captura de fotos
        pass

    def avanzar_siguiente_waypoint(self):
        self.indice_wp += 1
        if self.indice_wp >= len(self.waypoints):
            self.estado = 'FIN'
            self.get_logger().info('Ruta completada con exito. Robot en posicion inicial.')
        else:
            self.estado = 'GIRAR'

    # ---------- Inspeccion con ArUco ----------
    def iniciar_inspeccion(self, ticks_tarea):
        self.ticks_tarea_actual = ticks_tarea
        if not self.inspeccion_cli.service_is_ready():
            self.get_logger().warn('alinear_aruco no esta disponible: espero quieta como antes')
            self.empezar_tarea()
            return
        self.estado = 'INSPECCION'
        self.inspeccion_aceptada = False
        self.contador_inspeccion = int(self.timeout_inspeccion / 0.05)
        self.cmd_pub.publish(Twist())
        self.get_logger().info('Punto de control: pidiendo inspeccion a alinear_aruco...')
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
            self.get_logger().warn(f'alinear_aruco no inicio ({motivo}): espero quieta como antes')
            self.empezar_tarea()

    def inspeccion_callback(self, msg):
        if self.estado == 'INSPECCION' and self.inspeccion_aceptada and msg.data in ('LISTO', 'FALLO'):
            self.get_logger().info(f'Inspeccion terminada ({msg.data}). Continuando ruta...')
            self.avanzar_siguiente_waypoint()

    def empezar_tarea(self):
        self.estado = 'TAREA'
        self.contador_tarea = self.ticks_tarea_actual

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
            # alinear_aruco maneja el robot: no publicar nada aqui
            self.contador_inspeccion -= 1
            if self.contador_inspeccion <= 0:
                self.get_logger().warn('La inspeccion tardo demasiado. Continuando ruta...')
                self.avanzar_siguiente_waypoint()
            return

        cmd = Twist()

        if self.obstaculo_detectado:
            self.cmd_pub.publish(cmd)
            return

        objetivo_x, objetivo_y, caja_xy, ticks_tarea = self.waypoints[self.indice_wp]
        dx = objetivo_x - self.x
        dy = objetivo_y - self.y
        distancia = math.hypot(dx, dy)
        angulo_deseado = math.atan2(dy, dx)
        error_angular = normalizar_angulo(angulo_deseado - self.yaw)

        if self.estado == 'GIRAR':
            if abs(error_angular) > 0.025:  # Tolerancia ~1.4 grados con IMU
                vel_angular = max(min(1.4 * error_angular, 0.55), -0.55)
                if abs(vel_angular) < 0.20:
                    vel_angular = 0.20 if vel_angular > 0 else -0.20
                cmd.angular.z = vel_angular
            else:
                self.estado = 'PAUSA'
                self.contador_pausa = 5  # 0.25 s de estabilizacion antes de avanzar
                self.get_logger().info(
                    f'Alineado (IMU) hacia WP {self.indice_wp + 1}: ({objetivo_x}, {objetivo_y})'
                )

        elif self.estado == 'PAUSA':
            if self.contador_pausa > 0:
                self.contador_pausa -= 1
            else:
                self.estado = 'AVANZAR'

        elif self.estado == 'AVANZAR':
            if distancia > 0.035:  # Precision de 3.5 cm para el pasillo de 50 cm
                # Si en un tramo largo el rumbo se desvia >12°, re-alinear en el sitio
                if abs(error_angular) > 0.21:
                    self.estado = 'GIRAR'
                else:
                    cmd.linear.x = min(self.vel_max, max(self.vel_min, 0.55 * distancia))
                    cmd.angular.z = max(min(1.5 * error_angular, self.correccion_max),
                                        -self.correccion_max)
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
                if ticks_tarea > 0 and self.inspeccion_aruco:
                    self.iniciar_inspeccion(ticks_tarea)
                    return
                if ticks_tarea > 0:
                    self.estado = 'TAREA'
                    self.contador_tarea = ticks_tarea
                    self.get_logger().info(
                        f'Camara apuntando a {caja_xy}. Ejecutando tarea ({ticks_tarea * 0.05:.1f}s)...'
                    )
                else:
                    self.avanzar_siguiente_waypoint()

        elif self.estado == 'TAREA':
            # Aqui se ejecutara la captura de imagen / conteo en futuras iteraciones
            if self.contador_tarea > 0:
                self.contador_tarea -= 1
            else:
                self.get_logger().info('Tarea completada. Continuando ruta...')
                self.avanzar_siguiente_waypoint()

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    nodo = RutaEscenarioLab()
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