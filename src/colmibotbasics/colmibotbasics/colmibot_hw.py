"""Puente entre ROS 2 y el ESP32 del Colmibot real (firmware/colmibot_esp32).

Reemplaza a Gazebo + ros_gz_bridge: publica los mismos topicos que la
simulacion, asi que la ruta, mode_manager, safety_stop, alinear_aruco y el
panel funcionan sin cambios.

  /cmd_vel (Twist)                 -> "v,w\\n" por USB serial al ESP32
  "D,ms,pulsos_izq,pulsos_der,tofC,tofL,tofR,yaw,gz" del ESP32 ->
      /odom (Odometry) + TF odom -> base_link
      /tof/{center,left,right}/range (Range, REP 117: -inf muy cerca, +inf nada)
      /imu (Imu)  orientacion (yaw) y giro (gz) de la BMI270. Si la IMU no
                  responde (yaw = nan) y imu_desde_odom:=true, se calcula con
                  la odometria (menos preciso en los giros)

El ESP32 detiene los motores si no recibe ordenes en 0.5 s; safety_stop
publica /cmd_vel a 20 Hz aunque sea cero, asi que en operacion normal no se
dispara.

Uso:
  ros2 run colmibotbasics colmibot_hw --ros-args -p puerto:=/dev/ttyUSB0 \\
      -p ticks_por_vuelta:=<medido>
Necesita python3-serial (sudo apt install python3-serial) y que el usuario
este en el grupo dialout (sudo usermod -aG dialout $USER, y volver a entrar).
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, Range
from tf2_ros import TransformBroadcaster

try:
    import serial
except ImportError:     # se avisa en el constructor
    serial = None

TOF_NOMBRES = ('center', 'left', 'right')    # mismo orden que el mensaje D


def quat_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class ColmibotHW(Node):
    def __init__(self):
        super().__init__('colmibot_hw')
        p = self.declare_parameter
        # Numeros: aceptar 4480 o 4480.0 (ROS distingue INTEGER de DOUBLE)
        num = lambda nombre, valor: float(self.declare_parameter(
            nombre, valor, ParameterDescriptor(dynamic_typing=True)).value)
        self.puerto = p('puerto', '/dev/ttyUSB0').value
        self.baud = p('baud', 115200).value
        # Mismos valores que el firmware (WHEEL_RADIUS, WHEEL_SEPARATION)
        self.radio = num('radio_llanta', 0.03)
        self.separacion = num('separacion_llantas', 0.174)
        # Pulsos por vuelta de la LLANTA (cuadratura x4). Medir con
        # colmibot_prueba_conexiones: 10 vueltas a mano / 10.
        self.ticks_por_vuelta = num('ticks_por_vuelta', 0.0)
        self.publicar_tf = p('publicar_tf', True).value
        self.imu_desde_odom = p('imu_desde_odom', True).value
        self.tof_min = num('tof_min', 0.04)          # m (VL53L1X)
        self.tof_max = num('tof_max', 4.0)           # m (modo Long)
        self.tof_fov = num('tof_fov', 0.471)         # rad (27 grados)

        if serial is None:
            raise RuntimeError('Falta pyserial: sudo apt install python3-serial')
        if self.ticks_por_vuelta <= 0:
            self.get_logger().error(
                'ticks_por_vuelta no esta configurado: NO se publica /odom ni /imu '
                '(la ruta no arrancara). Medirlo y pasarlo como parametro.')

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu', 10)
        self.tof_pubs = {n: self.create_publisher(Range, f'/tof/{n}/range', 10)
                         for n in TOF_NOMBRES}
        self.tf_pub = TransformBroadcaster(self)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)

        self.ser = None
        self.buffer = b''
        self.x = self.y = self.yaw = 0.0
        self.prev = None            # (ms, pulsos_izq, pulsos_der)
        self.n_lineas_malas = 0
        self.n_lineas = 0           # lineas recibidas desde el ultimo diagnostico
        self.n_datos = 0            # lineas D validas desde el ultimo diagnostico
        self.ultima_desconocida = ''
        self.imu_real = False       # True mientras el ESP32 mande yaw de la BMI270

        self.create_timer(0.01, self.leer)          # 100 Hz
        self.create_timer(1.0, self.conectar)       # reintenta si se desconecta
        self.create_timer(5.0, self.diagnostico)
        self.conectar()

    def diagnostico(self):
        """Avisa si el ESP32 no esta mandando datos del firmware v2."""
        if self.ser is not None:
            if self.n_lineas == 0:
                self.get_logger().warn(
                    'El ESP32 no manda nada en 5 s. ¿Tiene cargado firmware/colmibot_esp32? '
                    '¿Es el puerto correcto? (probar con picocom -b 115200 ' + self.puerto + ')')
            elif self.n_datos == 0:
                self.get_logger().warn(
                    f'Llegan lineas del ESP32 pero ninguna es de datos (D,...). '
                    f'¿Tiene otro programa cargado? Ultima linea: "{self.ultima_desconocida[:60]}"')
        self.n_lineas = 0
        self.n_datos = 0

    # ---------- serial ----------
    def conectar(self):
        if self.ser is not None:
            return
        try:
            self.ser = serial.Serial(self.puerto, self.baud, timeout=0)
            self.buffer = b''
            self.prev = None
            self.get_logger().info(f'Conectado al ESP32 en {self.puerto}')
        except (serial.SerialException, OSError) as exc:
            self.get_logger().warn(f'No se pudo abrir {self.puerto}: {exc}',
                                   throttle_duration_sec=10.0)

    def perder_conexion(self, exc):
        self.get_logger().error(f'Se perdio la conexion con el ESP32: {exc}')
        try:
            self.ser.close()
        except Exception:
            pass
        self.ser = None

    def on_cmd_vel(self, msg):
        if self.ser is None:
            return
        try:
            self.ser.write(f'{msg.linear.x:.3f},{msg.angular.z:.3f}\n'.encode())
        except (serial.SerialException, OSError) as exc:
            self.perder_conexion(exc)

    def leer(self):
        if self.ser is None:
            return
        try:
            datos = self.ser.read(self.ser.in_waiting or 1)
        except (serial.SerialException, OSError) as exc:
            self.perder_conexion(exc)
            return
        self.buffer += datos
        if len(self.buffer) > 4096:      # basura sin saltos de linea
            self.buffer = b''
        while b'\n' in self.buffer:
            linea, self.buffer = self.buffer.split(b'\n', 1)
            self.procesar(linea.decode(errors='replace').strip())

    def procesar(self, linea):
        if not linea:
            return
        self.n_lineas += 1
        if linea.startswith('#'):
            self.get_logger().info(f'ESP32: {linea[1:].strip()}')
            return
        partes = linea.split(',')
        if partes[0] != 'D' or len(partes) not in (7, 9):
            self.ultima_desconocida = linea
            return
        try:
            ms, izq, der = int(partes[1]), int(partes[2]), int(partes[3])
            tof = [int(v) for v in partes[4:7]]
            # Firmware con IMU: yaw y gz al final ('nan' si la IMU no responde)
            yaw_imu, gz_imu = ((float(partes[7]), float(partes[8]))
                               if len(partes) == 9 else (math.nan, math.nan))
        except ValueError:
            self.n_lineas_malas += 1
            return
        self.n_datos += 1
        ahora = self.get_clock().now().to_msg()
        self.publicar_tof(tof, ahora)
        self.integrar_odom(ms, izq, der, ahora)
        if math.isfinite(yaw_imu) and math.isfinite(gz_imu):
            if not self.imu_real:
                self.imu_real = True
                self.get_logger().info('IMU BMI270 detectada: /imu usa el giroscopio real')
            self.publicar_imu(yaw_imu, gz_imu, ahora)
        elif self.imu_real:
            self.imu_real = False
            self.get_logger().error('La IMU dejo de responder (yaw = nan)')

    # ---------- ToF ----------
    def publicar_tof(self, tof_mm, stamp):
        for nombre, mm in zip(TOF_NOMBRES, tof_mm):
            if mm >= 0:
                rango = mm / 1000.0
            elif mm == -1:
                rango = math.inf          # nada a la vista
            elif mm == -3:
                rango = -math.inf         # demasiado cerca
            else:
                continue                  # -2 no confiable / -9 sin datos: no publicar
                                          # (safety_stop frena si dura > range_timeout)
            msg = Range()
            msg.header.stamp = stamp
            msg.header.frame_id = f'tof_{nombre}_link'
            msg.radiation_type = Range.INFRARED
            msg.field_of_view = self.tof_fov
            msg.min_range = self.tof_min
            msg.max_range = self.tof_max
            msg.range = rango
            self.tof_pubs[nombre].publish(msg)

    # ---------- odometria ----------
    def integrar_odom(self, ms, izq, der, stamp):
        if self.ticks_por_vuelta <= 0:
            return
        if self.prev is None or ms < self.prev[0]:     # primera lectura o ESP32 reiniciado
            self.prev = (ms, izq, der)
            return
        dt = (ms - self.prev[0]) / 1000.0
        m_por_pulso = 2.0 * math.pi * self.radio / self.ticks_por_vuelta
        d_izq = (izq - self.prev[1]) * m_por_pulso
        d_der = (der - self.prev[2]) * m_por_pulso
        self.prev = (ms, izq, der)

        ds = (d_izq + d_der) / 2.0
        dyaw = (d_der - d_izq) / self.separacion
        self.x += ds * math.cos(self.yaw + dyaw / 2.0)
        self.y += ds * math.sin(self.yaw + dyaw / 2.0)
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
        v = ds / dt if dt > 0 else 0.0
        w = dyaw / dt if dt > 0 else 0.0
        q = quat_yaw(self.yaw)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
         odom.pose.pose.orientation.z, odom.pose.pose.orientation.w) = q
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)

        if self.publicar_tf:
            t = TransformStamped()
            t.header = odom.header
            t.child_frame_id = 'base_link'
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation = odom.pose.pose.orientation
            self.tf_pub.sendTransform(t)

        if self.imu_desde_odom and not self.imu_real:
            # Sin la BMI270, el rumbo sale de los encoders.
            # Menos preciso en los giros (las llantas patinan).
            self.publicar_imu(self.yaw, w, stamp)

    def publicar_imu(self, yaw, gz, stamp):
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = 'imu_link'
        (imu.orientation.x, imu.orientation.y,
         imu.orientation.z, imu.orientation.w) = quat_yaw(yaw)
        imu.angular_velocity.z = gz
        imu.linear_acceleration_covariance[0] = -1.0   # aceleracion no disponible
        self.imu_pub.publish(imu)

    def detener(self):
        if self.ser is not None:
            try:
                self.ser.write(b'0,0\n')
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    nodo = ColmibotHW()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.detener()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
