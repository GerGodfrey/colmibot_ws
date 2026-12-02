"""Control PlayStation del Colmibot.

  X (mantener) + stick derecho -> mover el robot (publica en /cmd_vel)
  Cuadrado                     -> pedir volver a AUTO (/colmibot/resume_auto)
  Circulo                      -> paro de emergencia; otra vez lo libera (/colmibot/estop)

Cuadrado y Circulo llaman servicios de mode_manager (colmibot_inspect), asi que
solo funcionan con el launch completo. Al liberar el paro el robot sigue en
MANUAL: para volver a AUTO hay que presionar Cuadrado (doble llave: operador +
ToF libres).

Los indices de botones dependen del control y del driver: confirmarlos con
`ros2 topic echo /joy` y ajustar los parametros si hace falta.
"""
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger

AXIS_X = 3
AXIS_Y = 4

MAX_LINEAR = 0.15
MAX_ANGULAR = 0.8
DEADZONE = 0.1
TIMEOUT = 0.5


class ColmibotController(Node):

    def __init__(self):
        super().__init__('colmibot_controller')

        # Indices de botones (joy de ROS 2 con SDL: 0 X, 1 Circulo, 2 Cuadrado, 3 Triangulo)
        self.boton_x = self.declare_parameter('boton_x', 0).value
        self.boton_circulo = self.declare_parameter('boton_circulo', 1).value
        self.boton_cuadrado = self.declare_parameter('boton_cuadrado', 2).value

        self.subscription = self.create_subscription(
            Joy, '/joy', self.joy_callback, 10
        )

        self.publisher = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        # Servicios de mode_manager
        self.resume_cli = self.create_client(Trigger, '/colmibot/resume_auto')
        self.estop_cli = self.create_client(SetBool, '/colmibot/estop')
        # Estado del paro (mode_manager lo publica "pegado": transient_local)
        self.estop_activo = False
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, '/estop_active', self.estop_callback, latched)

        self.last_joy_time = time.monotonic()
        self.command = Twist()
        self.x_presionado = False
        self.moviendo = False   # True mientras publica ordenes (X presionado)
        self.botones_antes = []

        # Publica a 20 Hz solo mientras se mantiene X. Al soltarlo (o si se
        # pierde la conexion con el control) manda un solo cero y se calla.
        # Asi no tapa a otras fuentes en el mismo topico (p. ej. el teclado
        # en /cmd_vel_teleop), y mode_manager frena solo si nadie publica.
        self.timer = self.create_timer(0.05, self.publish_command)

        self.get_logger().info(
            'Control PlayStation listo: X + stick = mover, Cuadrado = volver a AUTO, '
            'Circulo = paro de emergencia')

    def deadzone(self, value):
        return 0.0 if abs(value) < DEADZONE else value

    def estop_callback(self, msg):
        self.estop_activo = msg.data

    def presionado_ahora(self, botones, indice):
        """True solo en el instante en que se presiona (flanco), no mientras se mantiene."""
        if len(botones) <= indice:
            return False
        antes = self.botones_antes[indice] if len(self.botones_antes) > indice else 0
        return botones[indice] == 1 and antes == 0

    def joy_callback(self, msg):
        self.last_joy_time = time.monotonic()

        if self.presionado_ahora(msg.buttons, self.boton_circulo):
            self.pedir_estop(not self.estop_activo)
        if self.presionado_ahora(msg.buttons, self.boton_cuadrado):
            self.pedir_auto()
        self.botones_antes = list(msg.buttons)

        self.command = Twist()
        self.x_presionado = False

        if len(msg.axes) <= max(AXIS_X, AXIS_Y):
            return

        if len(msg.buttons) <= self.boton_x:
            return

        # Solo mover mientras se presiona X
        if msg.buttons[self.boton_x] == 0:
            return
        self.x_presionado = True

        x = self.deadzone(msg.axes[AXIS_X])
        y = self.deadzone(msg.axes[AXIS_Y])

        self.command.linear.x = y * MAX_LINEAR
        self.command.angular.z = x * MAX_ANGULAR

    # ---------- botones -> servicios de mode_manager ----------
    def pedir_estop(self, activar):
        if not self.estop_cli.service_is_ready():
            self.get_logger().warn('Circulo: /colmibot/estop no disponible (¿corre mode_manager?)')
            return
        self.get_logger().warn('Circulo: ' + ('PARO DE EMERGENCIA' if activar else 'liberar paro'))
        req = SetBool.Request()
        req.data = activar
        self.estop_cli.call_async(req).add_done_callback(
            lambda f: self.reportar('estop', f))

    def pedir_auto(self):
        if not self.resume_cli.service_is_ready():
            self.get_logger().warn('Cuadrado: /colmibot/resume_auto no disponible (¿corre mode_manager?)')
            return
        self.get_logger().info('Cuadrado: pidiendo volver a AUTO')
        self.resume_cli.call_async(Trigger.Request()).add_done_callback(
            lambda f: self.reportar('resume_auto', f))

    def reportar(self, servicio, future):
        res = future.result()
        if res is None:
            self.get_logger().error(f'{servicio}: sin respuesta')
        elif res.success:
            self.get_logger().info(f'{servicio}: {res.message}')
        else:
            self.get_logger().warn(f'{servicio} rechazado: {res.message}')

    def publish_command(self):
        if time.monotonic() - self.last_joy_time > TIMEOUT:
            self.command = Twist()
            self.x_presionado = False

        if self.x_presionado:
            self.publisher.publish(self.command)
            self.moviendo = True
        elif self.moviendo:
            self.publisher.publish(Twist())   # un solo cero al soltar X
            self.moviendo = False


def main(args=None):
    rclpy.init(args=args)
    node = ColmibotController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
