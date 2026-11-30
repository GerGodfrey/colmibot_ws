"""Experimento de distancia de frenado (H3).

Repite automaticamente, para cada velocidad de la lista:
  1. RETROCEDER hasta que el ToF central marque `start_distance` (m).
  2. ESPERAR quieto `settle_time` s.
  3. AVANZAR a velocidad constante v. La orden se sigue mandando aun
     despues de que el freno se activa (como lo haria la ruta), asi el
     paro se debe SOLO a safety_stop.
  4. Al activarse /safety/obstacle se guarda el "disparo": distancia del
     ToF, posicion de /odom y velocidad real.
  5. Cuando el robot queda quieto se guarda el "paro": posicion de /odom
     y distancia final del ToF (mediana de varias lecturas).
  6. Escribe una fila en el CSV y pasa a la siguiente corrida.

Publica en /cmd_vel_mux (la entrada de safety_stop): NO correr el teclado
al mismo tiempo. Todo se mide con el reloj de la simulacion.
"""
import csv
import math
import os
import statistics

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Bool


class BrakeTest(Node):
    def __init__(self):
        super().__init__('brake_test')
        self.declare_parameter('speeds', [0.1, 0.2, 0.3, 0.4, 0.5])  # m/s
        self.declare_parameter('runs', 3)                  # corridas por velocidad
        self.declare_parameter('start_distance', 1.2)      # m del ToF central al iniciar
        self.declare_parameter('reverse_speed', 0.2)       # m/s al regresar
        self.declare_parameter('settle_time', 1.0)         # s quieto antes de avanzar
        self.declare_parameter('stopped_speed', 0.005)     # m/s: por debajo = quieto
        self.declare_parameter('stopped_time', 0.5)        # s quieto para dar por terminado
        self.declare_parameter('max_reverse', 2.0)         # m: limite de seguridad al retroceder
        self.declare_parameter(
            'csv_path', os.path.expanduser('~/colmibot_logs/frenado.csv'))

        p = lambda n: self.get_parameter(n).value
        self.plan = [v for v in p('speeds') for _ in range(p('runs'))]
        self.start_distance = p('start_distance')
        self.reverse_speed = p('reverse_speed')
        self.settle_time = p('settle_time')
        self.stopped_speed = p('stopped_speed')
        self.stopped_time = p('stopped_time')
        self.max_reverse = p('max_reverse')
        self.csv_path = p('csv_path')

        # Ultimos datos recibidos
        self.rango = None
        self.obstaculo = False
        self.pos = None          # (x, y) de /odom
        self.vel = 0.0           # velocidad lineal real de /odom

        # Estado del experimento
        self.corrida = 0
        self.estado = 'RETROCEDER'
        self.t_estado = None
        self.disparo = None      # datos al activarse el freno
        self.t_quieto = None
        self.rangos_finales = []
        self.resultados = []
        self.pos_inicio_reversa = None
        self.t_aviso = 0.0

        self.create_subscription(Range, '/tof/center/range', self.cb_range, 10)
        self.create_subscription(Bool, '/safety/obstacle', self.cb_obst, 10)
        self.create_subscription(Odometry, '/odom', self.cb_odom, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_mux', 10)

        os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)
        self.archivo = open(self.csv_path, 'w', newline='')
        self.csv = csv.writer(self.archivo)
        self.csv.writerow([
            'corrida', 'v_orden', 'v_real_disparo', 'rango_disparo',
            'rango_final', 'avance_tras_disparo', 'tiempo_frenado'])
        self.archivo.flush()

        self.create_timer(0.05, self.ciclo)   # 20 Hz (tiempo simulado)
        self.get_logger().info(
            f'Experimento: {len(self.plan)} corridas, velocidades {p("speeds")}, '
            f'CSV en {self.csv_path}')

    # ---------- callbacks ----------
    def cb_range(self, msg):
        self.rango = msg.range
        if self.estado == 'FRENANDO':
            self.rangos_finales.append(msg.range)

    def cb_obst(self, msg):
        self.obstaculo = msg.data

    def cb_odom(self, msg):
        p = msg.pose.pose.position
        self.pos = (p.x, p.y)
        self.vel = msg.twist.twist.linear.x

    # ---------- utilidades ----------
    def ahora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cambiar(self, estado):
        self.get_logger().info(f'Estado: {self.estado} -> {estado} (ToF central {self.rango:.3f} m)')
        self.estado = estado
        self.t_estado = self.ahora()
        if estado == 'RETROCEDER':
            self.pos_inicio_reversa = self.pos

    def abortar(self, motivo):
        self.mandar(0.0)
        self.get_logger().error(f'EXPERIMENTO DETENIDO: {motivo}')
        self.estado = 'FIN'
        raise SystemExit

    def mandar(self, v):
        cmd = Twist()
        cmd.linear.x = v
        self.cmd_pub.publish(cmd)

    # ---------- maquina de estados ----------
    def ciclo(self):
        t = self.ahora()
        if self.rango is None or self.pos is None:
            if t - self.t_aviso > 3.0:              # avisar que falta, cada 3 s
                faltan = [n for n, v in (('/tof/center/range', self.rango),
                                         ('/odom', self.pos)) if v is None]
                self.get_logger().warn(f'Esperando datos de: {faltan}')
                self.t_aviso = t
            return
        if self.t_estado is None:
            self.t_estado = t
            self.get_logger().info(f'Datos recibidos. ToF central: {self.rango:.3f} m')
            if self.rango < self.start_distance:
                self.pos_inicio_reversa = self.pos

        if self.estado == 'RETROCEDER':
            if self.pos_inicio_reversa is None:
                self.pos_inicio_reversa = self.pos
            recorrido = math.dist(self.pos_inicio_reversa, self.pos)
            if recorrido > self.max_reverse:
                self.abortar(
                    f'retrocedio {recorrido:.2f} m sin llegar a {self.start_distance} m '
                    f'(ToF central = {self.rango}). Revisa que el robot mire a las cajas.')
            if math.isfinite(self.rango) and self.rango >= self.start_distance:
                self.mandar(0.0)
                self.cambiar('ESPERAR')
            else:
                self.mandar(-self.reverse_speed)

        elif self.estado == 'ESPERAR':
            self.mandar(0.0)
            # Solo arrancar si el freno no esta activo (p. ej. al inicio,
            # mientras safety_stop aun no recibe datos de los ToF)
            if self.obstaculo and t - self.t_aviso > 3.0:
                self.get_logger().warn('Esperando a que el freno se libere (/safety/obstacle = true)')
                self.t_aviso = t
            if t - self.t_estado >= self.settle_time and not self.obstaculo:
                v = self.plan[self.corrida]
                self.get_logger().info(
                    f'Corrida {self.corrida + 1}/{len(self.plan)}: avanzar a {v} m/s')
                self.cambiar('AVANZAR')

        elif self.estado == 'AVANZAR':
            self.mandar(self.plan[self.corrida])
            if self.obstaculo:
                self.disparo = {'t': t, 'pos': self.pos,
                                'rango': self.rango, 'vel': self.vel}
                self.rangos_finales = []
                self.t_quieto = None
                self.cambiar('FRENANDO')

        elif self.estado == 'FRENANDO':
            self.mandar(self.plan[self.corrida])    # sigue "insistiendo"
            if abs(self.vel) < self.stopped_speed:
                if self.t_quieto is None:
                    self.t_quieto = t
                elif t - self.t_quieto >= self.stopped_time:
                    self.registrar(self.t_quieto)
            else:
                self.t_quieto = None

    def registrar(self, t_paro):
        d = self.disparo
        avance = math.dist(d['pos'], self.pos)
        ultimos = self.rangos_finales[-5:] or [self.rango]
        rango_final = statistics.median(ultimos)
        fila = [self.corrida + 1, self.plan[self.corrida], round(d['vel'], 4),
                round(d['rango'], 4), round(rango_final, 4),
                round(avance, 4), round(t_paro - d['t'], 3)]
        self.csv.writerow(fila)
        self.archivo.flush()
        self.resultados.append(fila)
        self.get_logger().info(
            f'  disparo a {d["rango"]:.3f} m | avanzo {avance * 100:.1f} cm '
            f'despues | quedo a {rango_final:.3f} m | {t_paro - d["t"]:.2f} s')

        self.corrida += 1
        if self.corrida >= len(self.plan):
            self.mandar(0.0)
            self.resumen()
            self.estado = 'FIN'
            raise SystemExit
        self.cambiar('RETROCEDER')

    def resumen(self):
        self.get_logger().info('===== RESUMEN (promedio por velocidad) =====')
        for v in sorted(set(self.plan)):
            filas = [f for f in self.resultados if f[1] == v]
            avance = statistics.mean(f[5] for f in filas) * 100
            final = statistics.mean(f[4] for f in filas)
            self.get_logger().info(
                f'v = {v} m/s: avance tras disparo {avance:.1f} cm, '
                f'distancia final {final:.3f} m ({len(filas)} corridas)')
        self.get_logger().info(f'CSV guardado en {self.csv_path}')


def main(args=None):
    rclpy.init(args=args)
    nodo = BrakeTest()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        nodo.archivo.close()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
