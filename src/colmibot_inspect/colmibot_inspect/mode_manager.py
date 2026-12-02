"""Interruptor de modo AUTO / MANUAL con paro de emergencia (H2).

Se coloca ANTES de safety_stop:

    ruta  ----/cmd_vel_auto----.
                                >-- mode_manager --/cmd_vel_mux--> safety_stop --/cmd_vel--> Gazebo
    teleop --/cmd_vel_teleop---'

Reglas (se evaluan 20 veces por segundo, con el reloj de la simulacion):
  1. AUTO: solo pasa /cmd_vel_auto (la ruta). El control/teclado se ignora.
     MANUAL: solo pasa /cmd_vel_teleop. La ruta se ignora (queda "congelada":
     sin ordenes que lleguen a las ruedas no avanza al siguiente waypoint).
  2. Recorta velocidades: AUTO max. 0.3 m/s (paso 5: frena a >= ~24.5 cm),
     MANUAL max. 0.2 m/s (el control PS puede mandar hasta 2.0 m/s).
  3. Si la fuente elegida lleva mas de `source_timeout` s callada -> cero.
  4. Paro de emergencia (/colmibot/estop, SetBool): con true manda cero
     sin importar el modo y, si estaba en AUTO, pasa a MANUAL. Con false se
     libera pero sigue en MANUAL: volver a AUTO siempre es una decision humana.
  5. Volver a AUTO (/colmibot/resume_auto, Trigger) solo PIDE AUTO (no
     alterna) y exige doble llave: humano + los 3 ToF frescos y libres
     (central > 0.33 m, laterales > 0.25 m; mismos umbrales que safety_stop).
  6. Pasar a MANUAL (/colmibot/request_manual, Trigger): lo llamara el
     inspector (paso 8). Mientras no exista, con `manual_on_obstacle`=true
     este nodo pasa solo a MANUAL si /safety/obstacle dura > `obstacle_hold` s.
     La regla se "arma" hasta haber recibido datos de los 3 ToF: al arrancar
     todo junto los sensores tardan y "sin datos" no debe mandar a MANUAL
     (safety_stop sigue frenando mientras tanto).

Publica /mode (std_msgs/String "AUTO"/"MANUAL") y /estop_active (Bool), ambos
con QoS transient_local: quien se suscriba tarde recibe el ultimo valor.
Registra cada evento en ~/colmibot_logs/modos.csv. Ojo: x, y salen de /odom,
que empieza en (0, 0) donde aparece el robot (no son coordenadas del mundo).
"""
import csv
import math
import os
from datetime import datetime

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

AUTO = 'AUTO'
MANUAL = 'MANUAL'


def recortar(v, limite):
    return max(-limite, min(limite, v))


class ModeManager(Node):
    def __init__(self):
        super().__init__('mode_manager')
        self.declare_parameter('initial_mode', AUTO)
        self.declare_parameter('auto_max_linear', 0.3)      # m/s
        self.declare_parameter('auto_max_angular', 0.6)     # rad/s (la ruta usa <= 0.55)
        self.declare_parameter('manual_max_linear', 0.2)    # m/s
        self.declare_parameter('manual_max_angular', 0.5)   # rad/s
        self.declare_parameter('source_timeout', 0.3)       # s sin ordenes -> cero
        self.declare_parameter('sensors', ['center', 'left', 'right'])
        self.declare_parameter('resume_distance', 0.33)     # m: doble llave (central)
        self.declare_parameter('lateral_sensors', ['left', 'right'])
        self.declare_parameter('lateral_resume_distance', 0.25)  # m: doble llave (laterales)
        self.declare_parameter('range_timeout', 0.3)        # s: ToF "fresco"
        self.declare_parameter('manual_on_obstacle', True)  # temporal hasta el inspector
        self.declare_parameter('obstacle_hold', 0.5)        # s de obstaculo -> MANUAL
        self.declare_parameter('rate', 20.0)                # Hz
        self.declare_parameter('log_dir', os.path.expanduser('~/colmibot_logs'))

        p = lambda n: self.get_parameter(n).value
        self.lim = {
            AUTO: (p('auto_max_linear'), p('auto_max_angular')),
            MANUAL: (p('manual_max_linear'), p('manual_max_angular')),
        }
        self.source_timeout = p('source_timeout')
        laterales = p('lateral_sensors')
        self.libera = {n: (p('lateral_resume_distance') if n in laterales
                           else p('resume_distance')) for n in p('sensors')}
        self.range_timeout = p('range_timeout')
        self.manual_on_obstacle = p('manual_on_obstacle')
        self.obstacle_hold = p('obstacle_hold')

        # Estado
        self.modo = p('initial_mode').upper()
        if self.modo not in (AUTO, MANUAL):
            self.modo = AUTO
        self.estop = False
        self.t_entro_manual = None      # para medir el tiempo del operador
        self.obstaculo = False
        self.t_obstaculo_desde = None
        self.x = self.y = 0.0

        # Ultima orden de cada fuente: (Twist, tiempo en que llego)
        self.fuentes = {AUTO: (None, None), MANUAL: (None, None)}
        self.lecturas = {n: (None, None) for n in p('sensors')}

        # Suscripciones
        self.create_subscription(Twist, '/cmd_vel_auto',
                                 lambda m: self.cmd_callback(m, AUTO), 10)
        self.create_subscription(Twist, '/cmd_vel_teleop',
                                 lambda m: self.cmd_callback(m, MANUAL), 10)
        for n in self.lecturas:
            self.create_subscription(
                Range, f'/tof/{n}/range',
                lambda msg, n=n: self.range_callback(msg, n), 10)
        self.create_subscription(Bool, '/safety/obstacle', self.obstacle_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        # Publicadores (los de estado "se quedan pegados": transient_local)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_mux', 10)
        self.mode_pub = self.create_publisher(String, '/mode', latched)
        self.estop_pub = self.create_publisher(Bool, '/estop_active', latched)

        # Servicios
        self.create_service(Trigger, '/colmibot/request_manual', self.srv_request_manual)
        self.create_service(Trigger, '/colmibot/resume_auto', self.srv_resume_auto)
        self.create_service(SetBool, '/colmibot/estop', self.srv_estop)

        self.abrir_log(p('log_dir'))
        self.publicar_estado()
        if self.modo == MANUAL:
            self.t_entro_manual = self.ahora()
        self.create_timer(1.0 / p('rate'), self.ciclo)
        self.get_logger().info(
            f'mode_manager activo en {self.modo}. AUTO max {self.lim[AUTO][0]} m/s, '
            f'MANUAL max {self.lim[MANUAL][0]} m/s, manual_on_obstacle={self.manual_on_obstacle}')

    # ---------- utilidades ----------
    def ahora(self):
        return self.get_clock().now().nanoseconds * 1e-9   # segundos (sim)

    def abrir_log(self, carpeta):
        os.makedirs(carpeta, exist_ok=True)
        self.log_path = os.path.join(carpeta, 'modos.csv')
        nuevo = not os.path.exists(self.log_path)
        self.log_file = open(self.log_path, 'a', newline='')
        self.log = csv.writer(self.log_file)
        if nuevo:
            self.log.writerow(['hora_real', 't_sim', 'evento', 'modo_antes', 'modo_despues',
                               'motivo', 'x_odom', 'y_odom', 'tiempo_manual_s'])
            self.log_file.flush()

    def registrar(self, evento, antes, despues, motivo, tiempo_manual=''):
        self.log.writerow([datetime.now().isoformat(timespec='seconds'),
                           f'{self.ahora():.2f}', evento, antes, despues, motivo,
                           f'{self.x:.3f}', f'{self.y:.3f}', tiempo_manual])
        self.log_file.flush()

    def publicar_estado(self):
        self.mode_pub.publish(String(data=self.modo))
        self.estop_pub.publish(Bool(data=self.estop))

    def cambiar_modo(self, nuevo, motivo):
        antes = self.modo
        if nuevo == antes:
            return
        tiempo_manual = ''
        if nuevo == MANUAL:
            self.t_entro_manual = self.ahora()
        elif self.t_entro_manual is not None:
            tiempo_manual = f'{self.ahora() - self.t_entro_manual:.2f}'
            self.t_entro_manual = None
        self.modo = nuevo
        self.t_obstaculo_desde = None
        self.publicar_estado()
        self.registrar('cambio_modo', antes, nuevo, motivo, tiempo_manual)
        self.get_logger().warn(f'Modo {antes} -> {nuevo} ({motivo})')

    # ---------- callbacks ----------
    def cmd_callback(self, msg, fuente):
        self.fuentes[fuente] = (msg, self.ahora())

    def range_callback(self, msg, nombre):
        self.lecturas[nombre] = (msg.range, self.ahora())

    def obstacle_callback(self, msg):
        self.obstaculo = msg.data

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

    # ---------- servicios ----------
    def srv_request_manual(self, req, res):
        if self.modo == MANUAL:
            res.success, res.message = True, 'Ya estaba en MANUAL'
        else:
            self.cambiar_modo(MANUAL, 'servicio request_manual')
            res.success, res.message = True, 'AUTO -> MANUAL'
        return res

    def srv_resume_auto(self, req, res):
        if self.estop:
            res.success, res.message = False, 'Paro de emergencia activo: liberalo primero'
        elif self.modo == AUTO:
            res.success, res.message = True, 'Ya estaba en AUTO'
        else:
            motivos = self.tof_no_libres()
            if motivos:
                res.success = False
                res.message = 'ToF no libres: %s' % ', '.join(motivos)
                self.registrar('resume_rechazado', MANUAL, MANUAL, res.message)
            else:
                self.cambiar_modo(AUTO, 'servicio resume_auto (doble llave OK)')
                res.success, res.message = True, 'MANUAL -> AUTO'
        self.get_logger().info(f'resume_auto: {res.message}')
        return res

    def srv_estop(self, req, res):
        if req.data and not self.estop:
            self.estop = True
            self.registrar('estop_on', self.modo, MANUAL, 'servicio estop')
            if self.modo == AUTO:
                self.cambiar_modo(MANUAL, 'paro de emergencia')
            self.publicar_estado()
            self.get_logger().error('PARO DE EMERGENCIA ACTIVO')
            res.message = 'Paro activo; al liberarlo queda en MANUAL'
        elif not req.data and self.estop:
            self.estop = False
            self.publicar_estado()
            self.registrar('estop_off', self.modo, self.modo, 'servicio estop')
            self.get_logger().warn('Paro de emergencia liberado (sigue en MANUAL)')
            res.message = 'Paro liberado; sigue en MANUAL'
        else:
            res.message = f'Sin cambio (estop={self.estop})'
        res.success = True
        return res

    def tof_no_libres(self):
        """Lista de sensores que impiden volver a AUTO (vacia = todos libres)."""
        motivos = []
        t = self.ahora()
        for n, (r, t_r) in self.lecturas.items():
            if r is None or t - t_r > self.range_timeout:
                motivos.append(f'{n}: sin datos')
            elif math.isnan(r) or r == -math.inf:
                motivos.append(f'{n}: {r}')
            elif r <= self.libera[n]:            # +inf pasa como libre
                motivos.append(f'{n}: {r:.3f} m (necesita > {self.libera[n]})')
        return motivos

    # ---------- ciclo ----------
    def ciclo(self):
        t = self.ahora()

        # Regla temporal (hasta el paso 8): obstaculo sostenido en AUTO -> MANUAL
        armada = all(r is not None for r, _ in self.lecturas.values())
        if self.manual_on_obstacle and armada and self.modo == AUTO and self.obstaculo:
            if self.t_obstaculo_desde is None:
                self.t_obstaculo_desde = t
            elif t - self.t_obstaculo_desde >= self.obstacle_hold:
                self.cambiar_modo(MANUAL, 'obstaculo (regla temporal)')
        else:
            self.t_obstaculo_desde = None

        cmd = Twist()
        if not self.estop:
            msg, t_msg = self.fuentes[self.modo]
            if msg is not None and t - t_msg <= self.source_timeout:
                lin, ang = self.lim[self.modo]
                cmd.linear.x = recortar(msg.linear.x, lin)
                cmd.angular.z = recortar(msg.angular.z, ang)
        self.cmd_pub.publish(cmd)

    def destroy_node(self):
        self.log_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    nodo = ModeManager()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
