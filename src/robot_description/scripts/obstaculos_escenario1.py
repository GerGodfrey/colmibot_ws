#!/usr/bin/env python3
import math
import re
import subprocess
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool


CAJA_ROJA_SDF = """<?xml version="1.0" ?>
<sdf version="1.8">
  <model name="caja_roja_dinamica">
    <static>true</static>
    <link name="link">
      <pose>0 0 0.20 0 0 0</pose>
      <collision name="col">
        <geometry><box><size>0.35 0.35 0.40</size></box></geometry>
      </collision>
      <visual name="vis">
        <cast_shadows>false</cast_shadows>
        <geometry><box><size>0.35 0.35 0.40</size></box></geometry>
        <material>
          <ambient>0.85 0.12 0.12 1</ambient>
          <diffuse>0.90 0.15 0.15 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""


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


class ObstaculosEscenario1(Node):
    def __init__(self):
        super().__init__('obstaculos_escenario1')

        self.sdf_path = '/tmp/colmibot_caja_roja_e1.sdf'
        with open(self.sdf_path, 'w') as f:
            f.write(CAJA_ROJA_SDF)

        self.world_name = self.detectar_mundo()

        # Pose inicial identica a ruta_escenario1
        self.spawn_x = 6.5
        self.spawn_y = 4.5
        self.spawn_yaw = -1.5708

        self.imu_recibida = False
        self.imu_yaw_inicial = None
        self.yaw = self.spawn_yaw
        self.odom_x_prev = None
        self.odom_y_prev = None
        self.x = self.spawn_x
        self.y = self.spawn_y
        self.obstaculo_activo = False

        # Estados: ESPERANDO -> SPAWNEADO -> DETECTADO -> ELIMINADO
        self.estado_sup = 'ESPERANDO'
        self.t_detectado_sup = None

        self.alcanzo_esquina_inf = False
        self.estado_inf = 'ESPERANDO'
        self.t_detectado_inf = None

        self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(Bool, '/safety/obstacle', self.obs_callback, 10)
        self.create_timer(0.1, self.ciclo)
        self.get_logger().info(f'Gestor de obstaculos activo (mundo: {self.world_name}).')

    def detectar_mundo(self):
        try:
            out = subprocess.check_output(['gz', 'service', '-l'], text=True, timeout=2.0)
            m = re.search(r'/world/([^/]+)/create', out)
            if m:
                return m.group(1)
        except Exception:
            pass
        return 'escenario1'

    def spawnear_caja(self, nombre, x, y):
        self.world_name = self.detectar_mundo()
        subprocess.Popen([
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-file', self.sdf_path,
            '-name', nombre,
            '-x', str(x),
            '-y', str(y),
            '-z', '0.0',
        ])
        self.get_logger().info(f'Obstaculo "{nombre}" creado en ({x}, {y}).')

    def eliminar_caja(self, nombre):
        subprocess.Popen([
            'ros2', 'run', 'ros_gz_sim', 'remove',
            '--ros-args',
            '-p', f'world_name:={self.world_name}',
            '-p', f'entity_name:={nombre}',
        ])
        self.get_logger().info(f'Obstaculo "{nombre}" eliminado. Presiona Volver a AUTO.')

    def imu_callback(self, msg):
        yaw_crudo = quaternion_a_yaw(msg.orientation)
        if self.imu_yaw_inicial is None:
            self.imu_yaw_inicial = yaw_crudo
        self.yaw = normalizar_angulo(self.spawn_yaw + normalizar_angulo(yaw_crudo - self.imu_yaw_inicial))
        self.imu_recibida = True

    def odom_callback(self, msg):
        if not self.imu_recibida:
            return
        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y
        if self.odom_x_prev is None:
            self.odom_x_prev = ox
            self.odom_y_prev = oy
            return
        dx = ox - self.odom_x_prev
        dy = oy - self.odom_y_prev
        paso = math.hypot(dx, dy)
        oyaw = quaternion_a_yaw(msg.pose.pose.orientation)
        direccion = math.cos(math.atan2(dy, dx) - oyaw) if paso > 1e-5 else 1.0
        signo = 1.0 if direccion >= 0 else -1.0
        self.x += signo * paso * math.cos(self.yaw)
        self.y += signo * paso * math.sin(self.yaw)
        self.odom_x_prev = ox
        self.odom_y_prev = oy

    def obs_callback(self, msg):
        self.obstaculo_activo = msg.data

    def ciclo(self):
        if not self.imu_recibida:
            return

        # --- 1. Cuadro rojo superior en (-3.0, 3.05) ---
        if self.estado_sup == 'ESPERANDO':
            if self.y > 2.2 and self.x < -1.2:
                self.spawnear_caja('caja_roja_superior', -3.0, 3.05)
                self.estado_sup = 'SPAWNEADO'
        elif self.estado_sup == 'SPAWNEADO':
            if self.obstaculo_activo and math.hypot(self.x - (-3.0), self.y - 3.05) < 1.3:
                self.estado_sup = 'DETECTADO'
                self.t_detectado_sup = time.monotonic()
        elif self.estado_sup == 'DETECTADO':
            if time.monotonic() - self.t_detectado_sup >= 4.5:
                self.eliminar_caja('caja_roja_superior')
                self.estado_sup = 'ELIMINADO'

        # --- 2. Cuadro rojo inferior en (-1.10, -3.05) al regresar ---
        if self.estado_sup == 'ELIMINADO':
            if self.y < -2.2 and self.x < -2.65:
                self.alcanzo_esquina_inf = True

            if self.estado_inf == 'ESPERANDO' and self.alcanzo_esquina_inf:
                if self.x > -2.55 and self.y < -2.2:
                    self.spawnear_caja('caja_roja_inferior', -1.10, -3.05)
                    self.estado_inf = 'SPAWNEADO'
            elif self.estado_inf == 'SPAWNEADO':
                if self.obstaculo_activo and math.hypot(self.x - (-1.10), self.y - (-3.05)) < 1.3:
                    self.estado_inf = 'DETECTADO'
                    self.t_detectado_inf = time.monotonic()
            elif self.estado_inf == 'DETECTADO':
                if time.monotonic() - self.t_detectado_inf >= 4.5:
                    self.eliminar_caja('caja_roja_inferior')
                    self.estado_inf = 'ELIMINADO'


def main(args=None):
    rclpy.init(args=args)
    nodo = ObstaculosEscenario1()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()