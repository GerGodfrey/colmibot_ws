"""Sistema completo de COLMIBOT en el robot REAL (Raspberry Pi 5 + ESP32).

Mismas capas que colmibot_escenarioLab.launch.py, pero la capa de Ambiente
(Gazebo + ros_gz_bridge + tof_to_range) se reemplaza por:
  - colmibot_hw: puente serial con el ESP32 (firmware/colmibot_esp32):
    /cmd_vel -> motores; encoders -> /odom; ToF -> /tof/*/range;
    /imu provisional calculada con la odometria (la BMI270 aun no esta conectada)
  - v4l2_camera: Logitech C920 -> /camera/image_raw (+ camera_info)
  - robot_state_publisher: frames del robot (camara, ToF) desde el URDF
Todos los nodos usan el reloj real (use_sim_time: false).

Uso (en la Raspberry Pi):
  ros2 launch colmibot_inspect colmibot_real.launch.py ticks_por_vuelta:=<medido>              # manejo manual
  ros2 launch colmibot_inspect colmibot_real.launch.py ticks_por_vuelta:=<medido> ruta:=true   # ruta automatica

El panel y las ventanas de cajas necesitan pantalla: correrlos en la laptop
(mismo ROS_DOMAIN_ID y misma red):
  ros2 run colmibotbasics panel_inspeccion

La ruta supone que el robot arranca en la misma pose que en Gazebo:
(5.50, 0.25) mirando hacia -y. Marcar ese punto en el piso.

Requiere: sudo apt install ros-jazzy-v4l2-camera python3-serial ros-jazzy-aruco-opencv
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_desc = get_package_share_directory('robot_description')
    with open(os.path.join(pkg_desc, 'urdf', 'robot_description.urdf')) as f:
        urdf = f.read()
    aruco_config = os.path.join(pkg_desc, 'config', 'aruco_tracker.yaml')

    real = {'use_sim_time': False}
    # Distancias del freno por obstaculo. En el robot real los ToF van a 5-6 cm del
    # piso y lo ven a ~0.2-0.27 m, asi que son menores que en Gazebo (0.28 / 0.20).
    # mode_manager usa las mismas para la "doble llave" de Volver a AUTO.
    frena = LaunchConfiguration('frena_frente')
    libera = LaunchConfiguration('libera_frente')
    frena_lat = LaunchConfiguration('frena_lados')
    libera_lat = LaunchConfiguration('libera_lados')
    num = lambda c: PythonExpression(['float(', c, ')'])
    inspeccion = LaunchConfiguration('inspeccion')
    ver_cajas = IfCondition(PythonExpression([
        "'", inspeccion, "' == 'true' and '", LaunchConfiguration('ver_cajas'), "' == 'true'"]))

    return LaunchDescription([
        DeclareLaunchArgument('ruta', default_value='false',
                              description='Lanza ruta_escenarioLab (true/false)'),
        DeclareLaunchArgument('inspeccion', default_value='true',
                              description='aruco_opencv + alinear_aruco en los puntos de control'),
        DeclareLaunchArgument('puerto', default_value='/dev/ttyUSB0',
                              description='Puerto serial del ESP32 (ls /dev/ttyUSB* /dev/ttyACM*)'),
        DeclareLaunchArgument('ticks_por_vuelta', default_value='1920.0',
                              description='Pulsos por vuelta de la llanta (x4): 64 CPR x 30:1'),
        DeclareLaunchArgument('separacion_llantas', default_value='0.174',
                              description='m, centro a centro (igual que en el firmware)'),
        DeclareLaunchArgument('camara', default_value='/dev/video0',
                              description='Dispositivo de la C920 (v4l2-ctl --list-devices)'),
        DeclareLaunchArgument('calibracion_camara', default_value='',
                              description='camera_info_url, p. ej. file:///home/<usuario>/c920.yaml'),
        DeclareLaunchArgument('frena_frente', default_value='0.15',
                              description='m: el ToF central frena por debajo'),
        DeclareLaunchArgument('libera_frente', default_value='0.18',
                              description='m: libera el avance (y permite Volver a AUTO)'),
        DeclareLaunchArgument('frena_lados', default_value='0.10',
                              description='m: los ToF laterales frenan por debajo'),
        DeclareLaunchArgument('libera_lados', default_value='0.12',
                              description='m: liberan por encima'),
        DeclareLaunchArgument('panel', default_value='false',
                              description='Panel de operador (solo si la Pi tiene pantalla)'),
        DeclareLaunchArgument('ver_cajas', default_value='false',
                              description='Ventanas de box_detector (solo si la Pi tiene pantalla)'),

        # 1. Hardware (en lugar de Gazebo)
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen', parameters=[real, {'robot_description': urdf}]),
        Node(package='colmibotbasics', executable='colmibot_hw', output='screen',
             parameters=[real, {
                 'puerto': LaunchConfiguration('puerto'),
                 'ticks_por_vuelta': LaunchConfiguration('ticks_por_vuelta'),
                 'separacion_llantas': LaunchConfiguration('separacion_llantas')}]),
        Node(package='v4l2_camera', executable='v4l2_camera_node', name='camara',
             output='screen',
             parameters=[real, {
                 'video_device': LaunchConfiguration('camara'),
                 'image_size': [640, 480],
                 'camera_frame_id': 'camera_optical_link',
                 'camera_info_url': LaunchConfiguration('calibracion_camara')}],
             remappings=[('image_raw', '/camera/image_raw'),
                         ('camera_info', '/camera/camera_info')]),

        # 2. Componentes
        Node(package='joy', executable='joy_node', output='screen'),
        Node(package='colmibotbasics', executable='colmibot_controller', output='screen',
             remappings=[('/cmd_vel', '/cmd_vel_teleop')]),
        Node(package='aruco_opencv', executable='aruco_tracker_autostart',
             name='aruco_tracker', output='screen',
             parameters=[aruco_config, real],
             condition=IfCondition(inspeccion)),
        Node(package='colmibotbasics', executable='box_detector', output='screen',
             parameters=[{'image_topic': '/inspeccion/foto', 'log_all': True}],
             condition=ver_cajas),

        # 3. Orquestadores
        Node(package='colmibot_inspect', executable='mode_manager',
             output='screen', parameters=[real, {
                 'resume_distance': num(libera),
                 'lateral_resume_distance': num(libera_lat)}]),
        Node(package='colmibotbasics', executable='ruta_escenarioLab', output='screen',
             parameters=[real, {'inspeccion_aruco': inspeccion}],
             remappings=[('/cmd_vel', '/cmd_vel_auto')],
             condition=IfCondition(LaunchConfiguration('ruta'))),
        Node(package='colmibotbasics', executable='alinear_aruco', output='screen',
             parameters=[real, {'auto_start': False,
                                'cmd_vel_topic': '/cmd_vel_auto',
                                'target_distance': 0.40}],
             condition=IfCondition(inspeccion)),
        Node(package='colmibotbasics', executable='panel_inspeccion', output='screen',
             condition=IfCondition(LaunchConfiguration('panel'))),

        # 4. Seguridad (unico publicador de /cmd_vel -> colmibot_hw -> ESP32)
        Node(package='colmibot_inspect', executable='safety_stop',
             output='screen', parameters=[real, {
                 'stop_distance': num(frena),
                 'resume_distance': num(libera),
                 'lateral_stop_distance': num(frena_lat),
                 'lateral_resume_distance': num(libera_lat)}]),
    ])
