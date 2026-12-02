"""Sistema completo de COLMIBOT en escenarioLab.

Capas (ver docs/img/arquitectura_modo_dual.png):
  1. Ambiente      -> robot_description/gazebo_escenarioLab.launch.py
                      (Gazebo, robot, puente, obstaculos); con robot_simple:=true,
                      gazebo_simple.launch.py mundo:=escenarioLab (VM, sin obstaculos)
  2. Componentes   -> tof_to_range, control PS (joy_node + play_station_turtle_controller),
                      aruco_opencv y box_detector (si inspeccion:=true)
  3. Orquestadores -> mode_manager (AUTO/MANUAL), si ruta:=true ruta_escenarioLab y,
                      si inspeccion:=true, alinear_aruco (la ruta lo llama en cada
                      punto de control: alinear, retroceder, foto, regresar)
  4. Seguridad     -> safety_stop (unico publicador de /cmd_vel)

Uso:
  ros2 launch colmibot_inspect colmibot_escenarioLab.launch.py                 # sin ruta (manejo manual)
  ros2 launch colmibot_inspect colmibot_escenarioLab.launch.py ruta:=true      # con la ruta automatica
  ros2 launch colmibot_inspect colmibot_escenarioLab.launch.py obstaculos:=false
  ros2 launch colmibot_inspect colmibot_escenarioLab.launch.py ruta:=true persona_fija:=false
  ros2 launch colmibot_inspect colmibot_escenarioLab.launch.py ruta:=true inspeccion:=false  # TAREA de 3 s, como antes
  ros2 launch colmibot_inspect colmibot_escenarioLab.launch.py ruta:=true robot_simple:=true # VM de Parallels

Quitar obstaculos (simula al operador):
  ros2 run ros_gz_sim remove --ros-args -p world_name:=escenarioLab -p entity_name:=persona_fija
  ros2 run ros_gz_sim remove --ros-args -p world_name:=escenarioLab -p entity_name:=obstaculo_regreso

El teclado no puede ir aqui (necesita su propia terminal):
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
      -p speed:=0.1 -p turn:=0.5 -r cmd_vel:=/cmd_vel_teleop
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('robot_description'), 'launch')
    mundo = os.path.join(launch_dir, 'gazebo_escenarioLab.launch.py')
    mundo_simple = os.path.join(launch_dir, 'gazebo_simple.launch.py')
    aruco = os.path.join(launch_dir, 'aruco.launch.py')

    obstaculos = LaunchConfiguration('obstaculos')
    ruta = LaunchConfiguration('ruta')
    persona_fija = LaunchConfiguration('persona_fija')
    inspeccion = LaunchConfiguration('inspeccion')
    robot_simple = LaunchConfiguration('robot_simple')
    sim = {'use_sim_time': True}
    ver_cajas = IfCondition(PythonExpression([
        "'", inspeccion, "' == 'true' and '", LaunchConfiguration('ver_cajas'), "' == 'true'"]))

    return LaunchDescription([
        DeclareLaunchArgument(
            'obstaculos', default_value='true',
            description='Persona y caja de regreso (true/false)'),
        DeclareLaunchArgument(
            'persona_fija', default_value='true',
            description='Persona quieta sobre la ruta (true) o que cruza con timers (false)'),
        DeclareLaunchArgument(
            'ruta', default_value='false',
            description='Lanza ruta_escenarioLab hacia /cmd_vel_auto (true/false)'),
        DeclareLaunchArgument(
            'inspeccion', default_value='true',
            description='Inspeccion con ArUco en los puntos de control: aruco_opencv + '
                        'alinear_aruco, y la ruta les cede el control (true/false)'),
        DeclareLaunchArgument(
            'ver_cajas', default_value='true',
            description='Ventanas de box_detector con cada foto de inspeccion (true/false)'),
        DeclareLaunchArgument(
            'robot_simple', default_value='false',
            description='true: robot sin mallas (gazebo_simple, para la VM de Parallels; '
                        'sin persona ni caja de regreso)'),

        # 1. Ambiente
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(mundo),
            launch_arguments={'obstaculos': obstaculos,
                              'persona_fija': persona_fija}.items(),
            condition=UnlessCondition(robot_simple)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(mundo_simple),
            launch_arguments={'mundo': 'escenarioLab', 'control': 'false'}.items(),
            condition=IfCondition(robot_simple)),

        # 2. Componentes
        Node(package='colmibot_inspect', executable='tof_to_range',
             output='screen', parameters=[sim]),
        Node(package='joy', executable='joy_node', output='screen'),
        Node(package='colmibotbasics', executable='play_station_turtle_controller',
             output='screen',
             remappings=[('/turtle1/cmd_vel', '/cmd_vel_teleop')]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(aruco),
            condition=IfCondition(inspeccion)),
        Node(package='colmibotbasics', executable='box_detector',
             output='screen',
             parameters=[{'image_topic': '/inspeccion/foto', 'log_all': True}],
             condition=ver_cajas),

        # 3. Orquestadores
        Node(package='colmibot_inspect', executable='mode_manager',
             output='screen', parameters=[sim]),
        Node(package='colmibotbasics', executable='ruta_escenarioLab',
             output='screen',
             parameters=[{'inspeccion_aruco': inspeccion}],
             remappings=[('/cmd_vel', '/cmd_vel_auto')],
             condition=IfCondition(ruta)),
        # Inspeccion del punto de control: solo se mueve cuando la ruta llama a
        # ~/iniciar. Publica en /cmd_vel_auto, asi que pasa por mode_manager
        # (AUTO, limite 0.3 m/s) y safety_stop como la ruta.
        # target_distance 0.40: el ToF central queda a ~0.36 m de las cajas,
        # arriba del umbral de safety_stop (frena < 0.28, libera > 0.33).
        Node(package='colmibotbasics', executable='alinear_aruco',
             output='screen',
             parameters=[sim, {'auto_start': False,
                               'cmd_vel_topic': '/cmd_vel_auto',
                               'target_distance': 0.40}],
             condition=IfCondition(inspeccion)),

        # 4. Seguridad
        Node(package='colmibot_inspect', executable='safety_stop',
             output='screen', parameters=[sim]),
    ])