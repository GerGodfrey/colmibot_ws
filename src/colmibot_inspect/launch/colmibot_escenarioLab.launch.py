"""Sistema completo de COLMIBOT en escenarioLab.

Capas (ver docs/img/arquitectura_modo_dual.png):
  1. Ambiente      -> robot_description/gazebo_escenarioLab.launch.py
                      (Gazebo, robot, puente, obstaculos)
  2. Componentes   -> tof_to_range, control PS (joy_node + play_station_turtle_controller)
  3. Orquestadores -> mode_manager (AUTO/MANUAL) y, si ruta:=true, ruta_escenarioLab
  4. Seguridad     -> safety_stop (unico publicador de /cmd_vel)

Uso:
  ros2 launch colmibot_inspect colmibot_escenarioLab.launch.py                 # sin ruta (manejo manual)
  ros2 launch colmibot_inspect colmibot_escenarioLab.launch.py ruta:=true      # con la ruta automatica
  ros2 launch colmibot_inspect colmibot_escenarioLab.launch.py obstaculos:=false
  ros2 launch colmibot_inspect colmibot_escenarioLab.launch.py ruta:=true persona_fija:=false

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
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mundo = os.path.join(
        get_package_share_directory('robot_description'),
        'launch', 'gazebo_escenarioLab.launch.py')

    obstaculos = LaunchConfiguration('obstaculos')
    ruta = LaunchConfiguration('ruta')
    persona_fija = LaunchConfiguration('persona_fija')
    sim = {'use_sim_time': True}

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

        # 1. Ambiente
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(mundo),
            launch_arguments={'obstaculos': obstaculos,
                              'persona_fija': persona_fija}.items()),

        # 2. Componentes
        Node(package='colmibot_inspect', executable='tof_to_range',
             output='screen', parameters=[sim]),
        Node(package='joy', executable='joy_node', output='screen'),
        Node(package='colmibotbasics', executable='play_station_turtle_controller',
             output='screen',
             remappings=[('/turtle1/cmd_vel', '/cmd_vel_teleop')]),

        # 3. Orquestadores
        Node(package='colmibot_inspect', executable='mode_manager',
             output='screen', parameters=[sim]),
        Node(package='colmibotbasics', executable='ruta_escenarioLab',
             output='screen',
             remappings=[('/cmd_vel', '/cmd_vel_auto')],
             condition=IfCondition(ruta)),

        # 4. Seguridad
        Node(package='colmibot_inspect', executable='safety_stop',
             output='screen', parameters=[sim]),
    ])