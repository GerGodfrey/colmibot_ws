"""Detector de marcadores ArUco (aruco_opencv) sobre la cámara del Colmibot.

Se lanza aparte, con la simulación ya corriendo (cualquier launch de Gazebo):

  ros2 launch robot_description aruco.launch.py

Requiere: sudo apt install ros-jazzy-aruco-opencv
Configuración: config/aruco_tracker.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("robot_description"), "config", "aruco_tracker.yaml"
    )
    return LaunchDescription([
        # aruco_tracker_autostart se configura y activa solo (es un nodo lifecycle).
        Node(
            package="aruco_opencv",
            executable="aruco_tracker_autostart",
            name="aruco_tracker",
            output="screen",
            parameters=[config],
        ),
    ])
