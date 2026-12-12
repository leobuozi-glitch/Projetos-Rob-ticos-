"""Inicia os nós externos ao simulador (o CoppeliaSim é aberto à parte).

  ros2 launch robo_tf robo.launch.py                       # TF dos sonares + pontos + RViz
  ros2 launch robo_tf robo.launch.py trajetoria:=quadrado  # + trajetória de teste
  ros2 launch robo_tf robo.launch.py rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, LaunchConfigurationNotEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('robo_tf')
    cfg = LaunchConfiguration('config_file')
    # prefere o params.yaml do repositório (onde o CoppeliaSim grava extrinsecos_cena.yaml)
    repo = os.environ.get('ROBO_TF_DIR', '')
    cfg_padrao = os.path.join(repo, 'config', 'params.yaml')
    if not (repo and os.path.exists(cfg_padrao)):
        cfg_padrao = os.path.join(share, 'config', 'params.yaml')
    sim_time = {'use_sim_time': True}

    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=cfg_padrao),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('trajetoria', default_value='nenhuma',
                              description='nenhuma | reta | quadrado | circulo'),
        DeclareLaunchArgument('v', default_value='0.15'),
        DeclareLaunchArgument('w', default_value='0.8'),
        DeclareLaunchArgument('lado', default_value='1.0'),

        Node(package='robo_tf', executable='tf_sonares', name='tf_sonares',
             parameters=[sim_time, {'config_file': cfg}]),
        Node(package='robo_tf', executable='pontos_sonar', name='pontos_sonar',
             parameters=[sim_time, {'config_file': cfg}]),
        Node(package='robo_tf', executable='trajetoria', name='trajetoria',
             condition=LaunchConfigurationNotEquals('trajetoria', 'nenhuma'),
             parameters=[sim_time, {
                 'tipo': LaunchConfiguration('trajetoria'),
                 'v': LaunchConfiguration('v'),
                 'w': LaunchConfiguration('w'),
                 'lado': LaunchConfiguration('lado'),
             }]),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', os.path.join(share, 'rviz', 'robo.rviz')],
             parameters=[sim_time]),
    ])
