import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('parking_maneuver'),
        'config',
        'parking_params.yaml'
    )

    # --- Launch arguments (sorgente: bringup) ---
    # Le velocità del parcheggio sono centralizzate nel bringup e qui
    # sovrascrivono i valori dello YAML.
    arg_mapping_vel = DeclareLaunchArgument(
        'mapping_vel', default_value='0.20',
        description='Velocità avanzamento durante mappatura slot (m/s).'
    )
    arg_positioning_vel = DeclareLaunchArgument(
        'positioning_vel', default_value='0.20',
        description='Velocità in POSITIONING / EXIT_CLEAR (m/s).'
    )
    arg_park_vel = DeclareLaunchArgument(
        'park_vel', default_value='0.12',
        description='Velocità sugli archi di parcheggio entrata/uscita (m/s).'
    )
    arg_enable_pre_steer = DeclareLaunchArgument(
        'enable_pre_steer', default_value='true',
        description='Se false, salta i segmenti PRE_STEER_* (servo si sposta in marcia).'
    )

    arg_grid = DeclareLaunchArgument(
        'occupancy_grid', default_value='true',
        description='Avvia occupancy_grid_node (griglia LiDAR + linee, stalli liberi/occupati su /grid/*).'
    )

    mapping_vel = ParameterValue(LaunchConfiguration('mapping_vel'), value_type=float)
    positioning_vel = ParameterValue(LaunchConfiguration('positioning_vel'), value_type=float)
    park_vel = ParameterValue(LaunchConfiguration('park_vel'), value_type=float)
    enable_pre_steer = ParameterValue(LaunchConfiguration('enable_pre_steer'), value_type=bool)

    parking_fsm = Node(
        package='parking_maneuver',
        executable='parking_fsm',
        name='parking_fsm',
        parameters=[
            config,
            {'mapping_vel': mapping_vel},
        ],
        output='screen',
    )

    parking_executioner = Node(
        package='parking_maneuver',
        executable='parking_executioner',
        name='parking_executioner',
        parameters=[
            config,
            {'positioning_vel': positioning_vel,
             'park_vel': park_vel,
             'enable_pre_steer': enable_pre_steer},
        ],
        output='screen',
    )

    # Ostacolo frontale a corto raggio durante la manovra (pausa segmento)
    parking_obstacle_monitor = Node(
        package='parking_maneuver',
        executable='parking_obstacle_monitor',
        name='parking_obstacle_monitor',
        output='screen',
    )

    # Griglia di occupazione e stalli liberi/occupati (solo durante MAPPING) -> /grid/*
    occupancy_grid = Node(
        package='parking_maneuver',
        executable='occupancy_grid_node',
        name='occupancy_grid_node',
        parameters=[config],
        output='screen',
        condition=IfCondition(LaunchConfiguration('occupancy_grid')),
    )

    return LaunchDescription([
        arg_mapping_vel,
        arg_positioning_vel,
        arg_park_vel,
        arg_enable_pre_steer,
        arg_grid,
        parking_fsm,
        parking_executioner,
        parking_obstacle_monitor,
        occupancy_grid,
    ])
