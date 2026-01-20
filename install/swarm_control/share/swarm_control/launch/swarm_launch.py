import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_swarm_control = get_package_share_directory('swarm_control')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    world_file = os.path.join(pkg_swarm_control, 'worlds', 'closed_room.world')
    models_path = os.path.join(pkg_swarm_control, 'models')

    if 'GAZEBO_MODEL_PATH' in os.environ:
        os.environ['GAZEBO_MODEL_PATH'] += f":{models_path}"
    else:
        os.environ['GAZEBO_MODEL_PATH'] = models_path

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')),
        launch_arguments={'world': world_file}.items()
    )
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py'))
    )

    spawn_commands = []
    
    # --- CLOSE PROXIMITY TEST ---
    # TB1 and TB2 are placed very close to demonstrate collision avoidance.
    bot_positions = [
        (-1.5,  0.5, 0.01),  # tb1: Left
        (-1.0,  0.0, 0.01),  # tb2: Left (Very Close Neighbor to tb1)
        ( 1.5,  0.2, 0.01)   # tb3: Right Side (Scattered)
    ]

    for i in range(3):
        robot_name = f'tb{i+1}'
        x_pos = bot_positions[i][0]
        y_pos = bot_positions[i][1]
        z_pos = bot_positions[i][2]
        
        model_path = os.path.join(pkg_swarm_control, 'models', f'aruco_bot_{i}', 'model.sdf')
        
        spawn_commands.append(
            ExecuteProcess(
                cmd=['ros2', 'run', 'gazebo_ros', 'spawn_entity.py',
                     '-entity', robot_name, '-file', model_path,
                     '-x', str(x_pos), '-y', str(y_pos), '-z', str(z_pos),
                     '-robot_namespace', robot_name],
                output='screen'
            )
        )

    return LaunchDescription([gzserver, gzclient] + spawn_commands)

