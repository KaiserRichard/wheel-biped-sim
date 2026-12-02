from pathlib import Path
import shlex
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.actions import RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start(context):
    share = Path(get_package_share_directory('wbr_hal'))
    output = Path(LaunchConfiguration('output_dir').perform(context)).resolve()
    schedule = Path(LaunchConfiguration('delay_schedule').perform(context)).resolve()
    output.mkdir(parents=True, exist_ok=True)
    csv_path = output / 'command_ages.csv'
    svg_path = output / 'command_ages.svg'
    for path in (csv_path, svg_path, output / 'command_ages.csv.partial'):
        if path.exists():
            raise RuntimeError(f'Use a new output_dir; artifact already exists: {path}')

    description_args = [
        'xacro', str(share / 'description' / 'wbr.ros2_control.xacro'),
        f'model_path:={share / "data" / "draw_001.xml"}',
        f'command_age_csv:={csv_path}', f'delay_schedule:={schedule}', 'demo_cycles:=3330',
    ]
    description = ParameterValue(Command([shlex.join(description_args)]), value_type=str)
    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': description}], output='screen',
    )
    manager = Node(
        package='controller_manager', executable='ros2_control_node',
        parameters=[str(share / 'config' / 'controllers.yaml')],
        remappings=[('robot_description', '/robot_description')], output='screen',
    )
    spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', 'effort_forward_controller',
                   '--controller-manager-timeout', '20', '-p',
                   str(share / 'config' / 'controllers.yaml')], output='screen',
    )
    source = Node(package='wbr_hal', executable='effort_sine_controller.py', output='screen')
    plot = ExecuteProcess(
        cmd=[sys.executable, '-m', 'wbr_hal.plot_command_ages', str(csv_path), str(svg_path),
             '--cycles', '3330', '--schedule', str(schedule), '--wait', '90'], output='screen',
    )

    def after_spawn(event, _context):
        if event.returncode != 0:
            raise RuntimeError(f'Controller spawner failed ({event.returncode})')
        return [source]

    def after_plot(event, _context):
        if event.returncode != 0:
            raise RuntimeError(f'Command log validation/plot failed ({event.returncode})')
        return [Shutdown(reason='HAL command log validated and plotted')]

    return [
        RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=after_spawn)),
        RegisterEventHandler(OnProcessExit(target_action=plot, on_exit=after_plot)),
        state_publisher, manager, spawner, plot,
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('wbr_hal'))
    return LaunchDescription([
        DeclareLaunchArgument('output_dir', default_value='results/ros2'),
        DeclareLaunchArgument('delay_schedule', default_value=str(share / 'config' / 'delay_schedule.yaml')),
        OpaqueFunction(function=start),
    ])
