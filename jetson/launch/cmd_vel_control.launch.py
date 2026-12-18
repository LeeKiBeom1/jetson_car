"""Run the velocity converter and its exclusive-mode STM32 bridge."""

from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node


def generate_launch_description():
    bridge = Node(package="stm32_bridge", executable="serial_bridge",
                  parameters=[{"control_source": "cmd_vel"}])
    converter = Node(package="stm32_bridge", executable="cmd_vel_to_rpm")

    def stop_on_exit(event, context):
        if context.is_shutdown:
            return []
        return [EmitEvent(event=Shutdown(reason="Velocity control node exited"))]

    handlers = [RegisterEventHandler(OnProcessExit(target_action=node, on_exit=stop_on_exit))
                for node in (bridge, converter)]
    return LaunchDescription([*handlers, bridge, converter])
