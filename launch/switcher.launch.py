# Copyright 2022 INRAE, French National Research Institute for Agriculture, Food and Environment
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node, SetUseSimTime
from launch.substitutions import LaunchConfiguration, EqualsSubstitution
from launch.conditions import IfCondition


def generate_launch_description():
    elements = [
        DeclareLaunchArgument("mode"),
        DeclareLaunchArgument("config_file"),
        DeclareLaunchArgument("robot_namespace", default_value="robot"),
        DeclareLaunchArgument(
            name="autostart",
            description="override 'autostart' param (only if specified)",
            choices=["false", "true", ""],
            default_value="",
        ),
        SetUseSimTime(
            True, condition=IfCondition(EqualsSubstitution(LaunchConfiguration("mode"), "live"))
        ),
        OpaqueFunction(function=launch_switcher_node),
    ]
    return LaunchDescription(elements)


def launch_switcher_node(context: LaunchContext, *args, **kwargs):
    autostart_arg = LaunchConfiguration("autostart").perform(context)
    autostart_override = {"autostart": bool(autostart_arg)} if autostart_arg else {}

    return [
        Node(
            package="romea_control_switcher",
            executable="switcher",
            exec_name="switcher",
            name="control_switcher",
            namespace=LaunchConfiguration("robot_namespace"),
            parameters=[
                LaunchConfiguration("config_file"),
                {"robot_name": LaunchConfiguration("robot_namespace")},
                autostart_override,
            ],
            # ros_arguments=["--log-level", "debug"]
        ),
    ]
