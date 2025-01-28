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

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node, SetUseSimTime
from launch.substitutions import LaunchConfiguration
from launch.conditions import LaunchConfigurationNotEquals


def generate_launch_description():
    elements = [
        DeclareLaunchArgument("mode"),
        DeclareLaunchArgument("config_file"),
        DeclareLaunchArgument("robot_namespace"),
        SetUseSimTime(True, condition=LaunchConfigurationNotEquals("mode", "live")),
        Node(
            package="romea_control_switcher",
            executable="switcher",
            exec_name="switcher",
            name="control_switcher",
            namespace=LaunchConfiguration("robot_namespace"),
            parameters=[
                LaunchConfiguration("config_file"),
                {"robot_name": LaunchConfiguration("robot_namespace")},
            ],
            # ros_arguments=["--log-level", "debug"]
        ),
    ]
    return LaunchDescription(elements)
