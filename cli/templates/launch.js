// Copyright (c) 2026 RobotWebTools Contributors. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// ROS 2 launch file template for `create-package`.

import { toRosNodeName } from '../common.js';

/**
 * Build `launch/example.launch.py` for launching the installed Node.js entry
 * point via `ros2 launch`.
 *
 * @param {string} packageName - Validated ROS 2 package name.
 * @returns {string}
 */
function renderLaunchFile(packageName) {
  const nodeName = toRosNodeName(packageName);
  return `import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    share_directory = get_package_share_directory('${packageName}')

    # Revise path to your Node.js entry file as needed.
    start_js_file = os.path.join(
        share_directory,
        'dist',
        'index.js',
    )

    start_javascript_node = Node(
        name='${nodeName}',
        executable='node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[start_js_file],
        cwd=share_directory,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true',
        ),
        start_javascript_node,
    ])
`;
}

export { renderLaunchFile };
