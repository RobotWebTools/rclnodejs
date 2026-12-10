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

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const DEFAULT_CLI_PACKAGE_ROOT = path.resolve(
  path.dirname(fileURLToPath(import.meta.url)),
  '..'
);

const EXIT_CODES = Object.freeze({
  OK: 0,
  ERROR: 1,
  USAGE: 2,
});

class CliError extends Error {
  /**
   * @param {string} message
   * @param {number} [exitCode=EXIT_CODES.ERROR]
   */
  constructor(message, exitCode = EXIT_CODES.ERROR) {
    super(message);
    this.name = 'CliError';
    this.exitCode = exitCode;
  }
}

/**
 * Read name and version metadata from the CLI's own package manifest.
 *
 * @param {string} [cliPackageRoot]
 * @returns {{ name: string, version: string|null }}
 */
function loadCliPackageInfo(cliPackageRoot = DEFAULT_CLI_PACKAGE_ROOT) {
  const manifestPath = path.join(path.resolve(cliPackageRoot), 'package.json');
  try {
    const data = JSON.parse(fs.readFileSync(manifestPath, 'utf8'));
    return {
      name: typeof data.name === 'string' ? data.name : 'rclnodejs',
      version: typeof data.version === 'string' ? data.version : null,
    };
  } catch {
    return {
      name: 'rclnodejs',
      version: null,
    };
  }
}

/**
 * Build the default ROS 2 node name for a validated package name.
 *
 * @param {string} packageName
 * @returns {string}
 */
function toRosNodeName(packageName) {
  return `${packageName}_node`;
}

/**
 * Build the generated `package.json` content.
 *
 * @param {object} options
 * @param {string} options.name
 * @param {string} options.description
 * @param {string} options.rclnodejsVersion
 * @param {boolean} [options.typescript=false]
 * @param {Record<string, string>|null} [options.devDependencies=null]
 * @returns {string}
 */
function renderPackageJson({
  name,
  description,
  rclnodejsVersion,
  typescript = false,
  devDependencies = null,
}) {
  const manifest = {
    name,
    version: '0.0.0',
    description,
    type: 'module',
    main: typescript ? 'dist/index.js' : 'src/index.js',
    ...(typescript ? { types: 'dist/index.d.ts' } : {}),
    scripts: typescript
      ? {
          build: 'tsc',
          start: 'npm run build && node dist/index.js',
          'check-types': 'tsc --noEmit',
          'generate-messages': 'generate-ros-messages',
          test: 'echo "Error: no test specified" && exit 1',
        }
      : {
          start: 'node src/index.js',
          'generate-messages': 'generate-ros-messages',
          test: 'echo "Error: no test specified" && exit 1',
        },
    dependencies: {
      rclnodejs: rclnodejsVersion,
    },
    ...(devDependencies ? { devDependencies: { ...devDependencies } } : {}),
  };
  return `${JSON.stringify(manifest, null, 2)}\n`;
}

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

const CMAKE_RULES_JS = `# Install rules added by rclnodejs create-package
install(FILES
  package.json
  DESTINATION share/\${PROJECT_NAME}/
)

# Copy JavaScript sources into share/\${PROJECT_NAME}/dist
install(DIRECTORY
  src/
  DESTINATION share/\${PROJECT_NAME}/dist
  OPTIONAL
)

install(DIRECTORY
  config
  dist
  launch
  node_modules
  DESTINATION share/\${PROJECT_NAME}/
  OPTIONAL
)
`;

const CMAKE_RULES_TS = `# Build and install rules added by rclnodejs create-package
if(WIN32)
  find_program(NPM_EXECUTABLE NAMES npm.cmd npm REQUIRED)
else()
  find_program(NPM_EXECUTABLE NAMES npm REQUIRED)
endif()

add_custom_target(\${PROJECT_NAME}_ts_build ALL
  COMMAND \${NPM_EXECUTABLE} run build
  WORKING_DIRECTORY \${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "Building TypeScript sources for \${PROJECT_NAME}"
)

install(FILES
  package.json
  DESTINATION share/\${PROJECT_NAME}/
)

install(DIRECTORY
  dist
  DESTINATION share/\${PROJECT_NAME}/
)

install(DIRECTORY
  config
  launch
  node_modules
  DESTINATION share/\${PROJECT_NAME}/
  OPTIONAL
)
`;

/**
 * Return the CMake build/install snippet for either JavaScript or TypeScript.
 *
 * @param {boolean} [typescript=false]
 * @returns {string}
 */
function getCMakeRules(typescript = false) {
  return typescript ? CMAKE_RULES_TS : CMAKE_RULES_JS;
}

export {
  CliError,
  EXIT_CODES,
  getCMakeRules,
  loadCliPackageInfo,
  renderLaunchFile,
  renderPackageJson,
  toRosNodeName,
};
