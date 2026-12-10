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

// TypeScript-specific package templates for `create-package --typescript`.

import { toRosNodeName } from '../common.js';

const TYPESCRIPT_DEV_DEPENDENCIES = Object.freeze({
  '@types/node': '^26.0.0',
  typescript: '^6.0.3',
});

/**
 * Build the starter TypeScript ROS 2 publisher node (`src/index.ts`).
 *
 * @param {string} packageName - Validated ROS 2 package name.
 * @returns {string}
 */
function renderTsEntryPoint(packageName) {
  const nodeName = toRosNodeName(packageName);
  return `import rclnodejs from 'rclnodejs';

// Create a node that publishes a message to the 'foo' topic every 1 second.
// View the topic from the ROS 2 CLI:
//   ros2 topic echo /foo std_msgs/msg/String
async function main(): Promise<void> {
  await rclnodejs.init();
  const node = new rclnodejs.Node('${nodeName}');

  const publisher = node.createPublisher('std_msgs/msg/String', 'foo');
  let count = 0;
  const msg = rclnodejs.createMessageObject('std_msgs/msg/String');
  node.createTimer(1_000_000_000n, () => {
    count += 1;
    msg.data = \`msg: \${count}\`;
    publisher.publish(msg);
  });

  node.spin();
  console.log(
    "Use this command to view the node's published messages: ros2 topic echo /foo std_msgs/msg/String"
  );
}

main().catch((err: unknown) => {
  console.error(err);
  process.exitCode = 1;
});
`;
}

/**
 * Build `tsconfig.json` targeting modern Node.js ESM (`ES2022` / `NodeNext`)
 * with `outDir` aligned to `./dist` for `colcon` and `example.launch.py`.
 *
 * @returns {string}
 */
function renderTsConfig() {
  const config = {
    compilerOptions: {
      target: 'ES2022',
      module: 'NodeNext',
      moduleResolution: 'NodeNext',
      lib: ['ES2022'],
      outDir: './dist',
      rootDir: './src',
      strict: true,
      declaration: true,
      declarationMap: true,
      sourceMap: true,
      skipLibCheck: true,
      types: ['node'],
    },
    include: ['src/**/*'],
    exclude: ['node_modules', 'dist', 'build', 'install', 'log'],
  };
  return `${JSON.stringify(config, null, 2)}\n`;
}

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

export {
  CMAKE_RULES_TS,
  TYPESCRIPT_DEV_DEPENDENCIES,
  renderTsConfig,
  renderTsEntryPoint,
};
