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

// JavaScript-specific package templates for `create-package`.

import { toRosNodeName } from '../common.js';

/**
 * Build the starter JavaScript ROS 2 publisher node (`src/index.js`).
 *
 * @param {string} packageName - Validated ROS 2 package name.
 * @returns {string}
 */
function renderJsEntryPoint(packageName) {
  const nodeName = toRosNodeName(packageName);
  return `import rclnodejs from 'rclnodejs';

// Create a node that publishes a message to the 'foo' topic every 1 second.
// View the topic from the ROS 2 CLI:
//   ros2 topic echo /foo std_msgs/msg/String
async function main() {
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

main().catch((err) => {
  console.error(err);
  process.exitCode = 1;
});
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

export { CMAKE_RULES_JS, renderJsEntryPoint };
