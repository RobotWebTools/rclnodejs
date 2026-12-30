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

import path from 'node:path';
import { isInterfaceType, validateInterface } from '../interface_validator.js';
import {
  CliError,
  EXIT_CODES,
  resolveProjectPackage,
  spawnSubprocess,
} from '../common.js';

const INTERFACE_HELP = `Usage: rclnodejs interface show <type>

Show a ROS 2 definition and inspect the project's generated bindings.
Use a fully qualified message, service or action type, for example:
  rclnodejs interface show std_msgs/msg/String
  rclnodejs interface show example_interfaces/srv/AddTwoInts
  rclnodejs interface show example_interfaces/action/Fibonacci
`;

function printBindings(bindings, stdout) {
  const {
    modulePath,
    declarations,
    hasJavaScript,
    declared,
    missing,
    mismatches,
  } = bindings;
  const issues = [];
  if (missing.length) issues.push(`missing (${missing.join(', ')})`);
  if (mismatches.length) issues.push(`mismatch (${mismatches.join('; ')})`);
  stdout.write(
    `JavaScript: ${modulePath}${hasJavaScript ? '' : ' (missing)'}\n`
  );
  stdout.write(
    `TypeScript: ${declarations}${declared ? '' : ' (type missing)'}\n`
  );
  stdout.write(`Schema: ${issues.join('; ') || 'available'}\n`);
}

async function runInterface(argv, runtime = {}) {
  const stdout = runtime.stdout || process.stdout;
  const [verb, type] = argv;
  const help = (arg) => arg === '-h' || arg === '--help';
  if (help(verb) || (verb === 'show' && help(type))) {
    stdout.write(INTERFACE_HELP);
    return EXIT_CODES.OK;
  }
  if (verb !== 'show' || argv.length !== 2 || !isInterfaceType(type)) {
    throw new CliError(
      'Expected "rclnodejs interface show <package>/<msg|srv|action>/<Name>".',
      EXIT_CODES.USAGE
    );
  }

  const cwd = path.resolve(runtime.cwd || process.cwd());
  const project = resolveProjectPackage(cwd);
  const runSubprocess = runtime.runSubprocess || spawnSubprocess;
  const result = await runSubprocess('ros2', ['interface', 'show', type], {
    cwd,
    env: runtime.env || process.env,
    stdout,
    stderr: runtime.stderr || process.stderr,
  });
  if (result.error) {
    throw new CliError(
      `Failed to run "ros2 interface show": ${result.error.message}. Source your ROS 2 environment.`
    );
  }
  if (result.signal || result.status !== 0) {
    throw new CliError(
      `Could not show ${type} (${result.signal || `exit code ${result.status}`}).`
    );
  }
  stdout.write(`\nrclnodejs ${project.version} (${type})\n`);
  try {
    printBindings(validateInterface(type, project.root), stdout);
  } catch (error) {
    if (error.code !== 'INCOMPLETE_INTERFACE_BINDINGS') throw error;
    printBindings(error.details, stdout);
    throw new CliError(
      `${error.message} Source your ROS 2 workspace and run "npx generate-ros-messages" in your project.`
    );
  }
  return EXIT_CODES.OK;
}

export const interfaceCommand = Object.freeze({
  name: 'interface',
  help: INTERFACE_HELP,
  run: runInterface,
});
