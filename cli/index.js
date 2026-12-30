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

// Minimal command router for the `rclnodejs` CLI.
//
// Pure JavaScript: top-level help, version, and scaffolding never load the
// native addon or initialize ROS 2.

import { CliError, EXIT_CODES, loadCliPackageInfo } from './common.js';
import {
  CREATE_PACKAGE_HELP,
  createPackageCommand,
} from './commands/create_package.js';
import { interfaceCommand } from './commands/interface.js';

const COMMANDS = new Map([
  [createPackageCommand.name, createPackageCommand],
  [interfaceCommand.name, interfaceCommand],
]);

const MAIN_HELP = `Usage: rclnodejs <command> [options]

CLI for scaffolding and working with rclnodejs projects.

Commands:
  create-package <name>   Create a JavaScript or TypeScript ROS 2 package
  interface show <type>   Show a ROS 2 definition and project bindings
  help [command]          Show help for the CLI or a command

Global options:
  -h, --help              Show help
  -V, --version           Show CLI version

Standalone executables also provided by rclnodejs:
  generate-ros-messages   Generate JavaScript/TypeScript ROS 2 interfaces
  rclnodejs-web           Start the rclnodejs web runtime
  rosocket                Start the rosocket WebSocket bridge

Exit codes:
  0  Success
  1  Command or runtime failure
  2  Invalid CLI usage or arguments

Run "rclnodejs <command> --help" for command options.
`;

function getCommandHelp(commandName) {
  if (!commandName) return MAIN_HELP;
  const command = COMMANDS.get(commandName);
  return command ? command.help : null;
}

/**
 * Execute the `rclnodejs` CLI with the given arguments and optional runtime
 * overrides. Returns the process exit code without calling `process.exit()`.
 *
 * @param {string[]} [argv] - CLI arguments excluding `node` and script path.
 * @param {object} [runtime]
 * @param {{ write: (s: string) => void }} [runtime.stdout]
 * @param {{ write: (s: string) => void }} [runtime.stderr]
 * @param {string} [runtime.cwd]
 * @param {string} [runtime.cliPackageRoot]
 * @param {NodeJS.ProcessEnv} [runtime.env]
 * @param {Function} [runtime.runSubprocess]
 * @returns {Promise<number>}
 */
async function runCli(argv = [], runtime = {}) {
  const stdout = runtime.stdout || process.stdout;
  const stderr = runtime.stderr || process.stderr;

  try {
    if (argv.length === 0) {
      stdout.write(MAIN_HELP);
      return EXIT_CODES.OK;
    }

    const firstArg = argv[0];
    if (firstArg === '-h' || firstArg === '--help') {
      stdout.write(MAIN_HELP);
      return EXIT_CODES.OK;
    }

    if (firstArg === '-V' || firstArg === '--version') {
      const cliInfo = loadCliPackageInfo(runtime.cliPackageRoot);
      stdout.write(`${cliInfo.name} ${cliInfo.version || 'unknown'}\n`);
      return EXIT_CODES.OK;
    }

    if (firstArg === 'help') {
      if (argv.length > 2) {
        throw new CliError(
          `Unexpected argument for "help": ${argv[2]}`,
          EXIT_CODES.USAGE
        );
      }
      const helpText = getCommandHelp(argv[1]);
      if (!helpText) {
        throw new CliError(`Unknown command: ${argv[1]}`, EXIT_CODES.USAGE);
      }
      stdout.write(helpText);
      return EXIT_CODES.OK;
    }

    const command = COMMANDS.get(firstArg);
    if (command) {
      return await command.run(argv.slice(1), runtime);
    }

    if (firstArg.startsWith('-')) {
      throw new CliError(`Unknown option: ${firstArg}`, EXIT_CODES.USAGE);
    }

    throw new CliError(`Unknown command: ${firstArg}`, EXIT_CODES.USAGE);
  } catch (err) {
    if (err instanceof CliError) {
      stderr.write(`error: ${err.message}\n`);
      if (err.exitCode === EXIT_CODES.USAGE) {
        stderr.write('Run "rclnodejs --help" for usage.\n');
      }
      return err.exitCode;
    }
    stderr.write(`error: ${err && err.message ? err.message : String(err)}\n`);
    return EXIT_CODES.ERROR;
  }
}

export { CREATE_PACKAGE_HELP, EXIT_CODES, MAIN_HELP, runCli };
