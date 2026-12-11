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

// CLI command handler for `rclnodejs create-package`.

import { CliError, EXIT_CODES } from '../common.js';
import { DEFAULT_DESCRIPTION, generatePackage } from '../generators/package.js';

const ROS_PACKAGE_NAME_RE = /^[a-z][a-z0-9_]*$/;

const CREATE_PACKAGE_HELP = `Usage: rclnodejs create-package <package-name> [options]

Create a JavaScript or TypeScript ROS 2 package configured for rclnodejs.

Options:
      --description <text>         Package description (default: "${DEFAULT_DESCRIPTION}")
      --destination-directory <d>  Directory in which to create the package (default: current directory)
      --typescript                 Configure as a TypeScript Node.js project
  -h, --help                       Show this help
`;

const VALUE_OPTION_FIELDS = new Map([
  ['--description', 'description'],
  ['--destination-directory', 'destinationDirectory'],
]);

/**
 * Validate a ROS 2 package name.
 *
 * @param {string} packageName
 */
function validatePackageName(packageName) {
  if (!packageName || !ROS_PACKAGE_NAME_RE.test(packageName)) {
    throw new CliError(
      `Invalid ROS 2 package name "${packageName}": use lowercase letters, digits, and underscores starting with a letter.`,
      EXIT_CODES.USAGE
    );
  }
}

/**
 * Parse arguments for `rclnodejs create-package`.
 *
 * @param {string[]} argv
 * @returns {object}
 */
function parseCreatePackageArgs(argv) {
  const options = {
    help: false,
    packageName: null,
    description: DEFAULT_DESCRIPTION,
    destinationDirectory: null,
    typescript: false,
  };

  let positionalOnly = false;
  for (let i = 0; i < argv.length; i++) {
    const arg = argv[i];

    if (!positionalOnly && arg === '--') {
      positionalOnly = true;
      continue;
    }

    if (!positionalOnly && (arg === '-h' || arg === '--help')) {
      options.help = true;
      return options;
    }

    if (!positionalOnly && arg === '--typescript') {
      options.typescript = true;
      continue;
    }

    if (!positionalOnly && arg.startsWith('--')) {
      const eqIndex = arg.indexOf('=');
      const flag = eqIndex === -1 ? arg : arg.slice(0, eqIndex);
      const field = VALUE_OPTION_FIELDS.get(flag);
      if (!field) {
        throw new CliError(
          `Unknown option for "create-package": ${flag}`,
          EXIT_CODES.USAGE
        );
      }
      let value;
      if (eqIndex !== -1) {
        value = arg.slice(eqIndex + 1);
        if (!value) {
          throw new CliError(
            `Option "${flag}" requires a non-empty value.`,
            EXIT_CODES.USAGE
          );
        }
      } else {
        value = argv[i + 1];
        if (!value || value.startsWith('-')) {
          throw new CliError(
            `Option "${flag}" requires a value.`,
            EXIT_CODES.USAGE
          );
        }
        i += 1;
      }
      options[field] = value;
      continue;
    }

    if (!positionalOnly && arg.startsWith('-')) {
      throw new CliError(
        `Unknown option for "create-package": ${arg}`,
        EXIT_CODES.USAGE
      );
    }

    if (!options.packageName) {
      options.packageName = arg;
    } else {
      throw new CliError(
        `Unexpected positional argument for "create-package": ${arg}`,
        EXIT_CODES.USAGE
      );
    }
  }

  if (!options.packageName) {
    throw new CliError(
      'Missing required argument: <package-name>',
      EXIT_CODES.USAGE
    );
  }

  validatePackageName(options.packageName);

  return options;
}

/**
 * Execute the `create-package` command from CLI arguments.
 *
 * @param {string[]} argv
 * @param {object} [runtime]
 * @returns {Promise<number>}
 */
async function runCreatePackage(argv, runtime = {}) {
  const stdout = runtime.stdout || process.stdout;
  const options = parseCreatePackageArgs(argv);
  if (options.help) {
    stdout.write(CREATE_PACKAGE_HELP);
    return EXIT_CODES.OK;
  }
  await generatePackage(options, runtime);
  return EXIT_CODES.OK;
}

const createPackageCommand = Object.freeze({
  name: 'create-package',
  help: CREATE_PACKAGE_HELP,
  run: runCreatePackage,
});

export { CREATE_PACKAGE_HELP, createPackageCommand, parseCreatePackageArgs };
