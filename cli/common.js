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

export { CliError, EXIT_CODES, loadCliPackageInfo };
