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

import { spawn } from 'node:child_process';
import fs from 'node:fs';
import { createRequire } from 'node:module';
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

function resolveProjectPackage(cwd) {
  const project = createRequire(path.join(cwd, 'package.json'));
  let manifest;
  try {
    manifest = project.resolve('rclnodejs/package.json');
  } catch (error) {
    if (error.code !== 'MODULE_NOT_FOUND') throw error;
  }

  for (let dir = cwd; manifest; dir = path.dirname(dir)) {
    const local = path.join(dir, 'node_modules', 'rclnodejs', 'package.json');
    if (
      manifest === path.join(dir, 'package.json') ||
      (fs.existsSync(local) &&
        fs.realpathSync(local) === fs.realpathSync(manifest))
    ) {
      const root = path.dirname(manifest);
      const { name, version } = loadCliPackageInfo(root);
      if (name !== 'rclnodejs' || !version?.startsWith('2.')) {
        throw new CliError(
          `Incompatible package at ${root}: expected rclnodejs 2.x, found ${name} ${version || 'unknown'}.`
        );
      }
      return { root, version };
    }
    if (dir === path.dirname(dir)) break;
  }
  throw new CliError(
    `Cannot resolve a local rclnodejs installation from ${cwd}. Run "npm install rclnodejs" in your project.`
  );
}

/**
 * Spawn a child process using an argument array, streaming stdout/stderr and
 * forwarding termination signals cleanly.
 *
 * @param {string} command
 * @param {string[]} args
 * @param {object} options
 * @param {string} options.cwd
 * @param {NodeJS.ProcessEnv} options.env
 * @param {{ write: (s: string) => void }} options.stdout
 * @param {{ write: (s: string) => void }} options.stderr
 * @returns {Promise<{ status: number|null, signal: NodeJS.Signals|null, error: Error|null }>}
 */
function spawnSubprocess(command, args, { cwd, env, stdout, stderr }) {
  return new Promise((resolve) => {
    let settled = false;
    const finish = (result) => {
      if (settled) return;
      settled = true;
      process.off('SIGINT', onSigint);
      process.off('SIGTERM', onSigterm);
      resolve(result);
    };

    const child = spawn(command, args, {
      cwd,
      env,
      shell: false,
      stdio: ['ignore', 'pipe', 'pipe'],
    });

    const onSigint = () => {
      if (!child.killed) child.kill('SIGINT');
    };
    const onSigterm = () => {
      if (!child.killed) child.kill('SIGTERM');
    };
    process.on('SIGINT', onSigint);
    process.on('SIGTERM', onSigterm);

    if (child.stdout) {
      child.stdout.on('data', (chunk) => stdout.write(chunk.toString()));
    }
    if (child.stderr) {
      child.stderr.on('data', (chunk) => stderr.write(chunk.toString()));
    }

    child.on('error', (error) => {
      finish({ status: null, signal: null, error });
    });

    child.on('close', (status, signal) => {
      finish({ status, signal, error: null });
    });
  });
}

export {
  CliError,
  EXIT_CODES,
  loadCliPackageInfo,
  resolveProjectPackage,
  spawnSubprocess,
};
