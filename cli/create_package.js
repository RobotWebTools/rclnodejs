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

// JavaScript and TypeScript ROS 2 package scaffolding for
// `rclnodejs create-package`.
//
// Pure JavaScript: never loads the native addon. Delegates ROS 2 package
// skeleton creation to `ros2 pkg create` with an argument array (no shell
// interpolation), then overlays Node.js/TypeScript files without running
// `npm install` automatically.

import { spawn } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import {
  CliError,
  EXIT_CODES,
  loadCliPackageInfo,
  renderPackageJson,
} from './common.js';
import { CMAKE_RULES_JS, renderJsEntryPoint } from './templates/javascript.js';
import { renderLaunchFile } from './templates/launch.js';
import {
  CMAKE_RULES_TS,
  TYPESCRIPT_DEV_DEPENDENCIES,
  renderTsConfig,
  renderTsEntryPoint,
} from './templates/typescript.js';

const DEFAULT_DESCRIPTION = 'TODO: Package description';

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
 * Escape XML text characters for element bodies such as `<description>`.
 *
 * @param {string} text
 * @returns {string}
 */
function escapeXmlText(text) {
  return text
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;');
}

/**
 * Escape raw XML characters that `ros2 pkg create` interpolated verbatim into
 * `<description>...</description>`. Leaves already-escaped manifests unchanged.
 *
 * @param {string} content
 * @param {string} description
 * @returns {{ changed: boolean, content: string }}
 */
function patchPackageXml(content, description) {
  const escaped = escapeXmlText(description);
  if (escaped === description) {
    return { changed: false, content };
  }
  const rawTag = `<description>${description}</description>`;
  if (!content.includes(rawTag)) {
    return { changed: false, content };
  }
  return {
    changed: true,
    content: content.replace(
      rawTag,
      () => `<description>${escaped}</description>`
    ),
  };
}

/**
 * Remove the empty `include/<packageName>` and `include` directories created
 * by `ros2 pkg create --build-type ament_cmake` when unused.
 *
 * @param {string} packageDir
 * @param {string} packageName
 */
function removeEmptyIncludeDir(packageDir, packageName) {
  for (const dir of [
    path.join(packageDir, 'include', packageName),
    path.join(packageDir, 'include'),
  ]) {
    if (
      fs.existsSync(dir) &&
      fs.statSync(dir).isDirectory() &&
      fs.readdirSync(dir).length === 0
    ) {
      fs.rmdirSync(dir);
    }
  }
}

/**
 * Insert rclnodejs build/install rules into a `CMakeLists.txt` file unless
 * `install(` rules are already present. Places the rules immediately before
 * `ament_package()` when present.
 *
 * @param {string} content
 * @param {boolean} [typescript=false]
 * @returns {{ changed: boolean, content: string }}
 */
function patchCMakeLists(content, typescript = false) {
  if (/^\s*install\s*\(/m.test(content)) {
    return { changed: false, content };
  }

  const cmakeRules = typescript ? CMAKE_RULES_TS : CMAKE_RULES_JS;
  const amentMatch = /^\s*ament_package\s*\(\s*\)/m.exec(content);
  if (amentMatch) {
    const before = content.slice(0, amentMatch.index).trimEnd();
    const after = content.slice(amentMatch.index);
    return {
      changed: true,
      content: `${before}\n\n${cmakeRules}\n${after}`,
    };
  }

  return {
    changed: true,
    content: `${content.trimEnd()}\n\n${cmakeRules}`,
  };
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

/**
 * Execute `create-package` for a JavaScript or TypeScript ROS 2 package.
 *
 * @param {object} options - Parsed options from `parseCreatePackageArgs`.
 * @param {object} [runtime]
 * @returns {Promise<object>}
 */
async function createPackage(options, runtime = {}) {
  const typescript = Boolean(options.typescript);
  const stdout = runtime.stdout || process.stdout;
  const stderr = runtime.stderr || process.stderr;
  const cwd = path.resolve(runtime.cwd || process.cwd());
  const env = runtime.env || process.env;
  const runSubprocess = runtime.runSubprocess || spawnSubprocess;

  const destDir = options.destinationDirectory
    ? path.resolve(cwd, options.destinationDirectory)
    : cwd;

  if (!fs.existsSync(destDir)) {
    throw new CliError(
      `Destination directory does not exist: ${destDir}`,
      EXIT_CODES.ERROR
    );
  }
  if (!fs.statSync(destDir).isDirectory()) {
    throw new CliError(
      `Destination path is not a directory: ${destDir}`,
      EXIT_CODES.ERROR
    );
  }

  const packageDir = path.join(destDir, options.packageName);
  if (fs.existsSync(packageDir)) {
    throw new CliError(
      `Target package directory already exists: ${packageDir}`,
      EXIT_CODES.ERROR
    );
  }

  const cliInfo = loadCliPackageInfo(runtime.cliPackageRoot);
  const rclnodejsVersion = cliInfo.version ? `^${cliInfo.version}` : 'latest';

  const rosArgs = [
    'pkg',
    'create',
    options.packageName,
    '--build-type',
    'ament_cmake',
    `--description=${options.description}`,
    '--destination-directory',
    destDir,
  ];

  const rosResult = await runSubprocess('ros2', rosArgs, {
    cwd: destDir,
    env,
    stdout,
    stderr,
  });

  if (rosResult.error) {
    const hint =
      rosResult.error.code === 'ENOENT'
        ? ' Source your ROS 2 environment and ensure "ros2" is on PATH.'
        : '';
    throw new CliError(
      `Failed to run "ros2 pkg create": ${rosResult.error.message}.${hint}`,
      EXIT_CODES.ERROR
    );
  }
  if (rosResult.signal) {
    throw new CliError(
      `"ros2 pkg create" terminated by signal ${rosResult.signal}.`,
      EXIT_CODES.ERROR
    );
  }
  if (rosResult.status !== 0) {
    throw new CliError(
      `"ros2 pkg create" failed with exit code ${rosResult.status}.`,
      rosResult.status || EXIT_CODES.ERROR
    );
  }

  const packageXmlPath = path.join(packageDir, 'package.xml');
  if (!fs.existsSync(packageXmlPath)) {
    throw new CliError(
      `Expected ROS 2 manifest was not created: ${packageXmlPath}`,
      EXIT_CODES.ERROR
    );
  }
  const packageXmlPatch = patchPackageXml(
    fs.readFileSync(packageXmlPath, 'utf8'),
    options.description
  );
  if (packageXmlPatch.changed) {
    fs.writeFileSync(packageXmlPath, packageXmlPatch.content, 'utf8');
  }

  const cmakePath = path.join(packageDir, 'CMakeLists.txt');
  if (!fs.existsSync(cmakePath)) {
    throw new CliError(
      `Expected CMakeLists.txt was not created: ${cmakePath}`,
      EXIT_CODES.ERROR
    );
  }
  const cmakePatch = patchCMakeLists(
    fs.readFileSync(cmakePath, 'utf8'),
    typescript
  );
  if (cmakePatch.changed) {
    fs.writeFileSync(cmakePath, cmakePatch.content, 'utf8');
  }

  removeEmptyIncludeDir(packageDir, options.packageName);

  const languageFiles = typescript
    ? [
        ['src/index.ts', renderTsEntryPoint(options.packageName)],
        ['tsconfig.json', renderTsConfig()],
      ]
    : [['src/index.js', renderJsEntryPoint(options.packageName)]];

  const filesToWrite = [
    ['launch/example.launch.py', renderLaunchFile(options.packageName)],
    ...languageFiles,
    [
      'package.json',
      renderPackageJson({
        name: options.packageName,
        description: options.description,
        rclnodejsVersion,
        typescript,
        devDependencies: typescript ? TYPESCRIPT_DEV_DEPENDENCIES : null,
      }),
    ],
  ];

  const createdFiles = [];
  for (const [relativePath, content] of filesToWrite) {
    const fullPath = path.join(packageDir, relativePath);
    fs.mkdirSync(path.dirname(fullPath), { recursive: true });
    fs.writeFileSync(fullPath, content, 'utf8');
    createdFiles.push(relativePath);
  }

  const languageLabel = typescript ? 'TypeScript' : 'JavaScript';
  stdout.write(
    `Created ${languageLabel} rclnodejs package at ${packageDir}\n` +
      `Run "npm install" in ${packageDir} to install dependencies.\n`
  );
  return {
    packageDir,
    packageName: options.packageName,
    typescript,
    rclnodejsVersion,
    files: createdFiles,
  };
}

export { CREATE_PACKAGE_HELP, createPackage, parseCreatePackageArgs };
