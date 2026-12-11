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

// ROS 2 package generator for JavaScript and TypeScript rclnodejs projects.
//
// Pure JavaScript: never loads the native addon. Delegates ROS 2 package
// skeleton creation to `ros2 pkg create` with an argument array (no shell
// interpolation), then overlays rendered template files without running
// `npm install` automatically.

import { spawn } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { CliError, EXIT_CODES, loadCliPackageInfo } from '../common.js';

const DEFAULT_DESCRIPTION = 'TODO: Package description';
const TEMPLATES_ROOT = fileURLToPath(new URL('../templates', import.meta.url));
const TEMPLATE_SUFFIX = '.tmpl';
const CMAKE_RULES_FILENAME = 'CMakeLists.rules.cmake';
const SHARED_LAUNCH_TEMPLATE = path.join(
  TEMPLATES_ROOT,
  'launch',
  'example.launch.py.tmpl'
);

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
 * @param {string} cmakeRules
 * @returns {{ changed: boolean, content: string }}
 */
function patchCMakeLists(content, cmakeRules) {
  if (/^\s*install\s*\(/m.test(content)) {
    return { changed: false, content };
  }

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
 * Replace `{{key}}` placeholders in a template string.
 *
 * @param {string} content
 * @param {Record<string, string>} variables
 * @returns {string}
 */
function renderTemplate(content, variables) {
  return content.replace(/\{\{(\w+)\}\}/g, (match, key) =>
    Object.hasOwn(variables, key) ? variables[key] : match
  );
}

/**
 * Render a `package.json.tmpl` file via JSON serialization so metadata strings
 * with quotes, backslashes, or newlines remain valid JSON.
 *
 * @param {string} templatePath
 * @param {{ name: string, description: string, rclnodejsVersion: string }} metadata
 * @returns {string}
 */
function renderPackageManifest(
  templatePath,
  { name, description, rclnodejsVersion }
) {
  const manifest = JSON.parse(fs.readFileSync(templatePath, 'utf8'));
  manifest.name = name;
  manifest.description = description;
  manifest.dependencies = {
    ...manifest.dependencies,
    rclnodejs: rclnodejsVersion,
  };
  return `${JSON.stringify(manifest, null, 2)}\n`;
}

/**
 * Recursively collect `*.tmpl` files under a template directory in sorted order.
 *
 * @param {string} dir
 * @param {string} [rootDir=dir]
 * @returns {Array<{ sourcePath: string, targetRelPath: string }>}
 */
function collectTemplateFiles(dir, rootDir = dir) {
  const entries = fs
    .readdirSync(dir, { withFileTypes: true })
    .sort((a, b) => a.name.localeCompare(b.name));
  const files = [];
  for (const entry of entries) {
    const fullPath = path.join(dir, entry.name);
    if (entry.isDirectory()) {
      files.push(...collectTemplateFiles(fullPath, rootDir));
    } else if (entry.isFile() && entry.name.endsWith(TEMPLATE_SUFFIX)) {
      const relPath = path
        .relative(rootDir, fullPath)
        .split(path.sep)
        .join('/');
      files.push({
        sourcePath: fullPath,
        targetRelPath: relPath.slice(0, -TEMPLATE_SUFFIX.length),
      });
    }
  }
  return files;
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
 * Generate a JavaScript or TypeScript ROS 2 package configured for rclnodejs.
 *
 * @param {object} options
 * @param {string} options.packageName
 * @param {string} [options.description]
 * @param {string|null} [options.destinationDirectory]
 * @param {boolean} [options.typescript=false]
 * @param {object} [runtime]
 * @returns {Promise<object>}
 */
async function generatePackage(options, runtime = {}) {
  const typescript = Boolean(options.typescript);
  const description = options.description || DEFAULT_DESCRIPTION;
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
    `--description=${description}`,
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
    description
  );
  if (packageXmlPatch.changed) {
    fs.writeFileSync(packageXmlPath, packageXmlPatch.content, 'utf8');
  }

  const templateDir = path.join(
    TEMPLATES_ROOT,
    typescript ? 'typescript' : 'javascript'
  );
  const cmakePath = path.join(packageDir, 'CMakeLists.txt');
  if (!fs.existsSync(cmakePath)) {
    throw new CliError(
      `Expected CMakeLists.txt was not created: ${cmakePath}`,
      EXIT_CODES.ERROR
    );
  }
  const cmakeRules = fs.readFileSync(
    path.join(templateDir, CMAKE_RULES_FILENAME),
    'utf8'
  );
  const cmakePatch = patchCMakeLists(
    fs.readFileSync(cmakePath, 'utf8'),
    cmakeRules
  );
  if (cmakePatch.changed) {
    fs.writeFileSync(cmakePath, cmakePatch.content, 'utf8');
  }

  removeEmptyIncludeDir(packageDir, options.packageName);

  const templateVars = {
    packageName: options.packageName,
    nodeName: toRosNodeName(options.packageName),
  };

  const templateFiles = collectTemplateFiles(templateDir);
  const hasLaunchTemplate = templateFiles.some(
    (file) => file.targetRelPath === 'launch/example.launch.py'
  );
  if (!hasLaunchTemplate) {
    templateFiles.unshift({
      sourcePath: SHARED_LAUNCH_TEMPLATE,
      targetRelPath: 'launch/example.launch.py',
    });
  }

  const createdFiles = [];
  for (const { sourcePath, targetRelPath } of templateFiles) {
    const content =
      targetRelPath === 'package.json'
        ? renderPackageManifest(sourcePath, {
            name: options.packageName,
            description,
            rclnodejsVersion,
          })
        : renderTemplate(fs.readFileSync(sourcePath, 'utf8'), templateVars);
    const fullPath = path.join(packageDir, targetRelPath);
    fs.mkdirSync(path.dirname(fullPath), { recursive: true });
    fs.writeFileSync(fullPath, content, 'utf8');
    createdFiles.push(targetRelPath);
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

export { DEFAULT_DESCRIPTION, generatePackage };
