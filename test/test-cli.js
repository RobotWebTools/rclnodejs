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

import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { EXIT_CODES, runCli } from '../cli/index.js';

const repoRoot = path.resolve(
  path.dirname(fileURLToPath(import.meta.url)),
  '..'
);
const repoPkg = JSON.parse(
  fs.readFileSync(path.join(repoRoot, 'package.json'), 'utf8')
);

async function run(argv, options = {}) {
  let stdout = '';
  let stderr = '';
  const code = await runCli(argv, {
    stdout: { write: (s) => (stdout += String(s)) },
    stderr: { write: (s) => (stderr += String(s)) },
    ...options,
  });
  return { code, stdout, stderr };
}

function createFakeRosSubprocess(calls = []) {
  return async (command, args, opts) => {
    calls.push({ command, args, cwd: opts.cwd });
    const pkgName = args[2];
    const getArg = (flag, fallback) => {
      const prefix = `${flag}=`;
      const inline = args.find((arg) => arg.startsWith(prefix));
      if (inline !== undefined) return inline.slice(prefix.length);
      const idx = args.indexOf(flag);
      return idx !== -1 && idx + 1 < args.length ? args[idx + 1] : fallback;
    };
    const destDir = getArg('--destination-directory', opts.cwd);
    const description = getArg('--description', 'TODO: Package description');
    const pkgDir = path.join(destDir, pkgName);
    fs.mkdirSync(path.join(pkgDir, 'src'), { recursive: true });
    fs.mkdirSync(path.join(pkgDir, 'include', pkgName), { recursive: true });
    fs.writeFileSync(
      path.join(pkgDir, 'package.xml'),
      `<?xml version="1.0"?>
<package format="3">
  <name>${pkgName}</name>
  <version>0.0.0</version>
  <description>${description}</description>
  <license>TODO: License declaration</license>
</package>
`
    );
    fs.writeFileSync(
      path.join(pkgDir, 'CMakeLists.txt'),
      `cmake_minimum_required(VERSION 3.8)
project(${pkgName})
find_package(ament_cmake REQUIRED)
ament_package()
`
    );
    return { status: 0, signal: null, error: null };
  };
}

function assertSharedCMakeRules(cmake) {
  assert.match(
    cmake,
    /if\(NOT AMENT_CMAKE_SYMLINK_INSTALL\)\s+set\(node_install_permissions USE_SOURCE_PERMISSIONS\)/
  );
  const exclusions = cmake.match(
    /list\(APPEND AMENT_LINT_AUTO_EXCLUDE([^)]+)\)/
  );
  assert.ok(exclusions);
  const excluded = exclusions[1].trim().split(/\s+/);
  for (const linter of ['cppcheck', 'uncrustify']) {
    assert.ok(excluded.includes(`ament_cmake_${linter}`));
  }
  for (const [linter, target] of [
    ['flake8', 'launch'],
    ['pep257', 'launch'],
    ['lint_cmake', 'CMakeLists.txt'],
    ['xmllint', 'package.xml'],
  ]) {
    assert.ok(excluded.includes(`ament_cmake_${linter}`));
    assert.ok(cmake.includes(`ament_${linter}(${target})`));
  }
}

describe('rclnodejs CLI', function () {
  let tmpRoot;

  beforeEach(function () {
    tmpRoot = fs.mkdtempSync(path.join(os.tmpdir(), 'rclnodejs-cli-test-'));
  });

  afterEach(function () {
    fs.rmSync(tmpRoot, { recursive: true, force: true });
  });

  it('shows help and version', async function () {
    const help = await run(['--help'], { env: {} });
    assert.equal(help.code, EXIT_CODES.OK);
    assert.match(help.stdout, /Usage: rclnodejs <command>/);
    assert.match(help.stdout, /\bcreate-package\b/);
    assert.equal(help.stderr, '');

    const cmdHelp = await run(['create-package', '--help'], { env: {} });
    assert.equal(cmdHelp.code, EXIT_CODES.OK);
    assert.match(
      cmdHelp.stdout,
      /Usage: rclnodejs create-package <package-name>/
    );
    assert.match(cmdHelp.stdout, /--typescript/);

    const version = await run(['--version'], { env: {} });
    assert.equal(version.code, EXIT_CODES.OK);
    assert.equal(version.stdout, `rclnodejs ${repoPkg.version}\n`);
  });

  it('rejects invalid usage with exit code 2', async function () {
    const invalidCases = [
      ['unknown-cmd'],
      ['create-package'],
      ['create-package', 'my_pkg', '--unknown-flag'],
      ['create-package', 'Invalid-Ros-Pkg'],
    ];

    for (const argv of invalidCases) {
      const res = await run(argv, { cwd: tmpRoot });
      assert.equal(res.code, EXIT_CODES.USAGE, `argv=${JSON.stringify(argv)}`);
      assert.equal(res.stdout, '');
      assert.match(res.stderr, /^error:/);
    }
  });

  it('scaffolds a JavaScript ROS 2 package', async function () {
    const calls = [];
    const res = await run(
      [
        'create-package',
        'my_ros_app',
        '--destination-directory',
        tmpRoot,
        '--description',
        'Demo package',
      ],
      {
        cwd: tmpRoot,
        env: { ROS_DISTRO: 'jazzy' },
        runSubprocess: createFakeRosSubprocess(calls),
      }
    );

    assert.equal(res.code, EXIT_CODES.OK, res.stderr);
    assert.match(res.stdout, /Created JavaScript rclnodejs package/);
    assert.equal(calls.length, 1);
    assert.equal(calls[0].command, 'ros2');
    assert.deepEqual(calls[0].args, [
      'pkg',
      'create',
      'my_ros_app',
      '--build-type',
      'ament_cmake',
      '--description=Demo package',
      '--destination-directory',
      tmpRoot,
    ]);

    const pkgDir = path.join(tmpRoot, 'my_ros_app');
    for (const file of [
      'package.xml',
      'CMakeLists.txt',
      'launch/example.launch.py',
      'package.json',
      'src/index.js',
    ]) {
      assert.ok(fs.existsSync(path.join(pkgDir, file)), file);
    }
    assert.equal(fs.existsSync(path.join(pkgDir, 'README.md')), false);
    assert.equal(fs.existsSync(path.join(pkgDir, 'include')), false);

    const manifest = JSON.parse(
      fs.readFileSync(path.join(pkgDir, 'package.json'), 'utf8')
    );
    assert.equal(manifest.name, 'my_ros_app');
    assert.equal(manifest.type, 'module');
    assert.equal(manifest.main, 'src/index.js');
    assert.equal(manifest.scripts.start, 'node src/index.js');
    assert.equal(manifest.description, 'Demo package');
    assert.equal(manifest.dependencies.rclnodejs, `^${repoPkg.version}`);

    const packageXml = fs.readFileSync(
      path.join(pkgDir, 'package.xml'),
      'utf8'
    );
    for (const dep of [
      'ament_index_python',
      'launch',
      'launch_ros',
      'std_msgs',
    ]) {
      assert.match(packageXml, new RegExp(`<exec_depend>${dep}</exec_depend>`));
    }

    const launchFile = fs.readFileSync(
      path.join(pkgDir, 'launch', 'example.launch.py'),
      'utf8'
    );
    assert.match(launchFile, /'src'/);

    const cmake = fs.readFileSync(path.join(pkgDir, 'CMakeLists.txt'), 'utf8');
    const guardIndex = cmake.indexOf(
      'if(NOT IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/node_modules")'
    );
    const installFilesIndex = cmake.indexOf('install(FILES');
    const amentIndex = cmake.indexOf('ament_package()');
    assert.ok(
      guardIndex >= 0 &&
        installFilesIndex > guardIndex &&
        amentIndex > installFilesIndex
    );
    assertSharedCMakeRules(cmake);
    assert.match(
      cmake,
      /install\(DIRECTORY\s+src\s+node_modules\s+DESTINATION share\/\$\{PROJECT_NAME\}\/\s+\$\{node_install_permissions\}\s*\)/
    );
    assert.doesNotMatch(cmake, /DESTINATION share\/\$\{PROJECT_NAME\}\/dist/);
  });

  it('scaffolds a TypeScript ROS 2 package', async function () {
    const calls = [];
    const res = await run(
      [
        'create-package',
        'my_ts_app',
        '--typescript',
        '--destination-directory',
        tmpRoot,
      ],
      {
        cwd: tmpRoot,
        env: { ROS_DISTRO: 'jazzy' },
        runSubprocess: createFakeRosSubprocess(calls),
      }
    );

    assert.equal(res.code, EXIT_CODES.OK, res.stderr);
    assert.match(res.stdout, /Created TypeScript rclnodejs package/);
    assert.equal(calls.length, 1);

    const pkgDir = path.join(tmpRoot, 'my_ts_app');
    for (const file of [
      'package.xml',
      'CMakeLists.txt',
      'launch/example.launch.py',
      'package.json',
      'tsconfig.json',
      'src/index.ts',
    ]) {
      assert.ok(fs.existsSync(path.join(pkgDir, file)), file);
    }
    assert.equal(fs.existsSync(path.join(pkgDir, 'src', 'index.js')), false);

    const manifest = JSON.parse(
      fs.readFileSync(path.join(pkgDir, 'package.json'), 'utf8')
    );
    assert.equal(manifest.main, 'dist/index.js');
    assert.equal(manifest.scripts.build, 'tsc');
    assert.equal(manifest.scripts.dev, 'npm run build && node dist/index.js');
    assert.equal(manifest.scripts.start, 'node dist/index.js');
    assert.equal(manifest.dependencies.rclnodejs, `^${repoPkg.version}`);
    assert.ok(manifest.devDependencies.typescript);
    assert.ok(manifest.devDependencies['@types/node']);

    const launchFile = fs.readFileSync(
      path.join(pkgDir, 'launch', 'example.launch.py'),
      'utf8'
    );
    assert.match(launchFile, /'dist'/);

    const tsconfig = JSON.parse(
      fs.readFileSync(path.join(pkgDir, 'tsconfig.json'), 'utf8')
    );
    assert.equal(tsconfig.compilerOptions.outDir, './dist');

    const cmake = fs.readFileSync(path.join(pkgDir, 'CMakeLists.txt'), 'utf8');
    const guardIndex = cmake.indexOf(
      'if(NOT IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/node_modules")'
    );
    const tsBuildIndex = cmake.indexOf(
      'add_custom_target(${PROJECT_NAME}_ts_build ALL'
    );
    const installFilesIndex = cmake.indexOf('install(FILES');
    assert.ok(
      guardIndex >= 0 &&
        tsBuildIndex > guardIndex &&
        installFilesIndex > tsBuildIndex
    );
    assertSharedCMakeRules(cmake);
    assert.match(
      cmake,
      /install\(DIRECTORY\s+dist\s+node_modules\s+DESTINATION share\/\$\{PROJECT_NAME\}\/\s+\$\{node_install_permissions\}\s*\)/
    );
    assert.doesNotMatch(cmake, /DESTINATION share\/\$\{PROJECT_NAME\}\/dist/);
  });

  it('handles existing package directory and ros2 failures', async function () {
    fs.mkdirSync(path.join(tmpRoot, 'existing_pkg'));
    let called = false;
    const existsRes = await run(
      ['create-package', 'existing_pkg', '--destination-directory', tmpRoot],
      {
        cwd: tmpRoot,
        runSubprocess: async () => {
          called = true;
          return { status: 0, signal: null, error: null };
        },
      }
    );
    assert.equal(existsRes.code, EXIT_CODES.ERROR);
    assert.match(existsRes.stderr, /already exists/i);
    assert.equal(called, false);

    const failRes = await run(
      ['create-package', 'failed_pkg', '--destination-directory', tmpRoot],
      {
        cwd: tmpRoot,
        runSubprocess: async () => ({ status: 3, signal: null, error: null }),
      }
    );
    assert.equal(failRes.code, 3);
    assert.match(failRes.stderr, /exit code 3/);
    assert.doesNotMatch(failRes.stdout, /Created /);
  });

  it('handles leading-hyphen and XML special characters in description', async function () {
    const calls = [];
    const hyphenRes = await run(
      [
        'create-package',
        'hyphen_pkg',
        '--description=-foo',
        '--destination-directory',
        tmpRoot,
      ],
      {
        cwd: tmpRoot,
        env: { ROS_DISTRO: 'jazzy' },
        runSubprocess: createFakeRosSubprocess(calls),
      }
    );
    assert.equal(hyphenRes.code, EXIT_CODES.OK, hyphenRes.stderr);
    assert.ok(calls[0].args.includes('--description=-foo'));

    const xmlDesc = 'Robots & sensors <demo> $&';
    const xmlRes = await run(
      [
        'create-package',
        'xml_pkg',
        `--description=${xmlDesc}`,
        '--destination-directory',
        tmpRoot,
      ],
      {
        cwd: tmpRoot,
        env: { ROS_DISTRO: 'jazzy' },
        runSubprocess: createFakeRosSubprocess(calls),
      }
    );
    assert.equal(xmlRes.code, EXIT_CODES.OK, xmlRes.stderr);

    const pkgDir = path.join(tmpRoot, 'xml_pkg');
    const packageXml = fs.readFileSync(
      path.join(pkgDir, 'package.xml'),
      'utf8'
    );
    assert.match(
      packageXml,
      /<description>Robots &amp; sensors &lt;demo&gt; \$&amp;<\/description>/
    );
    const manifest = JSON.parse(
      fs.readFileSync(path.join(pkgDir, 'package.json'), 'utf8')
    );
    assert.equal(manifest.description, xmlDesc);
  });
});
