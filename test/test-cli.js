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
import { spawnSync } from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { EXIT_CODES, runCli } from '../cli/index.js';
import { validateInterface } from '../cli/interface_validator.js';
import generateAction from '../rosidl_gen/templates/action-template.cjs';
import generateService from '../rosidl_gen/templates/service-template.cjs';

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

  it('shows interface help without a ROS environment or project', async function () {
    const options = { cwd: tmpRoot, env: {} };
    const help = await run(['interface', 'show', '--help'], options);
    assert.equal(help.code, EXIT_CODES.OK, help.stderr);
    assert.match(help.stdout, /Usage: rclnodejs interface show <type>/);
    assert.equal(
      (await run(['help', 'interface'], options)).stdout,
      help.stdout
    );
    assert.match((await run(['--help'], options)).stdout, /interface show/);
  });

  it('rejects invalid usage with exit code 2', async function () {
    const invalidCases = [
      ['unknown-cmd'],
      ['interface'],
      ['interface', 'list'],
      ['interface', 'show'],
      ['interface', 'show', 'std_msgs/String'],
      ['interface', 'show', 'pkg/other/Type'],
      ['interface', 'show', '../msg/String'],
      ['interface', 'show', 'std_msgs/msg/String', 'extra'],
      ['interface', 'show', 'std_msgs/msg/String', '--unknown'],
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

  describe('interface show', function () {
    const type = 'custom_msgs/msg/Envelope';
    const args = ['interface', 'show', type];
    let projectRoot;
    let options;

    function bindingFile(target) {
      const [pkg] = target.split('/');
      const dir = path.join(projectRoot, 'generated', pkg);
      fs.mkdirSync(dir, { recursive: true });
      return path.join(dir, `${target.replaceAll('/', '__')}.js`);
    }

    function writeSchema(target, fields = [], identity = target) {
      const [pkgName, , msgName] = identity.split('/');
      const schema = { msgName, baseType: { pkgName, type: msgName }, fields };
      fs.writeFileSync(
        bindingFile(target),
        `class Wrapper { static get ROSMessageDef() { return ${JSON.stringify(schema)}; } }`
      );
    }

    function writeEntry(target, kind, identity = target) {
      const [pkgName, subFolder, interfaceName] = identity.split('/');
      const info = { pkgName, subFolder, interfaceName };
      const source =
        kind === 'action'
          ? generateAction({ actionInfo: info })
          : generateService({ serviceInfo: info });
      fs.writeFileSync(
        bindingFile(target),
        `throw new Error("must not load");\n${source}`
      );
    }

    function inspect(target) {
      return run(['interface', 'show', target], {
        cwd: tmpRoot,
        runSubprocess: async () => ({ status: 0 }),
      });
    }

    beforeEach(function () {
      projectRoot = path.join(tmpRoot, 'node_modules', 'rclnodejs');
      fs.mkdirSync(path.join(projectRoot, 'types'), { recursive: true });
      fs.writeFileSync(
        path.join(projectRoot, 'package.json'),
        JSON.stringify({ name: 'rclnodejs', version: '2.1.0' })
      );
      fs.writeFileSync(
        path.join(projectRoot, 'types', 'interfaces.d.ts'),
        "    'custom_msgs/msg/Envelope': custom_msgs.msg.Envelope,\n" +
          "    'custom_msgs/srv/Lookup': custom_msgs.srv.LookupConstructor,\n" +
          "    'custom_msgs/action/Move': custom_msgs.action.MoveConstructor,\n"
      );
      options = {
        cwd: tmpRoot,
        runSubprocess: async (command, argv, { stdout }) => {
          assert.equal(command, 'ros2');
          assert.deepEqual(argv, args);
          stdout.write('std_msgs/Header header\n  string frame_id\n');
          return { status: 0 };
        },
      };
    });

    it('accepts a linked installation with --preserve-symlinks', function () {
      writeSchema(type);
      const target = path.join(tmpRoot, 'workspace-package');
      fs.renameSync(projectRoot, target);
      fs.symlinkSync(target, projectRoot, 'junction');

      const result = spawnSync(
        process.execPath,
        [
          '--preserve-symlinks',
          '--input-type=module',
          '-e',
          `import { runCli } from './cli/index.js';
           process.exitCode = await runCli(process.argv.slice(2), {
             cwd: process.argv[1],
             runSubprocess: async () => ({ status: 0 }),
           });`,
          tmpRoot,
          ...args,
        ],
        { cwd: repoRoot, encoding: 'utf8' }
      );
      assert.equal(result.status, EXIT_CODES.OK, result.stderr);
      assert.match(result.stdout, /rclnodejs 2\.1\.0/);
      assert.match(result.stdout, /Schema: available/);
    });

    it('does not fall back to the CLI installation outside a project', async function () {
      const result = await run(args, { cwd: path.dirname(tmpRoot) });
      assert.equal(result.code, EXIT_CODES.ERROR);
      assert.match(result.stderr, /npm install rclnodejs/);
      assert.equal(result.stdout, '');
    });

    it('rejects an incompatible project before invoking ROS', async function () {
      fs.writeFileSync(
        path.join(projectRoot, 'package.json'),
        JSON.stringify({ name: 'rclnodejs', version: '0.21.4' })
      );
      const result = await run(args, options);
      assert.equal(result.code, EXIT_CODES.ERROR);
      assert.match(result.stderr, /Incompatible package.*0\.21\.4/);
      assert.equal(result.stdout, '');
    });

    it('keeps the ROS definition visible when project bindings are missing', async function () {
      fs.writeFileSync(
        path.join(projectRoot, 'types', 'interfaces.d.ts'),
        "    'custom_msgs/msg/EnvelopeExtra': custom_msgs.msg.EnvelopeExtra,\n"
      );
      assert.throws(() => validateInterface(type, projectRoot), {
        code: 'INCOMPLETE_INTERFACE_BINDINGS',
        details: {
          modulePath: path.join(
            projectRoot,
            'generated',
            'custom_msgs',
            'custom_msgs__msg__Envelope.js'
          ),
          declarations: path.join(projectRoot, 'types', 'interfaces.d.ts'),
          hasJavaScript: false,
          declared: false,
          missing: ['Envelope'],
          mismatches: [],
        },
      });
      const result = await run(args, options);
      assert.equal(result.code, EXIT_CODES.ERROR);
      assert.match(result.stdout, /std_msgs\/Header header\n  string frame_id/);
      assert.match(result.stdout, /rclnodejs 2\.1\.0/);
      assert.ok(result.stdout.includes(fs.realpathSync(projectRoot)));
      assert.match(result.stdout, /JavaScript: .*Envelope\.js .*missing/);
      assert.match(result.stdout, /TypeScript: .*interfaces\.d\.ts .*missing/);
      assert.match(result.stdout, /Schema: missing/);
      assert.match(result.stderr, /npx generate-ros-messages/);
      assert.equal(fs.existsSync(path.join(projectRoot, 'generated')), false);
    });

    it('checks transitive message dependencies through array fields', async function () {
      writeSchema(type, [
        { type: { pkgName: 'std_msgs', type: 'Header', isArray: true } },
      ]);
      writeSchema('std_msgs/msg/Header', [
        {
          name: 'start',
          type: { pkgName: 'builtin_interfaces', type: 'Time' },
        },
        { name: 'end', type: { pkgName: 'builtin_interfaces', type: 'Time' } },
      ]);
      const result = await run(args, options);
      assert.equal(result.code, EXIT_CODES.ERROR);
      assert.match(
        result.stdout,
        /Schema: missing \(builtin_interfaces\/msg\/Time\)/
      );
      assert.match(result.stderr, /generate-ros-messages/);

      writeSchema('builtin_interfaces/msg/Time', [
        { type: { isPrimitiveType: true, type: 'int32' } },
      ]);
      const complete = await run(args, options);
      assert.equal(complete.code, EXIT_CODES.OK, complete.stderr);
      assert.match(complete.stdout, /Schema: available/);
    });

    it('checks nested fields in custom messages named like primitive wrappers', async function () {
      const target = 'custom_msgs/msg/Int32';
      fs.writeFileSync(
        path.join(projectRoot, 'types', 'interfaces.d.ts'),
        "    'custom_msgs/msg/Int32': custom_msgs.msg.Int32,\n"
      );
      writeSchema(target, [
        { name: 'header', type: { pkgName: 'std_msgs', type: 'Header' } },
      ]);

      const missing = await inspect(target);
      assert.equal(missing.code, EXIT_CODES.ERROR);
      assert.match(missing.stdout, /Schema: missing \(std_msgs\/msg\/Header\)/);

      writeSchema('std_msgs/msg/Header');
      const complete = await inspect(target);
      assert.equal(complete.code, EXIT_CODES.OK, complete.stderr);
    });

    it('rejects a schema for another message or package', async function () {
      for (const identity of [
        'custom_msgs/msg/Other',
        'other_msgs/msg/Envelope',
      ]) {
        writeSchema(type, [], identity);
        const result = await run(args, options);
        assert.equal(result.code, EXIT_CODES.ERROR, identity);
        assert.match(result.stdout, /Schema: mismatch/);
        assert.ok(result.stdout.includes(identity));
        assert.match(result.stderr, /generate-ros-messages/);
      }
    });

    it('resolves primitive wrappers from field types without parsing imports', async function () {
      writeSchema(type, [
        { type: { isPrimitiveType: true, type: 'string' } },
        { type: { isPrimitiveType: true, type: 'uint8', isArray: true } },
        { type: { isPrimitiveType: true, type: 'int32' } },
      ]);
      const result = await run(args, options);
      assert.equal(result.code, EXIT_CODES.ERROR);
      assert.match(
        result.stdout,
        /Schema: missing \(std_msgs\/msg\/String, std_msgs\/msg\/UInt8\)/
      );
    });

    it('identifies missing service schemas without executing project code', async function () {
      writeEntry('custom_msgs/srv/Lookup', 'srv');
      writeSchema('custom_msgs/srv/Lookup_Request');
      const result = await inspect('custom_msgs/srv/Lookup');
      assert.equal(result.code, EXIT_CODES.ERROR);
      assert.match(result.stdout, /Schema: missing \(Response\)/);
      assert.match(result.stderr, /generate-ros-messages/);
    });

    it('rejects swapped service and action entries even with matching parts', async function () {
      const service = 'custom_msgs/srv/Lookup';
      const action = 'custom_msgs/action/Move';
      for (const part of ['Request', 'Response'])
        writeSchema(`${service}_${part}`);
      for (const part of ['Goal', 'Result', 'Feedback'])
        writeSchema(`${action}_${part}`);
      for (const [target, identity] of [
        [service, 'custom_msgs/srv/Other'],
        [service, 'custom_msgs/action/Lookup'],
        [action, 'other_msgs/action/Move'],
      ]) {
        writeEntry(target, target.split('/')[1], identity);
        const result = await inspect(target);
        assert.equal(result.code, EXIT_CODES.ERROR, target);
        assert.ok(
          result.stdout.includes(
            `Schema: mismatch (expected ${target}, found ${identity})`
          )
        );
      }
    });

    it('checks action helpers, their service parts and shared action messages', async function () {
      const action = 'custom_msgs/action/Move';
      writeEntry(action, 'action');
      for (const part of ['Goal', 'Result', 'Feedback'])
        writeSchema(`${action}_${part}`);
      writeSchema(`${action}_FeedbackMessage`, [
        { type: { pkgName: 'custom_msgs', type: 'Move_Feedback' } },
      ]);
      for (const service of [
        `${action}_SendGoal`,
        `${action}_GetResult`,
        'action_msgs/srv/CancelGoal',
      ]) {
        writeEntry(service, 'srv');
        writeSchema(`${service}_Request`);
        writeSchema(`${service}_Response`);
      }
      writeSchema('action_msgs/msg/GoalStatusArray');
      const complete = await inspect(action);
      assert.equal(complete.code, EXIT_CODES.OK, complete.stdout);

      for (const dependency of [
        `${action}_SendGoal`,
        `${action}_GetResult_Response`,
        `${action}_FeedbackMessage`,
        'action_msgs/srv/CancelGoal',
        'action_msgs/msg/GoalStatusArray',
      ]) {
        const file = bindingFile(dependency);
        fs.renameSync(file, `${file}.bak`);
        const result = await inspect(action);
        fs.renameSync(`${file}.bak`, file);
        assert.equal(result.code, EXIT_CODES.ERROR, dependency);
        assert.match(result.stdout, /Schema: missing/);
        assert.ok(result.stdout.includes(dependency), result.stdout);
      }
    });

    it('reports ROS failures separately from missing generation', async function () {
      const result = await run(args, {
        cwd: tmpRoot,
        runSubprocess: async () => ({ error: new Error('spawn ros2 ENOENT') }),
      });
      assert.equal(result.code, EXIT_CODES.ERROR);
      assert.equal(result.stdout, '');
      assert.match(result.stderr, /Source your ROS 2 environment/);
      assert.doesNotMatch(result.stderr, /generate-ros-messages/);
    });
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
