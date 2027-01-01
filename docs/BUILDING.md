# Build rclnodejs

## Requirements

- **ROS 2:** Humble, Jazzy, Lyrical, or Rolling. Follow the [Linux](https://docs.ros.org/en/lyrical/Installation/Ubuntu-Install-Debians.html) or [Windows](https://docs.ros.org/en/lyrical/Installation/Windows-Install-Binary.html) installation guide for your distro. Use `--merge-install` when building ROS from source.
- **Node.js:** runtime minimum **20.20.2**. For source development, use **Node 24.11+ in the 24.x line**; the bundler also supports **22.18+ in the 22.x line** and **26+**. Published npm packages already contain the bundles.
- **npm:** use **11.19.0** for source development to avoid npm 10 dependency-resolution failures. This is not a requirement for installing the published package.
- **Native build tools:** Python 3 and the [node-gyp prerequisites](https://github.com/nodejs/node-gyp#installation). Python 2 is unsupported. On Windows, use a Visual Studio Native Tools command prompt. The Windows `py` launcher is optional when Python is available in the activated environment or on `PATH`.

### C++ Toolchain Requirements

- **Linux:** C++17 for Humble/Jazzy; C++20 for Lyrical/Rolling.
- **Windows:** MSBuild inherits the Node/Electron headers' compiler settings; the ROS-specific `cflags_cc` entries do not configure MSVC. Node 20 headers select C++17 even for Lyrical/Rolling, so verify the generated flags before using that combination.

Electron native builds use their own headers and memory-cage handling; the npm runtime's exact Node patch-version minimum is not enforced against those headers.

Native compatibility branches for ROS releases older than Humble have been
removed. Humble and newer API differences remain handled by the build and
runtime code; recognizing a historical distro name does not imply build support.

## Build from Source

```bash
git clone https://github.com/RobotWebTools/rclnodejs.git
cd rclnodejs
npm install --global npm@11.19.0
```

Load your ROS environment in the same terminal. For a Linux binary installation:

```bash
source /opt/ros/jazzy/setup.bash
```

Replace `jazzy` with your distro. For a source installation, source `<install-prefix>/local_setup.bash`. On Windows:

```bat
call C:\path\to\ros2\local_setup.bat
```

Then install and build:

```bash
npm install
npm run build:dist
```

`npm install` uses a prebuilt native addon or builds one, then generates ROS interfaces. `build:dist` creates the ESM/CommonJS package entry points in `dist/`. Source examples can run without this bundling step.

To refresh stale interfaces, including caches reused after skipping install hooks, run `npm run generate-messages` with ROS sourced. The command prepares the native addon before generating messages and TypeScript declarations.

### Python selection for interface generation

On Linux and macOS, the ROS interface parser uses `python3` without probing or checking overrides. On Windows, it selects and verifies a Python 3 interpreter in this order:

1. `RCLNODEJS_PYTHON`, if set.
2. `PYTHON`, if set.
3. The active Pixi/Conda interpreter at `%CONDA_PREFIX%\python.exe`.
4. `python`, then `python3`, on `PATH`.
5. The `py -3` launcher.

Windows explicit overrides must contain only an executable name or path, without added
quotes or command-line arguments. Paths containing spaces are supported. An
invalid explicit override is an error, not a reason to silently use a different
interpreter. The selected interpreter must also be able to import the ROS Python
modules used by the interface parser; activate ROS/Pixi before installing or
generating messages.

For example, from an activated Pixi PowerShell session, an override can be
derived without assuming any installation directory:

```powershell
$env:RCLNODEJS_PYTHON = python -c "import sys; print(sys.executable)"
npm.cmd run generate-messages
```

This setting controls interface generation. Native compilation uses node-gyp's
separate Python discovery; consult node-gyp's configuration if its interpreter
also needs to be selected explicitly.

### Native Addon Lookup

The loader first tries a prebuild in `prebuilds/<platform>-<arch>/` that exactly
matches the ROS distribution, Ubuntu release and Node/Electron runtime. If none
loads, it checks node-gyp's `build/Debug/rclnodejs.node`, then
`build/Release/rclnodejs.node`, relative to the installed package root. Debug
keeps priority so development and sanitizer builds are not hidden by a Release
copy. If no local addon loads, the loader attempts a source rebuild.

`RCLNODEJS_FORCE_BUILD=1` bypasses the prebuild and existing-build checks and
rebuilds first. Legacy `bindings` locations such as `compiled/`, `out/`,
`addon-build/` and `lib/binding/` are no longer searched;
`NODE_BINDINGS_COMPILED_DIR` is no longer used. Custom builds must use the
node-gyp output directories or the existing tagged prebuild layout.

## Build and Run with Docker

The [Dockerfile](../Dockerfile) provides a source-development environment with **Rolling, Node 24 LTS, and npm 11.19.0** by default:

```bash
docker build -t rclnodejs .
docker run --rm -it rclnodejs
```

Override `ROS_DISTRO`, `NODE_MAJOR_VER`, or `BRANCH` with `--build-arg`. The image clones the selected GitHub branch (default: `develop`), **not the local checkout**, and its entrypoint loads ROS automatically.

Source examples run directly; execute `npm run build:dist` inside the container before using bundled package entry points. The image does not include the extra Electron/Xvfb dependencies for the full test suite.

## Tests

With ROS sourced and the native addon built:

| Command                | Purpose                                                                                              |
| ---------------------- | ---------------------------------------------------------------------------------------------------- |
| `npm test`             | Mocha, TypeScript, and Electron tests.                                                               |
| `npm run test:rosidl`  | Check generated wrappers and bidirectional serialization against `rclpy` in both generation modes.   |
| `npm run test:package` | Build bundles and validate an installed tarball using the existing addon; install hooks are skipped. |
| `npm run lint`         | JavaScript and native-code linting.                                                                  |

On Linux, Electron tests need GUI libraries and, when headless, `xvfb-run`; see the [CI dependency setup](../.github/workflows/linux-x64-build-and-test.yml). Packaging tests require a bundler-supported Node version. The pack-based CLI tests are skipped on Node 20; ordinary runtime tests still run.

Linux CI uses official ROS base images for Humble, Jazzy, Lyrical, and Rolling on x64 and ARM64. Both Linux build workflows share [test dependency setup](../.github/actions/setup-ros2-apt/action.yml) and explicitly load ROS before building. Rolling keeps Node 26 coverage and the ARM64 IDL suite; its image is not guaranteed to match the latest upstream source.

Windows CI covers Humble, Jazzy, and Lyrical, with full tests on Lyrical. Windows Rolling is not covered by CI.

### ROSIDL message verification

The Linux x64 Lyrical job runs `npm run test:rosidl` on pull requests and pushes.
To reproduce it locally, use Node.js 24, source ROS 2 Lyrical with `rclpy`,
`rosidl_runtime_py` and `test_msgs` installed, and run `npm install` to build
the Release addon.
The check generates standard and direct IDL bindings in temporary directories,
leaving the checkout's `generated/` cache intact.

It checks plain-object reconstruction, copying and fixed array lengths for
generated wrappers. Each mode tests the messages registered in the ament index
for its source format (`.msg` for standard generation, `.idl` for direct IDL).
Messages with both formats use the same defaults and deterministic samples in
both modes. IDL-only messages are checked only in IDL mode. A missing expected
wrapper or a mismatch in either direction, including forwarding through a
JavaScript plain object, fails the command.

The console report groups checks by generation mode and shows passed/total counts. The wrapper count includes generated service and action message classes, so it can exceed the number of ROS message types. Fixed-size array checks count individual primitive array fields. Each cross-language check uses two samples per message type (default and populated), while stateful checks count individual operations.

For each populated message with fields, the verifier reuses one instance across a seeded sequence of assignments, in-place edits, invalid replacements and resizes as applicable. After each step it checks the previous copy, the JavaScript and native views, and repeated serialization against `rclpy`. It also checks that resized compound sequences release their old buffers.

Pull request and push workflows use `GITHUB_RUN_ID` as the seed. Each new workflow run gets a different seed, while retries and reruns of the same workflow run keep it. Local runs default to `1726`.

Failures include the message type, seed and operations leading to the first mismatch. To replay a failure locally, use the seed from the log, for example `npm run test:rosidl -- --seed 52728715363`. Use `npm run --silent test:rosidl -- --json --seed 52728715363` for a machine-readable report.

### Nightly compatibility checks

The [Nightly Compatibility workflow](../.github/workflows/nightly-compatibility.yml) builds from source and runs core ROS, TypeScript, and package tests on Ubuntu 26.04 x64 with ROS Rolling nightly, the latest matching Node 27 alpha release, and bundled npm. It primarily tracks ROS nightly compatibility; Node follows published alpha releases rather than daily development builds. Alpha is still a prerelease, not a production-stability guarantee.

- **Scheduled:** daily at 00:00 Asia/Shanghai (16:00 UTC) on the default branch; execution may be delayed.
- **Manual:** use **Actions > Nightly Compatibility > Run workflow**. The `node-version` input defaults to `>=27.0.0-alpha.0 <27.0.0-beta`; use `26.X` for comparison, `27-nightly` to investigate Node development changes, or an exact alpha version to reproduce a result. The default range accepts newer Node 27 alphas but excludes beta, RC, stable, and nightly versions. The resolved runtime version is recorded in the job summary.

For pre-merge testing, enable Actions in your fork and place the workflow on its default branch.

### Coverage

```bash
npm run test:coverage
```

Reports: `coverage/lcov.info` and `coverage/lcov-report/index.html`. Local generation does not upload coverage; CI uploads only from the Lyrical/Node 24 lane.

### C++ Formatting

Run `npm run format`. It uses the npm-installed `clang-format-node` (`^4.0.3`; tested: 4.0.3 / LLVM 23.1.3) and [.clang-format](../.clang-format). No separate formatter installation is needed. The C++20 formatting mode does not set the compiler standard.

## Packaging

```bash
npm pack
```

The `prepack` hook builds the JavaScript bundles automatically.

For a release tarball with prebuilt addons, run the [NPM Publish workflow](../.github/workflows/npm-publish.yml) with `dry_run: true`, then download the `rclnodejs-npm-tarball` artifact and extract its `.tgz`.

Dry runs build and package only: they neither publish nor validate registry version availability, publishing credentials, or provenance. Tag-triggered runs and manual runs with `dry_run: false` publish to npm.
