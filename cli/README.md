# rclnodejs CLI

Command-line tool for scaffolding JavaScript and TypeScript ROS 2 packages with [rclnodejs](../README.md).

## Prerequisites

- [Node.js](https://nodejs.org/en/) >= 20.20.2
- Sourced [ROS 2](https://docs.ros.org/) environment (`ros2` on `PATH`, plus `colcon` to build)

```bash
source /opt/ros/<distro>/setup.bash
```

## Commands

Run via `npx rclnodejs <command>` (or `node bin/rclnodejs.js <command>` from a source checkout).

- `create-package <package-name> [options]`: Create a JavaScript or TypeScript ROS 2 package.
- `help [command]`: Show help for the CLI or a command (`-h`/`--help`, `-V`/`--version`).

Exit codes: `0` success, `1` failure, `2` invalid usage.

## `create-package`

```bash
# JavaScript (default)
npx rclnodejs create-package my_ros_app

# TypeScript
npx rclnodejs create-package my_ts_app --typescript
```

`<package-name>` must match `[a-z][a-z0-9_]*`.

| Option | Description | Default |
| --- | --- | --- |
| `--description <text>` | Package description (use `--description=<text>` if it starts with `-`) | `TODO: Package description` |
| `--destination-directory <dir>` | Existing directory to create the package in | Current directory |
| `--typescript` | Configure a TypeScript (`ES2022` / `NodeNext`) project | Off |
| `-h`, `--help` | Show help | - |

### Generated files

Delegates the base `ament_cmake` skeleton to `ros2 pkg create` and adds ESM starter files without running `npm install`:

```text
<package-name>/
├── CMakeLists.txt           # installs JS sources, or runs npm run build and installs dist/ for TS
├── package.xml
├── package.json             # ESM config, rclnodejs dependency, npm scripts
├── tsconfig.json            # --typescript only
├── launch/example.launch.py
└── src/index.js             # or src/index.ts with --typescript
```

The starter node publishes `std_msgs/msg/String` messages to `/foo` every second.

## Build and run

Install dependencies and run with npm:

```bash
cd my_ros_app
npm install
npm start          # for TypeScript: npm run dev (or npm run build && npm start)
```

Or build and launch with ROS 2 (after `npm install`):

```bash
colcon build --packages-select my_ros_app
source install/setup.bash
ros2 launch my_ros_app example.launch.py
```

Verify output in another terminal:

```bash
ros2 topic echo /foo std_msgs/msg/String
```
