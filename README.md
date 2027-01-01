# rclnodejs - The ROS 2 Client Library for JavaScript

[![npm](https://img.shields.io/npm/v/rclnodejs)](https://www.npmjs.com/package/rclnodejs)
[![npm downloads](https://img.shields.io/npm/dm/rclnodejs)](https://www.npmjs.com/package/rclnodejs)
[![GitHub stars](https://img.shields.io/github/stars/RobotWebTools/rclnodejs)](https://github.com/RobotWebTools/rclnodejs/stargazers)
[![Coverage Status](https://coveralls.io/repos/github/RobotWebTools/rclnodejs/badge.svg?branch=develop)](https://coveralls.io/github/RobotWebTools/rclnodejs?branch=develop)
[![node](https://img.shields.io/node/v/rclnodejs)](https://nodejs.org/en/download/releases/)
[![TypeScript](https://img.shields.io/npm/types/rclnodejs)](https://www.npmjs.com/package/rclnodejs)

| **ROS 2 Distro** | **CI Status** |
| :---: | :---: |
| [![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy%20%7C%20Lyrical%20%7C%20Rolling-blue?logo=ros)](https://www.ros.org/) | [![Linux x64](https://github.com/RobotWebTools/rclnodejs/actions/workflows/linux-x64-push-test.yml/badge.svg?branch=develop)](https://github.com/RobotWebTools/rclnodejs/actions/workflows/linux-x64-push-test.yml?query=branch%3Adevelop)<br>[![Linux arm64](https://github.com/RobotWebTools/rclnodejs/actions/workflows/linux-arm64-push-test.yml/badge.svg?branch=develop)](https://github.com/RobotWebTools/rclnodejs/actions/workflows/linux-arm64-push-test.yml?query=branch%3Adevelop)<br>[![Windows](https://github.com/RobotWebTools/rclnodejs/actions/workflows/windows-push-test.yml/badge.svg?branch=develop)](https://github.com/RobotWebTools/rclnodejs/actions/workflows/windows-push-test.yml?query=branch%3Adevelop)<br>[![ASan](https://github.com/RobotWebTools/rclnodejs/actions/workflows/linux-x64-asan-test.yml/badge.svg?branch=develop)](https://github.com/RobotWebTools/rclnodejs/actions/workflows/linux-x64-asan-test.yml?query=branch%3Adevelop) |

[![Nightly Compatibility](https://github.com/RobotWebTools/rclnodejs/actions/workflows/nightly-compatibility.yml/badge.svg?branch=develop&event=schedule)](https://github.com/RobotWebTools/rclnodejs/actions/workflows/nightly-compatibility.yml?query=branch%3Adevelop+event%3Aschedule)

*Nightly Compatibility checks: ROS Rolling [nightlies](https://github.com/ros2/ros2/releases/tag/release-rolling-nightlies) with Node.js 27 [alpha](https://nodejs.org/en/about/previous-releases). See the [build documentation](./docs/BUILDING.md#nightly-compatibility-checks).*

**rclnodejs** is a Node.js client library for [ROS 2](https://www.ros.org/) with JavaScript and TypeScript APIs. It supports topics, services, actions, parameters, lifecycle nodes, RxJS subscriptions, and Electron and browser apps.

Start with [Writing Your First rclnodejs Nodes](./tutorials/writing-your-first-rclnodejs-nodes.md) for setup, topics, and service calls.

```javascript
import rclnodejs from 'rclnodejs';

await rclnodejs.init();
const node = new rclnodejs.Node('publisher_example_node');
const publisher = node.createPublisher('std_msgs/msg/String', 'topic');
publisher.publish(`Hello ROS 2 from rclnodejs`);
node.spin();
```

## Documentation

- Reference: [Tutorials](./tutorials/), [API Documentation](https://robotwebtools.github.io/rclnodejs/docs/index.html), [Web SDK guide](./web/README.md), [rosocket](./rosocket/README.md), [CLI guide](./cli/README.md)
- Project docs: [FAQ and Known Issues](./docs/FAQ.md), [Building from Scratch](./docs/BUILDING.md), [Efficient Usage Tips](./docs/EFFICIENCY.md), [Contributing](./docs/CONTRIBUTING.md)

## Installation

Prerequisites: [Node.js](https://nodejs.org/en/) >= 20.20.2 and a sourced [ROS 2 SDK](https://docs.ros.org/en/lyrical/Installation.html).

```bash
source /opt/ros/<distro>/setup.bash
npm i rclnodejs
```

Prebuilt binaries cover Ubuntu 22.04 (Humble), 24.04 (Jazzy), and 26.04 (Lyrical) on x64 and arm64. Other platforms build from source. Set `RCLNODEJS_FORCE_BUILD=1` to force compilation, or use the [Dockerfile](./Dockerfile) for container development.

To install an unpublished branch (`npm install RobotWebTools/rclnodejs#<branch>`) or build from a source checkout, see the [build guide](./docs/BUILDING.md).

## CLI

[rclnodejs CLI](./cli/README.md) scaffolds JavaScript and TypeScript ROS 2 `ament_cmake` packages with launch files and CMake build/install rules, migrating package creation from [rclnodejs-cli](https://github.com/RobotWebTools/rclnodejs-cli/).

```bash
npx rclnodejs create-package my_ros_app # add --typescript for TypeScript
cd my_ros_app && npm install
colcon build --packages-select my_ros_app
source install/setup.bash
ros2 launch my_ros_app example.launch.py
```

## Bring ROS 2 to the Web

### Typed Web SDK

[rclnodejs/web](./web/README.md) supports `call`, `publish`, and `action` over WebSocket or HTTP/SSE. The SDK requires WebSocket for `subscribe` and action cancellation.

The SDK derives payload types from the generated TypeScript declarations. The runtime supports allow-list access control and OpenAPI 3.1 export.

With the [runtime](./web/README.md#server) and a ROS `/add_two_ints` service running:

```ts
import type {} from 'rclnodejs';
import { connect } from 'rclnodejs/web';

const ros = await connect('ws://localhost:9000/capability');
const reply = await ros.call<'example_interfaces/srv/AddTwoInts'>(
  '/add_two_ints',
  { a: '2n', b: '40n' }
);
console.log(reply.sum);
await ros.close();
```

See the [Fibonacci browser demo](./demo/web/api-playground/javascript/README.md#fibonacci-actions), [3D manipulator](./demo/web/manipulator/), and all [web demos](./demo/web/README.md).

### WebSocket URLs Without an SDK

[rosocket](./rosocket/README.md) exposes one topic or service per WebSocket connection using only built-in browser `WebSocket` and `JSON` APIs.

```bash
npx rosocket --host 127.0.0.1 --port 9000 --topic /chatter:std_msgs/msg/String
```

## Using rclnodejs with TypeScript

The package includes TypeScript declarations. Use `NodeNext` module resolution in `tsconfig.json`:

```jsonc
{
  "compilerOptions": {
    "module": "NodeNext",
    "moduleResolution": "NodeNext",
    "target": "es2022",
  },
}
```

See the [TypeScript demos](./demo/typescript/).

## ROS 2 Interface Message Generation

JavaScript bindings and TypeScript declarations for sourced ROS 2 `.msg`, `.srv`, and `.action` interfaces are generated during `npm install`. After adding ROS interface packages, source their workspace and run:

```bash
npx generate-ros-messages
```

For custom `.idl` files in a source checkout, run `npm run generate-messages-idl`.

In `.msg`, `.srv`, and `.action` files, `char` is a ROS alias for `uint8`. Scalars use the range 0–255, and arrays use `Uint8Array` by default. Use `int8` for signed values. This does not change native IDL `char`.

## More

- Electron: desktop ROS 2 apps and Electron Forge packaging in [demo/electron/](./demo/electron/), including the Three.js [manipulator](./demo/electron/manipulator/).
- Observable subscriptions: [RxJS](https://rxjs.dev/) topic observables in the [Observable Subscriptions Tutorial](./tutorials/observable-subscriptions.md).
- Benchmarks: topic publishing and service request-response measurements for rclnodejs v2.3.2, rclcpp, and rclpy on ROS 2 Lyrical in [benchmark/README.md](./benchmark/README.md).
- Examples from a clone: run `npm install && node example/topics/publisher/publisher-example.mjs` (see [example/](./example/) and [tutorials/](./tutorials/)).

## Contributing

Please read the [Contributing Guide](./docs/CONTRIBUTING.md) before making a pull request.

Thanks to all [contributors](CONTRIBUTORS.md)!

## AI-Assisted Contributions

For AI-assisted contributions, read the [policy and contributor workflow](./docs/CONTRIBUTING.md#ai-assisted-contributions).

## License

Licensed under [Apache 2.0](https://github.com/RobotWebTools/rclnodejs/blob/develop/LICENSE).
