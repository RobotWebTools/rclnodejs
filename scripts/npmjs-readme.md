# rclnodejs

`rclnodejs` is a Node.js client library for [ROS 2](https://www.ros.org/) with JavaScript and TypeScript APIs. It supports topics, services, actions, parameters, lifecycle nodes, RxJS subscriptions, and Electron and browser apps.

Supported ROS 2 distributions: Humble, Jazzy, Lyrical, and Rolling.

Start with [Writing Your First rclnodejs Nodes](https://github.com/RobotWebTools/rclnodejs/blob/develop/tutorials/writing-your-first-rclnodejs-nodes.md) for setup, topics, and service calls.

```javascript
import rclnodejs from 'rclnodejs';

await rclnodejs.init();
const node = new rclnodejs.Node('publisher_example_node');
const publisher = node.createPublisher('std_msgs/msg/String', 'topic');
publisher.publish(`Hello ROS 2 from rclnodejs`);
node.spin();
```

## Installation

Prerequisites: [Node.js](https://nodejs.org/en/) >= 20.20.2 and a sourced [ROS 2 SDK](https://docs.ros.org/en/lyrical/Installation.html).

```bash
source /opt/ros/<distro>/setup.bash
npm i rclnodejs
```

Prebuilt binaries cover Ubuntu 22.04 (Humble), 24.04 (Jazzy), and 26.04 (Lyrical) on x64 and arm64. Other platforms build from source. Set `RCLNODEJS_FORCE_BUILD=1` to force compilation, or see the [build guide](https://github.com/RobotWebTools/rclnodejs/blob/develop/docs/BUILDING.md) for source and GitHub installs.

## CLI

The [rclnodejs CLI](https://github.com/RobotWebTools/rclnodejs/blob/develop/cli/README.md) is a Node.js companion to the ROS 2 CLI (`ros2`) for developing ROS 2 applications in JavaScript and TypeScript.

```bash
npx rclnodejs create-package my_ros_app # add --typescript for TypeScript
cd my_ros_app && npm install
colcon build --packages-select my_ros_app
source install/setup.bash
ros2 launch my_ros_app example.launch.py
```

Run `npx rclnodejs --help` to list all available commands.

## Bring ROS 2 to the Web

### Typed Web SDK

[rclnodejs/web](https://github.com/RobotWebTools/rclnodejs/blob/develop/web/README.md) supports `call`, `publish`, and `action` over WebSocket or HTTP/SSE. The SDK requires WebSocket for `subscribe` and action cancellation.

The SDK derives payload types from the generated TypeScript declarations. The runtime supports allow-list access control and OpenAPI 3.1 export.

With the [runtime](https://github.com/RobotWebTools/rclnodejs/blob/develop/web/README.md#server) and a ROS `/add_two_ints` service running:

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

### WebSocket URLs Without an SDK

[rosocket](https://github.com/RobotWebTools/rclnodejs/blob/develop/rosocket/README.md) exposes one topic or service per WebSocket connection using only built-in browser `WebSocket` and `JSON` APIs.

```bash
npx rosocket --host 127.0.0.1 --port 9000 --topic /chatter:std_msgs/msg/String
```

## TypeScript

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

Use `import rclnodejs from 'rclnodejs'` as in the example above.

## Message Generation

JavaScript bindings and TypeScript declarations for sourced ROS 2 `.msg`, `.srv`, and `.action` interfaces are generated automatically during `npm install`. After adding new ROS interface packages, source their workspace and run:

```bash
npx generate-ros-messages
```

## Documentation and Examples

- Reference: [Tutorials](https://github.com/RobotWebTools/rclnodejs/tree/develop/tutorials) (including [Observable Subscriptions](https://github.com/RobotWebTools/rclnodejs/blob/develop/tutorials/observable-subscriptions.md)), [API Documentation](https://robotwebtools.github.io/rclnodejs/docs/index.html)
- Examples and demos: [Web](https://github.com/RobotWebTools/rclnodejs/tree/develop/demo/web), [Electron](https://github.com/RobotWebTools/rclnodejs/tree/develop/demo/electron), [TypeScript](https://github.com/RobotWebTools/rclnodejs/tree/develop/demo/typescript), [JavaScript](https://github.com/RobotWebTools/rclnodejs/tree/develop/example), and [rosocket](https://github.com/RobotWebTools/rclnodejs/tree/develop/demo/rosocket)
- Project docs: [FAQ](https://github.com/RobotWebTools/rclnodejs/blob/develop/docs/FAQ.md), [Building from Scratch](https://github.com/RobotWebTools/rclnodejs/blob/develop/docs/BUILDING.md), and [Benchmarks](https://github.com/RobotWebTools/rclnodejs/blob/develop/benchmark/README.md)

## License

Licensed under [Apache 2.0](https://github.com/RobotWebTools/rclnodejs/blob/develop/LICENSE).
