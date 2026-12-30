# rclnodejs CLI

The [rclnodejs](../README.md) CLI is a Node.js companion to the ROS 2 CLI (`ros2`).

| ROS 2 CLI | rclnodejs CLI | What `rclnodejs` adds |
| --- | --- | --- |
| `ros2 pkg create` | `npx rclnodejs create-package` | A JavaScript or TypeScript starter node, npm scripts, CMake rules and a launch file. |
| `ros2 interface show` | `npx rclnodejs interface show` | Paths to your project's generated bindings and checks for missing or mismatched types. |

The CLI requires **rclnodejs 2.4.0 or later**, [Node.js](https://nodejs.org/en/) 20.20.2 or later, and a sourced [ROS 2](https://docs.ros.org/) environment.

## `create-package`

```bash
npx rclnodejs create-package my_ros_app  # Add --typescript for TypeScript
cd my_ros_app
npm install
npm start                               # TypeScript: npm run dev
```

To launch with ROS 2 instead, run these commands after `npm install`:

```bash
colcon build --packages-select my_ros_app
source install/setup.bash
ros2 launch my_ros_app example.launch.py
```

Check the starter node's output in another terminal with `ros2 topic echo /foo std_msgs/msg/String`.

## `interface show`

From your `rclnodejs` project, inspect a message, service or action:

```bash
npx rclnodejs interface show geometry_msgs/msg/PoseStamped
npx rclnodejs interface show example_interfaces/srv/AddTwoInts
npx rclnodejs interface show example_interfaces/action/Fibonacci
```

If `ros2 interface show` finds the type but your project's bindings are missing or mismatched, source the workspace that provides the type and run `npx generate-ros-messages` in your project.
