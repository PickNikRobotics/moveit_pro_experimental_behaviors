# JSON Behaviors

**`json_behaviors` is an independent ROS 2 package for building, reading and exchanging JSON in MoveIt Pro.**

A JSON document is text on the blackboard. These Behaviors let an Objective work with systems that do not
use ROS without writing a new integration Behavior for each system.

## Use this package

Requires MoveIt Pro 10.x on ROS 2 Jazzy and the PickNik BehaviorTree.CPP fork.

1. Copy this directory to `<user_workspace>/src/json_behaviors/`. Keep its `LICENSE` and `NOTICE`.
2. Run `moveit_pro build user_workspace`, then restart MoveIt Pro.
3. Use the IDs below in your Objectives.

`behavior_plugin.yaml` registers `json_behaviors::JsonBehaviorsLoader` automatically. No parent Behavior
package or sibling package is required. For a setup that does not read that file, use:

```yaml
objectives:
  behavior_loader_plugins:
    json_behaviors:
      - "json_behaviors::JsonBehaviorsLoader"
```

Do not also load an older plugin that registers these IDs. C++ includes now use `json_behaviors/`, and
classes use the `json_behaviors` namespace. Behavior IDs, ports and defaults are unchanged from the original
JSON addition. MoveIt Pro and system dependencies are declared in [package.xml](package.xml).

## Behaviors

| Behavior ID | What it does |
| --- | --- |
| `CreateJson` | Validates a template and creates a JSON document. Without a template it creates an empty object. |
| `SetJsonField` | Adds or replaces one field. Scalars keep their type; other values use registered JSON converters. |
| `GetJsonField` | Reads a field as a scalar, JSON text or a supported ROS geometry message. |
| `RemoveJsonField` | Removes a field. A missing field succeeds without a change. |
| `HasJsonField` | Returns SUCCESS if a field exists, including a field whose value is null. |
| `MergeJson` | Applies a merge patch. Objects merge, null removes a key, and other values replace it. |
| `SendJsonUdp` | Sends one JSON document as a UDP datagram. SUCCESS does not confirm delivery. |
| `ReceiveJsonUdp` | Waits for a datagram and returns the newest queued JSON document. |

All ports are in the [offline index](docs/behavior_index/index.html). The
[usage guide](docs/json_behaviors.md) explains field paths, message conversion and transport rules.

For HTTP, copy the separate `restful_behaviors` package as well. JSON editing and UDP do not require it.
Validate data received from another system before it drives motion. UDP has no authentication.

## Build and test

Inside a MoveIt Pro 10.x image, from a workspace containing this package:

```bash
source /opt/ros/jazzy/setup.bash
source /opt/overlay_ws/install/setup.bash
colcon build --packages-select json_behaviors --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select json_behaviors --executor sequential
colcon test-result --verbose
```

Tests cover plugin loading, documented ports, JSON editing, geometry-message conversion and loopback UDP
transport. The invalid-JSON test checks that validation stops the next action in a Sequence. No test loads a
sibling Behavior package. See [index regeneration](docs/behavior_index/README.md) when changing a port.
