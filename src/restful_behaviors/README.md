# REST Behaviors

**`restful_behaviors` is an independent ROS 2 package for sending HTTP requests from MoveIt Pro Objectives.**

`SendHttpRequest` calls a web service and puts its status, body and headers on the blackboard. It works with
systems that do not use ROS, such as job servers, fleet managers and PLC gateways.

## Use this package

Requires MoveIt Pro 10.x on ROS 2 Jazzy and the PickNik BehaviorTree.CPP fork.

1. Copy this directory to `<user_workspace>/src/restful_behaviors/`. Keep its `LICENSE` and `NOTICE`.
2. Run `moveit_pro build user_workspace`, then restart MoveIt Pro.
3. Use `SendHttpRequest` in your Objectives.

`behavior_plugin.yaml` registers `restful_behaviors::RestfulBehaviorsLoader` automatically. The package has
no dependency on `json_behaviors` or any sibling package. libcurl is declared through the `libcurl-dev`
rosdep key. For a setup that does not read `behavior_plugin.yaml`, use:

```yaml
objectives:
  behavior_loader_plugins:
    restful_behaviors:
      - "restful_behaviors::RestfulBehaviorsLoader"
```

Do not also load an older plugin that registers `SendHttpRequest`. C++ includes now use
`restful_behaviors/send_http_request.hpp`, and the class uses the `restful_behaviors` namespace. The Behavior
ID, port names, types and defaults are unchanged. Dependencies are in [package.xml](package.xml).

## Behavior

| Behavior ID | What it does |
| --- | --- |
| `SendHttpRequest` | Sends GET, POST, PUT, PATCH or DELETE. Runs in the background, supports TLS, query parameters and headers, and cancels when halted. |

A successful HTTP status returns SUCCESS. Other statuses, invalid inputs, connection errors and timeouts
return FAILURE. Every run writes the response outputs, so an error cannot leave an earlier response there.

All ports are in the [offline index](docs/behavior_index/index.html). The
[usage guide](docs/restful_behaviors.md) explains request rules and migration from the earlier `SendJsonHttp`.
The [standalone copy guide](docs/restful_behaviors_copy_howto.html) shows the package-copy workflow.

Use HTTPS across untrusted networks. Keep TLS verification enabled. Do not store secrets in Objective XML.
Check response data before it drives motion. To read fields from a JSON response, copy the optional
`json_behaviors` package; plain HTTP requests do not require it.

## Build and test

Inside a MoveIt Pro 10.x image, from a workspace containing this package:

```bash
source /opt/ros/jazzy/setup.bash
source /opt/overlay_ws/install/setup.bash
colcon build --packages-select restful_behaviors --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select restful_behaviors --executor sequential
colcon test-result --verbose
```

Tests cover plugin loading, documented ports, request methods, encoding, headers, response handling,
timeouts, cancellation and TLS certificate verification against local servers. The TLS test requires Python
and OpenSSL, which are declared test dependencies. No sibling Behavior package is loaded.
See [index regeneration](docs/behavior_index/README.md) when changing a port.
