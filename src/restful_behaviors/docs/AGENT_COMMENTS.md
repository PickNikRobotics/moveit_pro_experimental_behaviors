# Agent comments

**This file explains implementation choices by package-relative source location.**

## test/test_send_http_request.cpp

### Lines 258-278: compatibility with the earlier HTTP Behavior

- The request/body/output mapping stays covered by the REST tests. JSON validation before a later
  action is tested in the JSON package, so this package can build and test without it.

## test/test_behavior_index.cpp

- One JSON field per line allows comparisons to ignore platform-dependent C++ type names. IDs,
  metadata and all other port fields must match the registered Behaviors.
