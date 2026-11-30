# Agent comments

**This file explains implementation choices by package-relative source location.**

## include/json_behaviors/json_utils.hpp

### Lines 17-24: document and path rules

- Documents are blackboard strings. JSON Pointer uses an empty path for the root, slash-separated keys
  for nested values, array indices for elements and escaped key characters for slash and tilde.

## include/json_behaviors/set_json_field.hpp

### Lines 26-31: field edits

- Blackboard scalars keep their JSON type. ROS messages use the same registered converters as the
  blackboard view. Missing parents become objects only when requested; invalid parents fail.

## test/test_json_editing.cpp

### Lines 89-103: validation before a later action

- The original REST migration test used a JSON validator from the bulk loader. This package now checks
  that invalid JSON stops the next action without loading the independent REST package.

## test/test_behavior_index.cpp

- One JSON field per line allows comparisons to ignore platform-dependent C++ type names. IDs,
  metadata and all other port fields must match the registered Behaviors.
