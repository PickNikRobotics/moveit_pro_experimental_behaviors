// Copyright 2026 PickNik Inc.
// All rights reserved.
//
// Unauthorized copying of this code base via any medium is strictly prohibited.
// Proprietary and confidential.

#pragma once

#include <behaviortree_cpp/action_node.h>
#include <moveit_pro_behavior_interface/behavior_context.hpp>
#include <moveit_pro_behavior_interface/shared_resources_node.hpp>

namespace json_behaviors
{
/**
 * @brief Adds or replaces the field at a JSON Pointer path in a JSON document.
 *
 * | Data Port Name      | Port Type | Object Type          |
 * | ------------------- | --------- | -------------------- |
 * | json                | inout     | std::string          |
 * | path                | input     | std::string          |
 * | value               | input     | any (AnyTypeAllowed) |
 * | create_missing      | input     | bool                 |
 * | parse_value_as_json | input     | bool                 |
 *
 * @details
 * Scalars keep their JSON type. Other blackboard values use the registered JSON converters.
 * A literal value is a JSON string unless `parse_value_as_json` is set.
 *
 * `create_missing` creates missing parent objects. An array index at the end, or `-`, appends.
 * Invalid JSON, paths, parent types and values without a converter fail. See docs/AGENT_COMMENTS.md.
 */
class SetJsonField final : public moveit_pro::behaviors::SharedResourcesNode<BT::SyncActionNode>
{
public:
  SetJsonField(const std::string& name, const BT::NodeConfiguration& config,
               const std::shared_ptr<moveit_pro::behaviors::BehaviorContext>& shared_resources);

  static BT::PortsList providedPorts();
  static BT::KeyValueVector metadata();

  BT::NodeStatus tick() override;
};
}  // namespace json_behaviors
