#include <json_behaviors/register_json_behaviors.hpp>

#include <moveit_pro_behavior_interface/shared_resources_node_loader.hpp>

#include <json_behaviors/create_json.hpp>
#include <json_behaviors/get_json_field.hpp>
#include <json_behaviors/has_json_field.hpp>
#include <json_behaviors/merge_json.hpp>
#include <json_behaviors/receive_json_udp.hpp>
#include <json_behaviors/remove_json_field.hpp>
#include <json_behaviors/send_json_udp.hpp>
#include <json_behaviors/set_json_field.hpp>

namespace json_behaviors
{
void registerJsonBehaviors(BT::BehaviorTreeFactory& factory,
                           const std::shared_ptr<moveit_pro::behaviors::BehaviorContext>& shared_resources)
{
  moveit_pro::behaviors::registerBehavior<CreateJson>(factory, "CreateJson", shared_resources);
  moveit_pro::behaviors::registerBehavior<GetJsonField>(factory, "GetJsonField", shared_resources);
  moveit_pro::behaviors::registerBehavior<HasJsonField>(factory, "HasJsonField", shared_resources);
  moveit_pro::behaviors::registerBehavior<MergeJson>(factory, "MergeJson", shared_resources);
  moveit_pro::behaviors::registerBehavior<ReceiveJsonUdp>(factory, "ReceiveJsonUdp", shared_resources);
  moveit_pro::behaviors::registerBehavior<RemoveJsonField>(factory, "RemoveJsonField", shared_resources);
  moveit_pro::behaviors::registerBehavior<SendJsonUdp>(factory, "SendJsonUdp", shared_resources);
  moveit_pro::behaviors::registerBehavior<SetJsonField>(factory, "SetJsonField", shared_resources);
}
}  // namespace json_behaviors
