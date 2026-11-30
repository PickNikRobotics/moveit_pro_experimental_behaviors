#include <behaviortree_cpp/bt_factory.h>
#include <moveit_pro_behavior_interface/shared_resources_node_loader.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <json_behaviors/register_json_behaviors.hpp>

namespace json_behaviors
{
class JsonBehaviorsLoader : public moveit_pro::behaviors::SharedResourcesNodeLoaderBase
{
public:
  void registerBehaviors(BT::BehaviorTreeFactory& factory,
                         const std::shared_ptr<moveit_pro::behaviors::BehaviorContext>& shared_resources) override
  {
    registerJsonBehaviors(factory, shared_resources);
  }
};
}  // namespace json_behaviors

PLUGINLIB_EXPORT_CLASS(json_behaviors::JsonBehaviorsLoader, moveit_pro::behaviors::SharedResourcesNodeLoaderBase);
