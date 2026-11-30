#include <behaviortree_cpp/bt_factory.h>
#include <moveit_pro_behavior_interface/shared_resources_node_loader.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <restful_behaviors/register_restful_behaviors.hpp>

namespace restful_behaviors
{
class RestfulBehaviorsLoader : public moveit_pro::behaviors::SharedResourcesNodeLoaderBase
{
public:
  void registerBehaviors(BT::BehaviorTreeFactory& factory,
                         const std::shared_ptr<moveit_pro::behaviors::BehaviorContext>& shared_resources) override
  {
    registerRestfulBehaviors(factory, shared_resources);
  }
};
}  // namespace restful_behaviors

PLUGINLIB_EXPORT_CLASS(restful_behaviors::RestfulBehaviorsLoader, moveit_pro::behaviors::SharedResourcesNodeLoaderBase);
