#include <restful_behaviors/register_restful_behaviors.hpp>

#include <moveit_pro_behavior_interface/shared_resources_node_loader.hpp>

#include <restful_behaviors/send_http_request.hpp>

namespace restful_behaviors
{
void registerRestfulBehaviors(BT::BehaviorTreeFactory& factory,
                              const std::shared_ptr<moveit_pro::behaviors::BehaviorContext>& shared_resources)
{
  moveit_pro::behaviors::registerBehavior<SendHttpRequest>(factory, "SendHttpRequest", shared_resources);
}
}  // namespace restful_behaviors
