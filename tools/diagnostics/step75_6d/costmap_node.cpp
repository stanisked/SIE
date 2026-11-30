#include <memory>

#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
class StandaloneCostmap final : public nav2_costmap_2d::Costmap2DROS
{
public:
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & state) override
  {
    const auto result = Costmap2DROS::on_cleanup(state);
    // Nav2 joins the worker in on_cleanup but keeps its executor and callback group.
    if (executor_ && callback_group_) {
      executor_->remove_callback_group(callback_group_);
    }
    executor_.reset();
    callback_group_.reset();
    return result;
  }
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto costmap = std::make_shared<StandaloneCostmap>();
  rclcpp::spin(costmap->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
