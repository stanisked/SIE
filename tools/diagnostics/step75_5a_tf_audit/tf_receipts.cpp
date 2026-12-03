// Subscriber-only receipt log for ROS versions whose rclpy omits publisher_gid.
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>

#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

using Message = tf2_msgs::msg::TFMessage;

auto subscribe(
  const rclcpp::Node::SharedPtr & node, const char * topic, const rclcpp::QoS & qos,
  std::ostream & receipts, std::size_t & count)
{
  return node->create_subscription<Message>(
    topic, qos,
    [topic, &receipts, &count](Message::ConstSharedPtr message, const rclcpp::MessageInfo & info) {
      const auto & gid = info.get_rmw_message_info().publisher_gid;
      std::ostringstream hex;
      hex << std::hex << std::setfill('0');
      for (const auto octet : gid.data) {
        hex << std::setw(2) << static_cast<unsigned>(octet);
      }
      for (const auto & tf : message->transforms) {
        const auto stamp = static_cast<std::int64_t>(tf.header.stamp.sec) * 1000000000 +
          tf.header.stamp.nanosec;
        receipts << "TF_RECEIPT " << topic << ' ' << hex.str() << ' '
                  << stamp << ' ' << std::quoted(tf.header.frame_id) << ' '
                  << std::quoted(tf.child_frame_id) << '\n';
        ++count;
      }
      receipts << std::flush;
    });
}

int main(int argc, char * argv[])
{
  if (argc != 2) {
    std::cerr << "Expected a receipt journal path\n";
    return 2;
  }
  if (std::string(argv[1]) == "--live") {
    // The supervisor owns this private pipe. File-based auditing is separate.
    rclcpp::init(0, nullptr);
    const auto node = std::make_shared<rclcpp::Node>("sie_live_tf_authority");
    std::size_t count = 0;
    const auto subscription = subscribe(node, "/tf", rclcpp::QoS(256), std::cout, count);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
  }
  std::ofstream receipts;
  receipts.exceptions(std::ios::failbit | std::ios::badbit);
  receipts.open(argv[1]);
  rclcpp::init(0, nullptr);
  const auto node = std::make_shared<rclcpp::Node>("sie_step755_tf_receipts");
  std::size_t count = 0;
  const auto dynamic_tf = subscribe(node, "/tf", rclcpp::QoS(256), receipts, count);
  const auto static_tf = subscribe(node, "/tf_static", rclcpp::QoS(32).transient_local(), receipts, count);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  using namespace std::chrono_literals;
  using Clock = std::chrono::steady_clock;
  const auto drain_request = std::string(argv[1]) + ".drain";
  while (rclcpp::ok() && !std::filesystem::exists(drain_request)) {
    executor.spin_once(25ms);
  }

  const auto drain_start = Clock::now();
  const auto count_before_drain = count;
  auto last_receipt = drain_start;
  bool complete = false;
  while (rclcpp::ok() && Clock::now() - drain_start < 2s) {
    const auto previous_count = count;
    executor.spin_once(25ms);
    const auto now = Clock::now();
    if (count != previous_count) {
      last_receipt = now;
    }
    if (rclcpp::ok() && now - last_receipt >= 250ms) {
      complete = true;
      break;
    }
  }
  receipts << (complete ? "TF_DRAIN_COMPLETE " : "TF_DRAIN_INCOMPLETE ")
           << count << ' ' << count - count_before_drain << '\n';
  receipts.close();
  rclcpp::shutdown();
  return complete ? 0 : 1;
}
