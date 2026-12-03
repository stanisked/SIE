// Process-local trace for the existing C++ Controller Server publisher.
#include <atomic>
#include <cstddef>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <dlfcn.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "rcl/publisher.h"

namespace
{
constexpr char command_topic[] = "/sie/diagnostics/step77_3/cmd_vel";
std::atomic<unsigned long long> sequence{0};

int trace_socket()
{
  const char * address = std::getenv("SIE_NAV2_TRACE_SOCKET");
  if (!address || std::strlen(address) >= sizeof(sockaddr_un::sun_path)) {
    return -1;
  }
  sockaddr_un destination{};
  destination.sun_family = AF_UNIX;
  std::memcpy(destination.sun_path, address, std::strlen(address) + 1);
  int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd >= 0 && connect(fd, reinterpret_cast<sockaddr *>(&destination),
    offsetof(sockaddr_un, sun_path) + 1 + std::strlen(address)) != 0)
  {
    close(fd);
    return -1;
  }
  return fd;
}

long long now_ns()
{
  timespec now{};
  clock_gettime(CLOCK_MONOTONIC, &now);
  return now.tv_sec * 1000000000LL + now.tv_nsec;
}
void send_trace(const char * row, int size, std::size_t capacity)
{
  static const int fd = trace_socket();
  if (fd >= 0 && size > 0 && static_cast<std::size_t>(size) < capacity) {
    send(fd, row, size, MSG_DONTWAIT | MSG_NOSIGNAL);
  }
}

double yaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
    q.w * q.w + q.x * q.x - q.y * q.y - q.z * q.z);
}
}  // namespace

extern "C" rcl_ret_t rcl_publish(
  const rcl_publisher_t * publisher, const void * message, rmw_publisher_allocation_t * allocation)
{
  static const auto publish = reinterpret_cast<decltype(&rcl_publish)>(
    dlsym(RTLD_NEXT, "rcl_publish"));
  if (!publish) {
    return RCL_RET_ERROR;
  }
  const char * topic = rcl_publisher_get_topic_name(publisher);
  if (!topic || std::strcmp(topic, command_topic) != 0 || !message) {
    return publish(publisher, message, allocation);
  }
  const auto & stamp = static_cast<const geometry_msgs::msg::TwistStamped *>(message)->header.stamp;
  const auto source = stamp.sec * 1000000000LL + stamp.nanosec;
  const auto started = now_ns();
  const auto result = publish(publisher, message, allocation);
  char row[256];
  const int size = std::snprintf(row, sizeof(row),
    "{\"event\":\"nav2_publication\",\"source_stamp_ns\":%lld,"
    "\"monotonic_ns\":%lld,\"publish_return_ns\":%lld,\"rcl_result\":%d,\"trace_sequence\":%llu}",
    source, started, now_ns(), result, ++sequence);
  send_trace(row, size, sizeof(row));
  return result;
}

// Jazzy's GoalChecker API takes two headerless poses. Observe that exact
// call, forwarding to the installed implementation and returning its result.
#define SIE_GOAL_CHECKER_SYMBOL \
  "_ZN15nav2_controller17SimpleGoalChecker13isGoalReachedERKN13geometry_msgs3msg5Pose_ISaIvEEES7_RKNS2_6Twist_IS4_EE"

using Pose = geometry_msgs::msg::Pose;
using Twist = geometry_msgs::msg::Twist;
using GoalCheck = bool (*)(void *, const Pose &, const Pose &, const Twist &);
extern "C" bool observe_goal_check(void *, const Pose &, const Pose &, const Twist &)
asm(SIE_GOAL_CHECKER_SYMBOL);

extern "C" bool observe_goal_check(void * checker, const Pose & query, const Pose & goal,
  const Twist & velocity)
{
  // pluginlib may load the checker RTLD_LOCAL. Resolve in the module that
  // owns its vtable so that the original is called even with local visibility.
  static const auto check = [checker]() -> GoalCheck {
      Dl_info module{};
      if (dladdr(*static_cast<void **>(checker), &module) && module.dli_fname) {
        if (void * handle = dlopen(module.dli_fname, RTLD_NOLOAD | RTLD_NOW)) {
          if (auto function = reinterpret_cast<GoalCheck>(dlsym(handle, SIE_GOAL_CHECKER_SYMBOL))) {
            return function;
          }
        }
      }
      return reinterpret_cast<GoalCheck>(dlsym(RTLD_NEXT, SIE_GOAL_CHECKER_SYMBOL));
    }();
  const auto started = now_ns();
  const bool reached = check(checker, query, goal, velocity);
  static std::atomic<unsigned long long> goal_sequence{0};
  const auto q_yaw = yaw(query.orientation);
  const auto g_yaw = yaw(goal.orientation);
  char row[1024];
  const auto size = std::snprintf(row, sizeof(row),
    "{\"event\":\"nav2_goal_check\",\"monotonic_ns\":%lld,\"trace_sequence\":%llu,"
    "\"robot_pose\":{\"position_m\":[%.17g,%.17g,%.17g],\"orientation_xyzw\":[%.17g,%.17g,%.17g,%.17g]},"
    "\"path_end_pose\":{\"position_m\":[%.17g,%.17g,%.17g],\"orientation_xyzw\":[%.17g,%.17g,%.17g,%.17g]},"
    "\"xy_error_m\":%.17g,\"yaw_error_rad\":%.17g,\"reached\":%s}",
    started, ++goal_sequence, query.position.x, query.position.y, query.position.z,
    query.orientation.x, query.orientation.y, query.orientation.z, query.orientation.w,
    goal.position.x, goal.position.y, goal.position.z,
    goal.orientation.x, goal.orientation.y, goal.orientation.z, goal.orientation.w,
    std::hypot(query.position.x - goal.position.x, query.position.y - goal.position.y),
    std::abs(std::remainder(q_yaw - g_yaw, 2.0 * std::acos(-1.0))), reached ? "true" : "false");
  send_trace(row, size, sizeof(row));
  return reached;
}
