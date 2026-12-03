// Process-local trace for the existing C++ Controller Server publisher.
#include <atomic>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <dlfcn.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "geometry_msgs/msg/twist_stamped.hpp"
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
  static const int fd = trace_socket();
  if (fd >= 0) {
    char row[256];
    const int size = std::snprintf(row, sizeof(row),
      "{\"event\":\"nav2_publication\",\"source_stamp_ns\":%lld,"
      "\"monotonic_ns\":%lld,\"publish_return_ns\":%lld,\"rcl_result\":%d,\"trace_sequence\":%llu}",
      source, started, now_ns(), result, ++sequence);
    if (size > 0 && static_cast<size_t>(size) < sizeof(row)) {
      send(fd, row, size, MSG_DONTWAIT | MSG_NOSIGNAL);
    }
  }
  return result;
}
