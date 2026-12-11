// STUB of roscpp (ROS 1 Noetic; see tools/stubs/README.md) - only what the bird2 wrappers use.
#pragma once

#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>

namespace boost
{
template <typename T>
using shared_ptr = std::shared_ptr<T>;
}

namespace ros
{
namespace init_options
{
enum InitOption
{
  NoSigintHandler = 1,
};
}

bool isInitialized();
void init(int &_argc, char **_argv, const std::string &_name, uint32_t _options = 0);

class WallDuration
{
public:
  WallDuration() = default;
  explicit WallDuration(double _seconds);
};

class CallbackQueueInterface
{
public:
  virtual ~CallbackQueueInterface() = default;
};

class Publisher
{
public:
  template <typename M>
  void publish(const M &_message) const;
};

class Subscriber
{
public:
  uint32_t getNumPublishers() const;
};

class NodeHandle
{
public:
  explicit NodeHandle(const std::string &_namespace = std::string());
  void setCallbackQueue(CallbackQueueInterface *_queue);

  template <class M>
  Publisher advertise(const std::string &_topic, uint32_t _queue_size, bool _latch = false);

  template <class M, class T>
  Subscriber subscribe(const std::string &_topic, uint32_t _queue_size,
                       void (T::*_callback)(const boost::shared_ptr<M const> &), T *_object);
};
}  // namespace ros

#define ROS_INFO(...) std::printf(__VA_ARGS__)
#define ROS_WARN(...) std::printf(__VA_ARGS__)
