// STUB of gz-transport13 (see tools/stubs/README.md) - only what the bird2 systems use.
#pragma once

#include <string>

namespace gz
{
namespace transport
{
class Node
{
public:
  class Publisher
  {
  public:
    template <typename MessageT>
    bool Publish(const MessageT &_message);

    /// True when somebody subscribes to the topic.
    bool HasConnections() const;
  };

  template <typename MessageT>
  Publisher Advertise(const std::string &_topic);

  /// Member-function callback: void Class::Callback(const MessageT &)
  template <typename ClassT, typename MessageT>
  bool Subscribe(const std::string &_topic, void (ClassT::*_callback)(const MessageT &), ClassT *_object);
};
}  // namespace transport
}  // namespace gz
