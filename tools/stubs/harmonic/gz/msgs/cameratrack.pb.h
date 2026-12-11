// STUB of gz-msgs10 (see tools/stubs/README.md).
#pragma once

#include <string>

#include <gz/msgs/vector3d.pb.h>

namespace gz
{
namespace msgs
{
class Entity
{
public:
  const std::string &name() const;
  void set_name(const std::string &_value);
};

/// Command to / status of the "Camera Tracking" plugin of the Gazebo window (gz-msgs 10.3 and later).
class CameraTrack
{
public:
  enum TrackMode
  {
    NONE = 0,
    TRACK = 1,
    FOLLOW = 2,
    FOLLOW_FREE_LOOK = 3,
    FOLLOW_LOOK_AT = 4,
    USE_LAST = 5
  };

  TrackMode track_mode() const;
  void set_track_mode(TrackMode _value);
  const Entity &follow_target() const;
  Entity *mutable_follow_target();
  Vector3d *mutable_follow_offset();
  void set_follow_pgain(double _value);
  void set_track_pgain(double _value);
};
}  // namespace msgs
}  // namespace gz
