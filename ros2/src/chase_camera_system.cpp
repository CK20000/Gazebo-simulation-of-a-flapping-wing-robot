// Gazebo Harmonic system: third-person ("chase") camera for the Gazebo window, so the bird can be
// flown by looking at it from behind, as in a game.
//
// The camera of the Gazebo window can follow an entity at a fixed offset in that entity's own frame
// and look at it (gz-gui plugin "Camera Tracking", part of the default window; topic /gui/track).
// Following the bird itself would shake the picture: the fuselage pitches about +/-2 deg with every
// wingbeat, which moves a camera 2.6 m behind it by +/-8 cm eight times a second, and the camera
// would bank and pitch with the bird.  So this system moves a camera rig instead - an empty static
// model that sits at the bird, stays level and turns smoothly to the bird's heading - and asks
// the window to follow the rig from behind and above.
//
// Attach it to the rig model in the world file (ros2/worlds/flight_field.sdf, ros2/worlds/simple.sdf):
//
//   <model name="bird2_chase_camera">
//     <static>true</static>
//     <link name="rig"/>
//     <plugin filename="bird2_chase_camera_system" name="bird2_gz::ChaseCameraSystem">
//       <target>bird2</target>          model to follow
//       <distance>2.6</distance>        camera behind the bird [m]
//       <height>0.8</height>            camera above the bird [m]
//       <look_up>0.15</look_up>         the camera aims this far above the body [m]
//       <turn_time>0.35</turn_time>     time constant of the swing behind the bird in a turn [s]
//       <gain>1.0</gain>                0 .. 1 per picture: 1 = rigid, smaller = the camera lags softly
//       <enabled>true</enabled>         false: the window keeps its free camera until switched on
//       <direct>false</direct>          true: follow the bird itself instead of the rig (see below)
//       <direct_gain>0.3</direct_gain>  gain used with <direct>: the window smooths the wingbeat shake
//     </plugin>
//   </model>
//
// <direct> is the plain way, kept as a fallback: the window follows the bird model in the bird's
// own frame, so the camera banks and pitches with it and only the gain of the window (per picture,
// so it depends on the frame rate) takes out the shake.
//
// gz-transport topics:
//   in   /<topic_namespace>/chase_camera  gz.msgs.Boolean      true = follow the bird, false = free camera
//   in   /gui/currently_tracked           gz.msgs.CameraTrack  what the window follows at the moment
//   out  /gui/track                       gz.msgs.CameraTrack  command to the window
// The environment variable BIRD2_CHASE_CAMERA, set by the launch argument "chase", overrides
// <enabled> and <direct>: false / 0 = off, true / 1 = on, rig = on with the rig, direct = on without.
// The system does nothing to the physics: the rig is static and has no shape or joint.
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/cameratrack.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

#include "ornithopter_sim/gz_adapters.hh"

namespace bird2_gz
{
using namespace ornithopter_gz;
namespace
{
const char kGuiTrackTopic[] = "/gui/track";
const char kGuiStatusTopic[] = "/gui/currently_tracked";
// A follow target that is in no scene: the window then lets go of its camera.
const char kNoTarget[] = "bird2_chase_camera_off";
const double kTwoPi = 6.283185307179586;

/// Gain of the window camera per picture: 1 = rigid; never 0 (the camera would stay behind).
double clampGain(double _gain)
{
  return _gain < 0.01 ? 0.01 : (_gain > 1.0 ? 1.0 : _gain);
}

bool samePose(const gz::math::Pose3d &_a, const gz::math::Pose3d &_b)
{
  const gz::math::Vector3d shift = _a.Pos() - _b.Pos();
  const double turn = std::fabs(_a.Rot().W() - _b.Rot().W()) + std::fabs(_a.Rot().X() - _b.Rot().X()) +
                      std::fabs(_a.Rot().Y() - _b.Rot().Y()) + std::fabs(_a.Rot().Z() - _b.Rot().Z());
  return std::fabs(shift.X()) < 1e-6 && std::fabs(shift.Y()) < 1e-6 && std::fabs(shift.Z()) < 1e-6 && turn < 1e-7;
}
}  // namespace

class ChaseCameraSystem : public gz::sim::System,
                          public gz::sim::ISystemConfigure,
                          public gz::sim::ISystemPreUpdate,
                          public gz::sim::ISystemReset
{
public:
  void Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager &_eventMgr) override;
  void PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm) override;
  void Reset(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm) override;

private:
  using Clock = std::chrono::steady_clock;

  void OnEnable(const gz::msgs::Boolean &_msg);
  void OnGuiStatus(const gz::msgs::CameraTrack &_msg);
  bool MoveRig(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm);
  void CommandGuiCamera();

  // configuration
  gz::sim::Entity rig_{gz::sim::kNullEntity};
  std::string rig_name_;
  std::string target_name_{"bird2"};
  double distance_{2.6};
  double height_{0.8};
  double look_up_{0.15};
  double turn_time_{0.35};
  double gain_{1.0};
  bool direct_{false};
  double direct_gain_{0.3};
  std::string follow_name_;  // what the window is told to follow: the rig, or the bird with <direct>
  bool ready_{false};

  // the rig
  gz::sim::Entity target_{gz::sim::kNullEntity};
  bool placed_{false};
  double yaw_{0.0};
  gz::math::Vector3d last_bird_position_;

  // the camera of the Gazebo window (wall-clock times: this also works while the simulation is paused)
  gz::transport::Node node_;
  gz::transport::Node::Publisher track_pub_;
  Clock::time_point next_gui_check_{};
  bool gui_present_{false};
  Clock::time_point gui_present_since_{};
  bool command_sent_{false};
  Clock::time_point last_command_{};

  // Written by gz-transport threads, read in PreUpdate.
  std::mutex mutex_;
  bool enabled_{true};
  bool release_pending_{false};
  bool status_seen_{false};
  bool gui_follows_rig_{false};
  Clock::time_point status_time_{};
};

void ChaseCameraSystem::Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                                  gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager & /*_eventMgr*/)
{
  const gz::sim::Model rig(_entity);
  if (!rig.Valid(_ecm))
  {
    gzerr << "[bird2 chase_camera] must be attached to a model (the camera rig); the system stays inactive"
          << std::endl;
    return;
  }
  this->rig_ = _entity;
  this->rig_name_ = rig.Name(_ecm);

  this->target_name_ = sdfText(_sdf, "target", "bird2");
  this->distance_ = sdfNumber(_sdf, "distance", 2.6);
  this->height_ = sdfNumber(_sdf, "height", 0.8);
  this->look_up_ = sdfNumber(_sdf, "look_up", 0.15);
  this->turn_time_ = sdfNumber(_sdf, "turn_time", 0.35);
  this->gain_ = clampGain(sdfNumber(_sdf, "gain", 1.0));
  this->direct_gain_ = clampGain(sdfNumber(_sdf, "direct_gain", 0.3));
  this->direct_ = _sdf->HasElement("direct") && _sdf->Get<bool>("direct");

  bool enabled = !_sdf->HasElement("enabled") || _sdf->Get<bool>("enabled");
  if (const char *launch_switch = std::getenv("BIRD2_CHASE_CAMERA"))
  {
    const std::string value(launch_switch);
    if (value == "0" || value == "false" || value == "False" || value == "off")
    {
      enabled = false;
    }
    else if (value == "1" || value == "true" || value == "True" || value == "on")
    {
      enabled = true;
    }
    else if (value == "rig")
    {
      enabled = true;
      this->direct_ = false;
    }
    else if (value == "direct")
    {
      enabled = true;
      this->direct_ = true;
    }
  }
  this->enabled_ = enabled;
  this->follow_name_ = this->direct_ ? this->target_name_ : this->rig_name_;

  const std::string model_namespace = sdfText(_sdf, "topic_namespace", "bird2");
  this->node_.Subscribe(topicName(model_namespace, "chase_camera"), &ChaseCameraSystem::OnEnable, this);
  this->node_.Subscribe(std::string(kGuiStatusTopic), &ChaseCameraSystem::OnGuiStatus, this);
  this->track_pub_ = this->node_.Advertise<gz::msgs::CameraTrack>(std::string(kGuiTrackTopic));

  this->ready_ = true;
  gzmsg << "[bird2 chase_camera] rig [" << this->rig_name_ << "] follows [" << this->target_name_ << "]: camera "
        << this->distance_ << " m behind, " << this->height_ << " m above, " << (enabled ? "on" : "off")
        << (this->direct_ ? ", the window follows the bird itself" : ", the window follows the rig") << std::endl;
}

void ChaseCameraSystem::Reset(const gz::sim::UpdateInfo & /*_info*/, gz::sim::EntityComponentManager & /*_ecm*/)
{
  // The world was reset: the bird is back at its first pose; put the rig there at once.
  this->target_ = gz::sim::kNullEntity;
  this->placed_ = false;
}

void ChaseCameraSystem::OnEnable(const gz::msgs::Boolean &_msg)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  if (this->enabled_ && !_msg.data())
  {
    this->release_pending_ = true;
  }
  this->enabled_ = _msg.data();
}

void ChaseCameraSystem::OnGuiStatus(const gz::msgs::CameraTrack &_msg)
{
  const bool follows_rig =
      _msg.track_mode() == gz::msgs::CameraTrack::FOLLOW && _msg.follow_target().name() == this->follow_name_;
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->gui_follows_rig_ = follows_rig;
  this->status_seen_ = true;
  this->status_time_ = Clock::now();
}

void ChaseCameraSystem::PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm)
{
  if (!this->ready_)
  {
    return;
  }
  // Not skipped while the simulation is paused: the picture is right before "start" is pressed.
  if (this->MoveRig(_info, _ecm))
  {
    this->CommandGuiCamera();
  }
}

/// Puts the rig at the bird: same place, level, turned to the bird's heading.  False = no bird.
bool ChaseCameraSystem::MoveRig(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm)
{
  if (this->target_ == gz::sim::kNullEntity)
  {
    this->target_ =
        _ecm.EntityByComponents(gz::sim::components::Name(this->target_name_), gz::sim::components::Model());
    this->placed_ = false;
    if (this->target_ == gz::sim::kNullEntity)
    {
      return false;  // the bird is not in the world (yet)
    }
  }
  if (_ecm.Component<gz::sim::components::Pose>(this->target_) == nullptr)
  {
    this->target_ = gz::sim::kNullEntity;  // the bird was removed; look for it again
    return false;
  }

  const gz::math::Pose3d bird = gz::sim::worldPose(this->target_, _ecm);
  // Heading of the body x axis (forward); kept while the bird points straight up or down.
  const gz::math::Vector3d forward = bird.Rot().RotateVector(gz::math::Vector3d(1.0, 0.0, 0.0));
  double heading = this->yaw_;
  if (std::hypot(forward.X(), forward.Y()) > 0.2)
  {
    heading = std::atan2(forward.Y(), forward.X());
  }

  const gz::math::Vector3d step = bird.Pos() - this->last_bird_position_;
  const double step_squared = step.X() * step.X() + step.Y() * step.Y() + step.Z() * step.Z();
  const bool jumped = step_squared > 0.25;  // more than 0.5 m in one update: "start" or a reset placed the bird
  const bool moved = step_squared > 1e-10;
  const double dt = seconds(_info.dt);
  if (!this->placed_ || jumped || this->turn_time_ <= 0.0 || (_info.paused && moved))
  {
    this->yaw_ = heading;
  }
  else if (!_info.paused && dt > 0.0)
  {
    // First-order lag on the shortest way round: the camera swings behind the bird in a turn.
    const double error = std::remainder(heading - this->yaw_, kTwoPi);
    this->yaw_ = std::remainder(this->yaw_ + error * (1.0 - std::exp(-dt / this->turn_time_)), kTwoPi);
  }
  this->last_bird_position_ = bird.Pos();
  this->placed_ = true;

  const gz::math::Pose3d rig_pose(bird.Pos() + gz::math::Vector3d(0.0, 0.0, this->look_up_),
                                  gz::math::Quaterniond(0.0, 0.0, this->yaw_));
  auto *pose = _ecm.Component<gz::sim::components::Pose>(this->rig_);
  if (pose == nullptr)
  {
    _ecm.CreateComponent(this->rig_, gz::sim::components::Pose(rig_pose));
  }
  else if (!samePose(pose->Data(), rig_pose))
  {
    pose->Data() = rig_pose;
    // The rig is static, so the physics system never writes this pose.  While the simulation runs
    // the change travels to the window with the periodic state messages (as the poses of moving
    // links do); while it is paused only one-time changes are sent.
    _ecm.SetChanged(this->rig_, gz::sim::components::Pose::typeId,
                    _info.paused ? gz::sim::ComponentState::OneTimeChange : gz::sim::ComponentState::PeriodicChange);
  }
  return true;
}

/// Tells the Gazebo window to follow the rig - once, and again whenever the window reports that it
/// follows something else (a window opened later, Esc pressed in the scene, another entity picked).
void ChaseCameraSystem::CommandGuiCamera()
{
  const Clock::time_point now = Clock::now();
  if (now < this->next_gui_check_)
  {
    return;
  }
  this->next_gui_check_ = now + std::chrono::milliseconds(100);

  if (!this->track_pub_.HasConnections())
  {
    this->gui_present_ = false;  // no Gazebo window is listening
    return;
  }
  if (!this->gui_present_)
  {
    this->gui_present_ = true;
    this->gui_present_since_ = now;
    this->command_sent_ = false;
  }

  bool enabled = false;
  bool release = false;
  bool follows_rig = false;
  {
    std::lock_guard<std::mutex> lock(this->mutex_);
    enabled = this->enabled_;
    release = this->release_pending_;
    this->release_pending_ = false;
    follows_rig = this->status_seen_ && this->gui_follows_rig_ && now - this->status_time_ < std::chrono::seconds(2);
  }

  if (release)
  {
    gz::msgs::CameraTrack message;
    message.set_track_mode(gz::msgs::CameraTrack::NONE);
    message.mutable_follow_target()->set_name(kNoTarget);
    this->track_pub_.Publish(message);
    this->command_sent_ = false;
    return;
  }
  if (!enabled || follows_rig)
  {
    return;
  }
  // A new window first has to build its scene; after that one command a second until it follows.
  if (now - this->gui_present_since_ < std::chrono::seconds(1))
  {
    return;
  }
  if (this->command_sent_ && now - this->last_command_ < std::chrono::seconds(1))
  {
    return;
  }

  gz::msgs::CameraTrack message;
  message.set_track_mode(gz::msgs::CameraTrack::FOLLOW);  // move with the target and look at it
  message.mutable_follow_target()->set_name(this->follow_name_);
  // Offset in the frame of the target (x forward, z up).  The rig sits look_up above the bird;
  // the frame of the bird itself banks and pitches with it.
  message.mutable_follow_offset()->set_x(-this->distance_);
  message.mutable_follow_offset()->set_y(0.0);
  message.mutable_follow_offset()->set_z(this->direct_ ? this->height_ : this->height_ - this->look_up_);
  // gz-gui 8.4 uses the follow gain for looking and the track gain for moving; both get the same value.
  const double gain = this->direct_ ? this->direct_gain_ : this->gain_;
  message.set_follow_pgain(gain);
  message.set_track_pgain(gain);
  this->track_pub_.Publish(message);
  this->command_sent_ = true;
  this->last_command_ = now;
}
}  // namespace bird2_gz

GZ_ADD_PLUGIN(bird2_gz::ChaseCameraSystem, gz::sim::System, bird2_gz::ChaseCameraSystem::ISystemConfigure,
              bird2_gz::ChaseCameraSystem::ISystemPreUpdate, bird2_gz::ChaseCameraSystem::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(bird2_gz::ChaseCameraSystem, "bird2_gz::ChaseCameraSystem")
