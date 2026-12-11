// STUB of Gazebo Classic 11 (see tools/stubs/README.md) - only what the bird2 wrappers use.
#pragma once

#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <ignition/math/Pose3.hh>
#include <sdf/sdf.hh>

#define gzerr std::cerr

namespace gazebo
{
namespace common
{
class Time
{
public:
  double Double() const;
};

struct UpdateInfo
{
  std::string worldName;
  Time simTime;
  Time realTime;
};
}  // namespace common

namespace physics
{
class Inertial
{
public:
  double Mass() const;
};
using InertialPtr = std::shared_ptr<Inertial>;

class Link
{
public:
  ignition::math::Pose3d WorldPose() const;
  ignition::math::Pose3d WorldCoGPose() const;
  ignition::math::Vector3d WorldLinearVel() const;
  ignition::math::Vector3d WorldAngularVel() const;
  void AddForce(const ignition::math::Vector3d &_force);
  void AddTorque(const ignition::math::Vector3d &_torque);
  InertialPtr GetInertial() const;
};
using LinkPtr = std::shared_ptr<Link>;
using Link_V = std::vector<LinkPtr>;

class Joint
{
public:
  double Position(const unsigned int _index = 0) const;
  double GetVelocity(unsigned int _index) const;
  void SetForce(unsigned int _index, double _effort);
};
using JointPtr = std::shared_ptr<Joint>;

class PhysicsEngine
{
public:
  double GetMaxStepSize() const;
};
using PhysicsEnginePtr = std::shared_ptr<PhysicsEngine>;

class World
{
public:
  PhysicsEnginePtr Physics() const;
  common::Time SimTime() const;
};
using WorldPtr = std::shared_ptr<World>;

class Model
{
public:
  LinkPtr GetLink(const std::string &_name = "canonical") const;
  JointPtr GetJoint(const std::string &_name);
  const Link_V &GetLinks() const;
  WorldPtr GetWorld() const;
  std::string GetName() const;
  void SetWorldPose(const ignition::math::Pose3d &_pose, const bool _notify = true, const bool _publish = true);
  void ResetPhysicsStates();
};
using ModelPtr = std::shared_ptr<Model>;
}  // namespace physics

namespace event
{
class Connection
{
};
using ConnectionPtr = std::shared_ptr<Connection>;

class Events
{
public:
  template <typename T>
  static ConnectionPtr ConnectWorldUpdateBegin(T _subscriber)
  {
    // the real signal calls void(const common::UpdateInfo &)
    std::function<void(const common::UpdateInfo &)> callable = _subscriber;
    (void)callable;
    return ConnectionPtr();
  }
};
}  // namespace event

class ModelPlugin
{
public:
  virtual ~ModelPlugin() = default;
  virtual void Load(physics::ModelPtr _model, sdf::ElementPtr _sdf) = 0;
  virtual void Init() {}
  virtual void Reset() {}
};
}  // namespace gazebo

// The real macro exports a factory function; the stub keeps the "can be created" requirement.
#define GZ_REGISTER_MODEL_PLUGIN(classname)            \
  ::gazebo::ModelPlugin *RegisterPluginStub##classname() \
  {                                                    \
    return new classname();                            \
  }
