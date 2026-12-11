// STUB of gz-sim8 (see tools/stubs/README.md) - only what the bird2 systems use.
#pragma once

#include <chrono>
#include <cstdint>
#include <memory>

#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <sdf/Element.hh>

namespace gz
{
namespace sim
{
struct UpdateInfo
{
  std::chrono::steady_clock::duration simTime{0};
  std::chrono::steady_clock::duration realTime{0};
  std::chrono::steady_clock::duration dt{0};
  uint64_t iterations{0};
  bool paused{true};
};

class System
{
public:
  virtual ~System() = default;
};

class ISystemConfigure
{
public:
  virtual ~ISystemConfigure() = default;
  virtual void Configure(const Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                         EntityComponentManager &_ecm, EventManager &_eventMgr) = 0;
};

class ISystemReset
{
public:
  virtual ~ISystemReset() = default;
  virtual void Reset(const UpdateInfo &_info, EntityComponentManager &_ecm) = 0;
};

class ISystemPreUpdate
{
public:
  virtual ~ISystemPreUpdate() = default;
  virtual void PreUpdate(const UpdateInfo &_info, EntityComponentManager &_ecm) = 0;
};
}  // namespace sim
}  // namespace gz
