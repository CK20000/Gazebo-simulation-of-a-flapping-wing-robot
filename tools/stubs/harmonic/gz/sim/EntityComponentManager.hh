// STUB of gz-sim8 (see tools/stubs/README.md) - only what the bird2 systems use.
#pragma once

#include <gz/sim/Entity.hh>
#include <gz/sim/Types.hh>

namespace gz
{
namespace sim
{
class EntityComponentManager
{
public:
  template <typename ComponentTypeT>
  const ComponentTypeT *Component(const Entity _entity) const;

  template <typename ComponentTypeT>
  ComponentTypeT *Component(const Entity _entity);

  template <typename ComponentTypeT>
  ComponentTypeT *CreateComponent(const Entity _entity, const ComponentTypeT &_data);

  /// The entity that has exactly these component values (kNullEntity when there is none).
  template <typename... ComponentTypeTs>
  Entity EntityByComponents(const ComponentTypeTs &..._desiredComponents) const;

  /// Marks a component as changed, so that its new value is sent to the Gazebo window.
  void SetChanged(const Entity _entity, const ComponentTypeId _type,
                  ComponentState _c = ComponentState::OneTimeChange);
};

class EventManager;
}  // namespace sim
}  // namespace gz
