// STUB of gz-plugin2 (see tools/stubs/README.md).
// The real macros export a factory; the stub keeps what the compiler can check: the class can be
// created without arguments and really implements every interface it is registered with.
#pragma once

#include <type_traits>

namespace gz
{
namespace plugin
{
template <typename PluginT, typename... InterfaceT>
constexpr bool stubRegister()
{
  static_assert(std::is_default_constructible<PluginT>::value, "a plugin must be default constructible");
  static_assert((std::is_base_of<InterfaceT, PluginT>::value && ...), "a plugin must implement its interfaces");
  return true;
}
}  // namespace plugin
}  // namespace gz

#define GZ_STUB_JOIN_INNER(a, b) a##b
#define GZ_STUB_JOIN(a, b) GZ_STUB_JOIN_INNER(a, b)

#define GZ_ADD_PLUGIN(...) \
  static const bool GZ_STUB_JOIN(gz_stub_plugin_, __LINE__) = ::gz::plugin::stubRegister<__VA_ARGS__>();

#define GZ_ADD_PLUGIN_ALIAS(PluginClass, ...) \
  static const char *const GZ_STUB_JOIN(gz_stub_alias_, __LINE__)[] = {__VA_ARGS__, sizeof(PluginClass) ? "" : ""};
