#pragma once

#include <memory>

class PanelWindow;

// Own the ROS context until after the last command, subscriptions and Qt timer are gone.
class RosPanel
{
public:
  RosPanel(int argc, char **argv, const char *name = "ornithopter_panel");
  ~RosPanel();
  PanelWindow &window();
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
