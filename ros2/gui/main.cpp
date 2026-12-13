#include <QApplication>
#include <exception>
#include <iostream>

#include "panel_ros.h"
#include "panel_window.h"

int main(int argc, char **argv)
{
  QApplication app(argc, argv);
  try
  {
    RosPanel panel(argc, argv);
    panel.window().show();
    return app.exec();
  }
  catch (const std::exception &error)
  {
    std::cerr << "ornithopter_panel: " << error.what() << '\n';
    return 1;
  }
}
