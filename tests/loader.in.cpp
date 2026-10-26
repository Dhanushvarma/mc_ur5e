#include <mc_rbdyn/RobotLoader.h>
#include <mc_rbdyn/Robots.h>

int main(int argc, char * argv[])
{
  if(argc < 2)
  {
    return 1;
  }
  mc_rbdyn::RobotLoader::clear();
  // The module under test, then the installed tool modules it attaches
  mc_rbdyn::RobotLoader::update_robot_module_path(std::vector<std::string>(argv + 1, argv + argc));

  // clang-format off
  auto rm = mc_rbdyn::RobotLoader::get_robot_module(@ROBOT_MODULE_PARAMS@);
  // clang-format on

  // Every self-collision pair must name convexes of the robot: a link with several collision meshes has <link>_0,
  // <link>_1, ... instead, and a controller would fail on the pair. convex() throws for a missing one
  auto robots = mc_rbdyn::loadRobot(*rm);
  for(const auto & c : rm->commonSelfCollisions())
  {
    robots->robot().convex(c.body1);
    robots->robot().convex(c.body2);
  }

  return 0;
}
