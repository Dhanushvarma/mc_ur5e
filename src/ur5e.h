#pragma once

#include <mc_rbdyn/RobotModule.h>
#include <mc_robots/api.h>

namespace mc_robots
{

struct MC_ROBOTS_DLLAPI UR5eRobotModule : public mc_rbdyn::RobotModule
{
  UR5eRobotModule(const std::string & name, bool fixed);
};

} // namespace mc_robots
