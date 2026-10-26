#include "ur5e.h"

#include <mc_rbdyn/RobotLoader.h>
#include <mc_rbdyn/RobotModuleMacros.h>
#include <mc_rtc/logging.h>

#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <vector>

#ifdef WITH_MC_ROBOT_TOOLS
#  include <mc_robot_tools/ConnectableRobotModule.h>
#  include <mc_robot_tools/mc_robot_tools.h>
#endif

namespace
{

#ifdef WITH_MC_ROBOT_TOOLS

/* Arms with tools from mc_robot_tools on the flange (tool0), as mc_kinova does for the Kinova Gen3:
 *
 * - UR5e<gripper>, UR5e<camera>, UR5e<camera><gripper>: each tool with its default mounting transform, the gripper on
 *   the camera's wrench frame. UR5eGripper, UR5eCamera and UR5eCameraGripper use the first camera and gripper found.
 * - UR5eCallM, or UR5eCallMEefMountRobotiq2f85Gripper: the CALL-M arm as its MuJoCo model (callm.xml) has it, the
 *   CallMEefMount wrist mount with the Robotiq 2F-85 on it. The robot is named ur5e, as the plain UR5e, so
 *   configurations that name it (URI's Robots: keys, a controller's robots: section) stay the same.
 *
 * Each one also exists with the FloatingBase suffix. The mimic joints of a gripper's linkage are left out of the
 * reference joint order, so a driver reports and commands the actuated joints only. */

/** Arm links checked against the tool links for self-collisions; the wrists are too close to the flange */
const std::vector<std::string> armCollisionLinks = {"base_link", "shoulder_link", "upper_arm_link", "forearm_link"};
constexpr double toolCollisionInteractionDistance = 0.03;
constexpr double toolCollisionSafetyDistance = 0.015;

struct Variant
{
  /** Mount on the flange that carries the gripper on its wrench frame, or empty */
  std::string mount;
  /** Camera on the flange, the gripper then goes on its wrench frame, or empty */
  std::string camera;
  /** Gripper, or empty */
  std::string gripper;
  /** Name of the resulting RobotModule */
  std::string name;
  /** The mount's wrench frame is already where the gripper's base frame goes: no default mounting transform */
  bool gripperOnMountFrame = false;
};

std::vector<std::string> grippers()
{
  auto out = mc_robot_tools::listRobotiqGripper();
  const auto hande = mc_robot_tools::listRobotiqHandE();
  out.insert(out.end(), hande.begin(), hande.end());
  return out;
}

/** Every tool variant, by its name without the FloatingBase suffix */
const std::map<std::string, Variant> & variants()
{
  static const std::map<std::string, Variant> out = []()
  {
    std::map<std::string, Variant> v;
    const auto cameras = mc_robot_tools::listRealSense();
    const auto grips = grippers();
    for(const auto & g : grips)
    {
      v["UR5e" + g] = {"", "", g, "ur5e_gripper"};
    }
    for(const auto & c : cameras)
    {
      v["UR5e" + c] = {"", c, "", "ur5e_camera"};
      for(const auto & g : grips)
      {
        v["UR5e" + c + g] = {"", c, g, "ur5e_camera_gripper"};
      }
    }
    if(!grips.empty())
    {
      v["UR5eGripper"] = v.at("UR5e" + grips.front());
    }
    if(!cameras.empty())
    {
      v["UR5eCamera"] = v.at("UR5e" + cameras.front());
      if(!grips.empty())
      {
        v["UR5eCameraGripper"] = v.at("UR5e" + cameras.front() + grips.front());
      }
    }
#  ifdef WITH_CALLM_EEF_MOUNT
    const auto mounts = mc_robot_tools::listCallMEefMount();
    if(!mounts.empty() && std::find(grips.begin(), grips.end(), "Robotiq2f85Gripper") != grips.end())
    {
      const Variant callm{mounts.front(), "", "Robotiq2f85Gripper", "ur5e", true};
      v["UR5e" + mounts.front() + "Robotiq2f85Gripper"] = callm;
      v["UR5eCallM"] = callm;
    }
#  endif
    return v;
  }();
  return out;
}

std::shared_ptr<mc_robot_tools::ConnectableRobotModule> loadTool(const std::string & name)
{
  auto module = mc_rbdyn::RobotLoader::get_robot_module(name);
  if(!module)
  {
    mc_rtc::log::error("UR5e: failed to load the tool module {}", name);
    return nullptr;
  }
  // Every name comes from mc_robot_tools' lists, whose modules are ConnectableRobotModule
  return std::static_pointer_cast<mc_robot_tools::ConnectableRobotModule>(module);
}

/** The parent with the tool's base frame on parentFrame, through X */
mc_rbdyn::RobotModule attach(const mc_rbdyn::RobotModule & parent,
                             const std::string & parentFrame,
                             const mc_robot_tools::ConnectableRobotModule & tool,
                             const sva::PTransformd & X)
{
  auto out = parent.connect(tool, parentFrame, tool.baseFrame(), "",
                            mc_rbdyn::RobotModule::ConnectionParameters{}.X_other_connection(X));
  for(const auto & armLink : armCollisionLinks)
  {
    for(const auto & toolLink : tool.collisionLinks())
    {
      out._minimalSelfCollisions.push_back(
          {armLink, toolLink, toolCollisionInteractionDistance, toolCollisionSafetyDistance, 0.0});
    }
  }
  out._commonSelfCollisions = out._minimalSelfCollisions;
  return out;
}

void dropMimicJoints(mc_rbdyn::RobotModule & module)
{
  const auto & index = module.mb.jointIndexByName();
  auto & order = module._ref_joint_order;
  order.erase(std::remove_if(order.begin(), order.end(),
                             [&](const std::string & joint)
                             {
                               const auto it = index.find(joint);
                               return it != index.end() && module.mb.joint(it->second).isMimic();
                             }),
              order.end());
}

mc_rbdyn::RobotModule * createWithTools(const std::string & requested)
{
  static const std::string floatingSuffix = "FloatingBase";
  std::string name = requested;
  const bool floating =
      name.size() > floatingSuffix.size()
      && name.compare(name.size() - floatingSuffix.size(), floatingSuffix.size(), floatingSuffix) == 0;
  if(floating)
  {
    name.erase(name.size() - floatingSuffix.size());
  }
  const auto it = variants().find(name);
  if(it == variants().end())
  {
    return nullptr;
  }
  const auto & variant = it->second;

  mc_rbdyn::RobotModule out = mc_robots::UR5eRobotModule("ur5e", !floating);
  std::string frame = "tool0";
  for(const auto & mountOrCamera : {variant.mount, variant.camera})
  {
    if(mountOrCamera.empty())
    {
      continue;
    }
    const auto tool = loadTool(mountOrCamera);
    if(!tool)
    {
      return nullptr;
    }
    out = attach(out, frame, *tool, tool->defaultMountingTransform());
    frame = tool->wrenchFrame();
  }
  if(!variant.gripper.empty())
  {
    const auto tool = loadTool(variant.gripper);
    if(!tool)
    {
      return nullptr;
    }
    out = attach(out, frame, *tool,
                 variant.gripperOnMountFrame ? sva::PTransformd::Identity() : tool->defaultMountingTransform());
  }
  dropMimicJoints(out);
  out.name = variant.name;
  return new mc_rbdyn::RobotModule(std::move(out));
}

#endif // WITH_MC_ROBOT_TOOLS

} // namespace

extern "C"
{
  ROBOT_MODULE_API void MC_RTC_ROBOT_MODULE(std::vector<std::string> & names)
  {
    names = {"UR5e", "UR5eFloatingBase", "UR7e"};
#ifdef WITH_MC_ROBOT_TOOLS
    for(const auto & variant : variants())
    {
      names.push_back(variant.first);
      names.push_back(variant.first + "FloatingBase");
    }
#endif
  }
  ROBOT_MODULE_API void destroy(mc_rbdyn::RobotModule * ptr)
  {
    delete ptr;
  }
  ROBOT_MODULE_API mc_rbdyn::RobotModule * create(const std::string & n)
  {
    ROBOT_MODULE_CHECK_VERSION("UR5e")
    if(n == "UR5e")
    {
      return new mc_robots::UR5eRobotModule("ur5e", true);
    }
    else if(n == "UR5eFloatingBase")
    {
      return new mc_robots::UR5eRobotModule("ur5e", false);
    }
    else if(n == "UR7e")
    {
      return new mc_robots::UR5eRobotModule("ur7e", true);
    }
    else if(n == "UR7eFloatingBase")
    {
      return new mc_robots::UR5eRobotModule("ur7e", false);
    }
#ifdef WITH_MC_ROBOT_TOOLS
    if(auto * module = createWithTools(n))
    {
      return module;
    }
#endif
    mc_rtc::log::error("UR5e module Cannot create an object of type {}", n);
    return nullptr;
  }
}
