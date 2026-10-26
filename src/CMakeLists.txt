# Here we find a typical ROS description package, this set the
# MC_UR5E_DESCRIPTION_PATH CMake variable
find_description_package(mc_ur5e_description)
if(EXISTS "${MC_UR5E_DESCRIPTION_PATH}/share/mc_ur5e_description")
  set(MC_UR5E_DESCRIPTION_PATH
      "${MC_UR5E_DESCRIPTION_PATH}/share/mc_ur5e_description")
endif()

# Generate the robot module C++ code using this value
configure_file(ur5e.in.cpp "${CMAKE_CURRENT_BINARY_DIR}/ur5e.cpp")

set(ur5e_SRC "${CMAKE_CURRENT_BINARY_DIR}/ur5e.cpp" module.cpp)
set(ur5e_HDR ur5e.h)

add_robot(ur5e ${ur5e_SRC} ${ur5e_HDR})
target_include_directories(ur5e PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")

# Optional tools on the flange (grippers, cameras, CALL-M's wrist mount), as in
# mc_kinova
find_package(mc_robot_tools QUIET)
if(mc_robot_tools_FOUND)
  message(STATUS "mc_robot_tools found: enabling the tool variants")
  target_link_libraries(ur5e PRIVATE mc_robot_tools)
  target_compile_definitions(ur5e PRIVATE WITH_MC_ROBOT_TOOLS)
  # CALL-M's wrist mount (CallMEefMount) is only in mc_robot_tools versions that
  # list it
  get_target_property(_tools_include mc_robot_tools
                      INTERFACE_INCLUDE_DIRECTORIES)
  find_file(
    _tools_header mc_robot_tools/mc_robot_tools.h
    PATHS ${_tools_include}
    NO_DEFAULT_PATH)
  if(_tools_header)
    file(STRINGS "${_tools_header}" _tools_callm REGEX "listCallMEefMount")
    if(_tools_callm)
      target_compile_definitions(ur5e PRIVATE WITH_CALLM_EEF_MOUNT)
    endif()
  endif()
else()
  message(STATUS "mc_robot_tools not found: no tool variants")
endif()
