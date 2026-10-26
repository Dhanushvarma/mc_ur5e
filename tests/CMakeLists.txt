# The base models, then the tool variants whose tools are installed
set(TEST_MODELS "UR5e" "UR5eFloatingBase")

find_package(mc_robot_tools QUIET)
if(mc_robot_tools_FOUND)
  find_file(
    _HAS_GRIPPER mc_robotiq_gripper.so
    PATHS "${MC_ROBOTS_RUNTIME_INSTALL_PREFIX}"
    NO_DEFAULT_PATH)
  find_file(
    _HAS_CAMERA mc_realsense_camera.so
    PATHS "${MC_ROBOTS_RUNTIME_INSTALL_PREFIX}"
    NO_DEFAULT_PATH)
  find_file(
    _HAS_CALLM_EEF_MOUNT mc_callm_eef_mount.so
    PATHS "${MC_ROBOTS_RUNTIME_INSTALL_PREFIX}"
    NO_DEFAULT_PATH)
  if(_HAS_GRIPPER)
    list(APPEND TEST_MODELS "UR5eGripper")
  endif()
  if(_HAS_CAMERA AND _HAS_GRIPPER)
    list(APPEND TEST_MODELS "UR5eCameraGripper")
  endif()
  if(_HAS_CALLM_EEF_MOUNT AND _HAS_GRIPPER)
    list(APPEND TEST_MODELS "UR5eCallM" "UR5eCallMFloatingBase")
  endif()
endif()

message(STATUS "Tests: will test models: ${TEST_MODELS}")

if(TARGET ur5e)
  foreach(MODEL ${TEST_MODELS})
    string(TOLOWER ${MODEL} MODEL_LOWER)
    set(ROBOT_MODULE_PARAMS "\"${MODEL}\"")
    configure_file(
      "${CMAKE_CURRENT_SOURCE_DIR}/loader.in.cpp"
      "${CMAKE_CURRENT_BINARY_DIR}/mc_ur5e/loader_${MODEL_LOWER}.cpp")
    add_executable(
      loader_${MODEL_LOWER}
      "${CMAKE_CURRENT_BINARY_DIR}/mc_ur5e/loader_${MODEL_LOWER}.cpp")
    target_link_libraries(loader_${MODEL_LOWER} PUBLIC mc_rtc::mc_rbdyn)
    add_test(NAME loader_${MODEL_LOWER}
             COMMAND loader_${MODEL_LOWER} "$<TARGET_FILE_DIR:ur5e>"
                     "${MC_ROBOTS_RUNTIME_INSTALL_PREFIX}")
  endforeach()
endif()
