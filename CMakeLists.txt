cmake_minimum_required(VERSION 3.8)
project(gnss_emcl2)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_executable(gnss_emcl2
  src/gnss_emcl2_node.cpp
  src/GnssInput.cpp
  src/GnssFusion.cpp
  src/Recovery.cpp
  src/ExpResetMcl2.cpp
  src/Mcl.cpp
  src/Particle.cpp
  src/OdomModel.cpp
  src/Pose.cpp
  src/Scan.cpp
  src/LikelihoodFieldMap.cpp
)
target_compile_features(gnss_emcl2 PRIVATE cxx_std_17)
target_compile_options(gnss_emcl2 PRIVATE -Wall -Wextra -Wpedantic)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_recovery test/test_recovery.cpp)
  target_include_directories(test_recovery PRIVATE include)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(recovery_ros test/test_recovery_ros.py TIMEOUT 90
    ENV PYTHONNOUSERSITE=1 ROS_DOMAIN_ID=216 ROS_LOCALHOST_ONLY=1)
endif()

install(FILES LICENSE LICENSE-LGPL-2.1 LICENSE-Apache-2.0 COPYING DESTINATION share/${PROJECT_NAME})
ament_auto_package(INSTALL_TO_SHARE config launch)
