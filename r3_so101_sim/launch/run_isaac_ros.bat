@echo off
REM Isaac Sim 6.0 + 내장 ROS 2 Jazzy 로 실행 (Isaac Sim 설치 폴더에 복사해 더블클릭)
chcp 65001 >nul
if not defined isaac_sim_package_path set "isaac_sim_package_path=%~dp0."
set ROS_DISTRO=jazzy
set RMW_IMPLEMENTATION=rmw_fastrtps_cpp
set ROS_DOMAIN_ID=0
set PATH=%PATH%;%isaac_sim_package_path%\exts\isaacsim.ros2.core\jazzy\lib
call "%isaac_sim_package_path%\isaac-sim.bat" --/isaac/startup/ros_bridge_extension=isaacsim.ros2.bridge
