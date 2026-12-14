@echo off
REM 내장 ROS 2 설정이 된 cmd 창 열기 (Isaac Sim 설치 폴더에 복사해 더블클릭)
REM 열린 창에서: python.bat D:\so101\r3_tools.py echo  (하드가 E: 로 잡히면 E:\so101)
chcp 65001 >nul
if not defined isaac_sim_package_path set "isaac_sim_package_path=%~dp0."
set ROS_DISTRO=jazzy
set RMW_IMPLEMENTATION=rmw_fastrtps_cpp
set ROS_DOMAIN_ID=0
set PATH=%PATH%;%isaac_sim_package_path%\exts\isaacsim.ros2.core\jazzy\lib
cd /d "%isaac_sim_package_path%"
echo ROS 2 (jazzy, internal) ready. Example: python.bat ^<so101 folder^>\r3_tools.py echo
cmd /k
