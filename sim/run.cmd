@echo off
setlocal
if not defined ISAAC_SIM_ROOT set "ISAAC_SIM_ROOT=C:\isaacsim"
if not defined DUCKIE_RUNTIME set "DUCKIE_RUNTIME=%TEMP%\Duckiebot-IsaacSim-510"
if not defined ROS_DOMAIN_ID set "ROS_DOMAIN_ID=31"
set "ROS_DISTRO=humble"
set "RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
set "ROS_LOCALHOST_ONLY=0"
set "ROS_LOG_DIR=%DUCKIE_RUNTIME%\ros-logs"
set "PYTHONDONTWRITEBYTECODE=1"
set "FASTRTPS_DEFAULT_PROFILES_FILE=%~dp0fastdds.xml"
set "FASTDDS_DEFAULT_PROFILES_FILE=%~dp0fastdds.xml"
set "DUCKIE_ROS=%ISAAC_SIM_ROOT%\exts\isaacsim.ros2.bridge\humble"
set "PATH=%DUCKIE_ROS%\lib;%PATH%"
if /I "%~1"=="leader-test" (
    set "PYTHONPATH=%DUCKIE_ROS%\rclpy;%PYTHONPATH%"
    call "%ISAAC_SIM_ROOT%\python.bat" -u "%~dp0check_leader.py"
) else if /I "%~1"=="leader" (
    set "PYTHONPATH=%DUCKIE_ROS%\rclpy;%PYTHONPATH%"
    call "%ISAAC_SIM_ROOT%\python.bat" -u "%~dp0leader_bridge.py" %2 %3 %4
) else if /I "%~1"=="client" (
    set "PYTHONPATH=%DUCKIE_ROS%\rclpy;%PYTHONPATH%"
    call "%ISAAC_SIM_ROOT%\python.bat" -u "%~dp0client.py" %2 %3 %4 %5
) else (
    call "%ISAAC_SIM_ROOT%\python.bat" -u "%~dp0simulate.py" --portable-root "%DUCKIE_RUNTIME%" %*
)
exit /b %errorlevel%
