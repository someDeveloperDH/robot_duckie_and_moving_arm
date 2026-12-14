"""Isaac Sim 내장 ROS 2 (rclpy) 를 python.bat 에서 쓰게 해 주는 도우미

다른 스크립트 맨 위에서 `import isaac_ros_env` 하면,
Isaac Sim 폴더(exts 아래)에서 rclpy 와 ROS 2 DLL 폴더를 찾아 파이썬 경로에 넣는다.
시스템에 ROS 2 가 설치돼 있어 rclpy 를 바로 import 할 수 있으면 아무것도 안 함.
"""
import glob
import os
import sys


def _setup():
    try:
        import rclpy  # noqa: F401  이미 되면 끝
        return
    except ImportError:
        pass

    root = os.environ.get("isaac_sim_package_path") or os.path.dirname(os.path.abspath(sys.executable))
    # python.bat 은 보통 <isaac-sim>\kit\python\python.exe 를 씀 -> 위로 올라가며 exts 폴더 찾기
    d = root
    for _ in range(4):
        if os.path.isdir(os.path.join(d, "exts")):
            root = d
            break
        d = os.path.dirname(d)

    distro = os.environ.get("ROS_DISTRO", "jazzy")
    hits = glob.glob(os.path.join(root, "exts", "isaacsim.ros2*", distro, "**", "rclpy", "__init__.py"),
                     recursive=True)
    if not hits:
        raise SystemExit(
            f"[isaac_ros_env] {root}\\exts 아래에서 {distro} rclpy 를 못 찾음.\n"
            f"  cmd 에서 확인: dir /s /b \"{root}\\exts\\rclpy\"  결과를 Claude 에게 보내기")
    rclpy_dir = os.path.dirname(min(hits, key=len))
    site = os.path.dirname(rclpy_dir)
    sys.path.insert(0, site)

    # Windows 파이썬 3.8+ 는 PATH 로 DLL 을 안 찾으므로 lib 폴더를 직접 등록
    libs = glob.glob(os.path.join(root, "exts", "isaacsim.ros2*", distro, "lib"))
    for lib in libs:
        os.environ["PATH"] = lib + os.pathsep + os.environ.get("PATH", "")
        if hasattr(os, "add_dll_directory"):
            os.add_dll_directory(lib)
    os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
    print(f"[isaac_ros_env] rclpy: {site}")


_setup()
