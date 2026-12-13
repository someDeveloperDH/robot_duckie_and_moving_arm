"""Build or run the Duckiebot and SO-101 mission under Isaac Sim 5.1.0."""

import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import sys
import time
import traceback

PROJECT = Path(__file__).resolve().parent
USD = PROJECT / "Duckiebot_SO101.usd"
STARTS = {"A-01": (0.00, 0.000, 0.0), "A-02": (0.05, 0.018, -5.0),
          "A-03": (0.12, -0.019, 6.0), "A-04": (0.00, 0.46, 0.0)}  # x, y and heading offsets
FPS = 20
PHYSICS_HZ = 120


def run(app, args):
    import carb
    import numpy as np
    import omni.usd
    from PIL import Image
    from pxr import Gf, Sdf, UsdGeom, UsdShade
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.sensors.camera import Camera

    from arm_scene import CUBE, CUBE_EDGE, add_arm, read_plan
    from controller import IMAGE_HEIGHT, IMAGE_WIDTH
    from scene import BODY, BOT, CAMERA, DOCK_LIMITS, DOCK_X, TRACK_START, WHEEL_NAMES, build_scene, line_y, track_heading

    context = omni.usd.get_context()
    plan = read_plan()
    if args.mode == "build":
        enable_extension("isaacsim.asset.importer.urdf")
        context.new_stage()
        stage = context.get_stage()
        build_scene(stage)
        add_arm(stage, plan)
        if not stage.GetRootLayer().Export(str(USD)):
            raise RuntimeError(f"Could not write {USD}")
        print(f"SCENE_BUILT {USD}", flush=True)
        return

    if not USD.is_file() or not context.open_stage(USD.as_posix()):
        raise RuntimeError("Scene missing or invalid. Run run.cmd build first.")
    stage = context.get_stage()
    wrist_camera_path = stage.GetRootLayer().customLayerData.get("so101WristCamera")
    enable_extension("isaacsim.ros2.bridge")
    app.update()
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from ros_nodes import ArmDriver, ArmWaypoints, DuckieDriver, MissionManager, VisionNode

    start_offset, lateral_offset, yaw_offset = STARTS[args.start]
    x = TRACK_START + start_offset
    start = ((DOCK_X, 0.0, 0.0) if args.mode == "arm" else
             (x, line_y(x) + lateral_offset, math.degrees(track_heading(x)) + yaw_offset))
    stage.SetEditTarget(stage.GetSessionLayer())
    bot = stage.GetPrimAtPath(BOT)
    bot.GetAttribute("xformOp:translate").Set(Gf.Vec3d(start[0], start[1], 0.0))
    bot.GetAttribute("xformOp:rotateZ").Set(start[2])
    arm_path = stage.GetRootLayer().customLayerData["so101Articulation"]
    carb.settings.get_settings().set_bool("/rtx/post/tonemap/enable", False)
    carb.settings.get_settings().set_int("/rtx/post/aa/op", 0)

    world = World(physics_dt=1 / PHYSICS_HZ, rendering_dt=1 / FPS, stage_units_in_meters=1.0,
                  physics_prim_path="/World/PhysicsScene", set_defaults=False)
    duck = world.scene.add(SingleArticulation(BODY, name="duckiebot"))
    arm = world.scene.add(SingleArticulation(arm_path, name="so101"))
    cube = world.scene.add(SingleRigidPrim(CUBE, name="cargo"))
    world.reset()
    camera = None
    if args.camera_source != "software":
        camera = Camera(prim_path=CAMERA, resolution=(IMAGE_WIDTH, IMAGE_HEIGHT))
        camera.initialize()
    software_camera = None
    camera_source = None
    arm_idxs = np.array([arm.get_dof_index(name) for name in plan["joints"]])
    wheel_idxs = np.array([duck.get_dof_index(name) for name in WHEEL_NAMES])
    ready = np.asarray(plan["waypoints"][0]["q_rad"])
    arm_control = arm.get_articulation_controller()
    stiffness, damping = arm_control.get_gains()
    print("ARM_DOF_GAINS", stiffness.tolist(), damping.tolist(), flush=True)
    stiffness[arm_idxs] = [32.0, 42.0, 34.0, 16.0, 9.0, 4.0]
    damping[arm_idxs] = [4.0, 4.5, 3.5, 2.1, 1.2, 0.35]
    arm_control.set_gains(stiffness, damping)
    arm.set_joint_positions(ready, arm_idxs)
    arm.set_joint_velocities(np.zeros(len(ready)), arm_idxs)
    arm.apply_action(ArticulationAction(joint_positions=ready, joint_indices=arm_idxs))
    cube.set_world_pose(position=np.asarray(plan["pick"]) + [0.0, 0.0, 0.0004])
    cube.set_linear_velocity(np.zeros(3))
    cube.set_angular_velocity(np.zeros(3))

    if args.gui:
        if args.wrist_view or args.overview:
            from omni.kit.viewport.utility import get_active_viewport
            viewport = get_active_viewport()
            viewport.camera_path = wrist_camera_path if args.wrist_view else "/World/TrackOverview"
            print("SCENE_OPEN", USD, "camera", viewport.camera_path, flush=True)
        else:
            from isaacsim.core.utils.viewports import set_camera_view
            set_camera_view(eye=[2.77, -1.93, 1.68], target=[2.30, -0.24, 0.0])

    if args.wait_for_play:
        world.pause()
        app.update()
        print("PLAY_READY", flush=True)
        while app.is_running() and not world.is_playing():
            app.update()
            time.sleep(0.025)
        if not app.is_running():
            return
        print("PLAY_STARTED", flush=True)

    output = args.output or (PROJECT / "results" / (datetime.now().strftime("%Y%m%d-%H%M%S-%f") + "-" + args.mode))
    output.mkdir(parents=True, exist_ok=False)
    colors = {"red": (0.95, 0.025, 0.035), "green": (0.025, 0.95, 0.055), "blue": (0.04, 0.28, 1.0)}
    led = UsdShade.Shader.Get(stage, "/World/Looks/StatusLED/Preview")

    def set_led(color):
        rgb = Gf.Vec3f(*colors[color])
        led.GetInput("diffuseColor").Set(rgb)
        led.GetInput("emissiveColor").Set(rgb * 0.9)

    automatic = args.mode in ("mission", "drive")
    rclpy.init(args=[])
    executor = SingleThreadedExecutor()
    driver = DuckieDriver(set_led, automatic)
    arm_driver = ArmDriver(plan["joints"], plan["limits_rad"])
    vision = VisionNode() if automatic else None
    manager = MissionManager() if args.mode == "mission" else None
    route = [(row["seconds"], row["phase"], np.asarray(row["q_rad"])) for row in plan["waypoints"]]
    loader = ArmWaypoints(plan["joints"], route, start_immediately=args.mode == "arm") if args.mode in ("arm", "mission") else None
    for node in (driver, arm_driver, vision, manager, loader):
        if node:
            executor.add_node(node)
    arm_driver.target = ready

    def pump(count=10):
        for _ in range(count):
            executor.spin_once(timeout_sec=0.0)

    def pose():
        xyz, quaternion = duck.get_world_pose()
        w, x, y, z = quaternion
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        return np.asarray(xyz), yaw

    def cargo_measurement(xyz, yaw):
        cube_xyz, _ = cube.get_world_pose()
        dx, dy = np.asarray(cube_xyz[:2]) - xyz[:2]
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        inside = (abs(local_x + 0.040) <= 0.042 - CUBE_EDGE / 2
                  and abs(local_y) <= 0.045 - CUBE_EDGE / 2
                  and 0.050 <= cube_xyz[2] - xyz[2] <= 0.109)
        still = np.linalg.norm(cube.get_linear_velocity()) < 0.018
        return list(map(float, cube_xyz)), bool(inside and still)

    snapshot_states = set()
    telemetry = []
    transitions = []
    last_state = None
    image_frames = 0
    cargo_ok = False
    status = "timeout"
    lost_frames = 0
    max_track_error = 0.0
    dock_error = None
    start_wall = time.monotonic()

    try:
        # Allow DDS discovery and render the first valid frame before issuing motion.
        deadline = time.monotonic() + 5.0
        while vision and driver.camera.get_subscription_count() == 0 and time.monotonic() < deadline:
            pump()
            time.sleep(0.03)
        if vision and driver.camera.get_subscription_count() == 0:
            raise RuntimeError("ROS 2 camera publisher did not discover the vision subscriber")
        for frame in range(round(args.seconds * FPS)):
            if not app.is_running():
                status = "closed"
                break
            seconds = frame / FPS
            driver.seconds = seconds
            pump()
            if loader:
                loader.tick(seconds)
            if manager:
                manager.tick()
            pump()
            wheel_target = driver.wheel_targets()
            duck.apply_action(ArticulationAction(joint_velocities=wheel_target, joint_indices=wheel_idxs))
            arm.apply_action(ArticulationAction(joint_positions=arm_driver.target, joint_velocities=np.zeros(len(ready)),
                                                joint_indices=arm_idxs))
            if not args.gui and (software_camera is not None or args.camera_source == "software"):
                for _ in range(PHYSICS_HZ // FPS):
                    world.step(render=False)
            else:
                world.step(render=True)

            rgba = camera.get_rgba() if camera is not None and camera_source != "software" else None
            rgb = None
            if rgba is not None and rgba.shape == (IMAGE_HEIGHT, IMAGE_WIDTH, 4):
                rgb = np.ascontiguousarray(rgba[:, :, :3], dtype=np.uint8)
                if rgb.max() > 0 and camera_source is None:
                    camera_source = "isaac"
                    print("CAMERA_SOURCE isaac", flush=True)
            if software_camera is None and (args.camera_source == "software"
                    or (args.camera_source == "auto" and frame >= FPS and camera_source is None)):
                from track_camera import TrackCamera
                software_camera = TrackCamera(stage, (IMAGE_WIDTH, IMAGE_HEIGHT))
                camera_source = "software"
                print("CAMERA_SOURCE software", flush=True)
            if software_camera is not None:
                rgb = software_camera.rgb(*duck.get_world_pose())
            if rgb is not None and rgb.max() > 0:
                driver.publish_image(rgb)
                image_frames += 1
            positions = arm.get_joint_positions(arm_idxs)
            arm_driver.publish_state(positions, arm.get_joint_velocities(arm_idxs), seconds)
            pump()

            xyz, yaw = pose()
            cargo_xyz, cargo_ok = cargo_measurement(xyz, yaw)
            if loader and loader.end_pending:
                loader.finish(cargo_ok)
                pump()
            if manager:
                manager.tick()
            vision_state = vision.state if vision else "manual" if not loader else "arm_only"
            arm_state = loader.phase if loader else "idle"
            mission_state = manager.state if manager else "standalone"
            states = (vision_state, arm_state, mission_state, driver.color)
            if states != last_state:
                event = dict(t_s=seconds, vision=vision_state, arm=arm_state, mission=mission_state, led=driver.color)
                transitions.append(event)
                print(json.dumps(event), flush=True)
                last_state = states
            if rgb is not None and rgb.max() > 0 and vision_state not in snapshot_states:
                Image.fromarray(rgb).save(output / f"camera-{vision_state}.png")
                snapshot_states.add(vision_state)

            obs = vision.observation if vision else None
            linear, angular = vision.velocity if vision else (0.0, 0.0)
            if vision_state in ("follow", "approach"):
                max_track_error = max(max_track_error, abs(float(xyz[1]) - line_y(float(xyz[0]))))
            if vision_state == "line_lost":
                lost_frames += 1
            else:
                lost_frames = 0
            if vision and vision.docked_frames >= 8 and dock_error is None:
                dock_error = [float(xyz[0]) - DOCK_X, float(xyz[1]), math.degrees(yaw)]
            wheels = duck.get_joint_velocities(wheel_idxs)
            telemetry.append([seconds, *map(float, xyz), math.degrees(yaw),
                              obs.line_x if obs else None, obs.red_row if obs else None, linear, angular,
                              *wheel_target, *wheels, *cargo_xyz, *positions, *arm_driver.target, *states])

            if manager and manager.state in ("done", "failed"):
                status = manager.state
                break
            if args.mode == "arm" and loader.phase in ("loaded", "failed"):
                status = loader.phase
                break
            if args.mode == "drive" and vision.docked_frames >= 8:
                status = "docked"
                break
            if lost_frames >= FPS * 2:
                status = "line_lost_stop"
                break
            if vision and not image_frames and frame >= 3 * FPS - 1:
                status = "camera_unavailable"
                break
            if args.gui or args.mode == "manual":
                time.sleep(max(0, start_wall + (frame + 1) / FPS - time.monotonic()))

        if args.gui and not args.overview and app.is_running():
            for _ in range(round(args.hold * FPS)):
                if not app.is_running():
                    break
                world.render()
                time.sleep(1 / FPS)
    finally:
        columns = ["t_s", "x_m", "y_m", "z_m", "yaw_deg", "line_px", "red_row_px", "v_m_s", "w_rad_s",
                   "left_target_rad_s", "right_target_rad_s", "left_measured_rad_s", "right_measured_rad_s",
                   "cube_x_m", "cube_y_m", "cube_z_m", *[name + "_rad" for name in plan["joints"]],
                   *[name + "_target_rad" for name in plan["joints"]], "vision", "arm", "mission", "led"]
        with (output / "telemetry.csv").open("w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(columns)
            writer.writerows(telemetry)
        dock_ok = bool(dock_error and all(abs(err) <= limit for err, limit in zip(dock_error, DOCK_LIMITS)))
        summary = dict(mode=args.mode, test_id=args.start, initial_xy_yaw=start, status=status, rgb_frames=image_frames,
                       camera_source=camera_source,
                       received_vision_frames=vision.count if vision else None, dock_error_m_m_deg=dock_error,
                       dock_limits_m_m_deg=DOCK_LIMITS, dock_within_limits=dock_ok,
                       max_track_center_error_m=max_track_error, cargo_settled_inside_tray=cargo_ok,
                       led=driver.color, wall_seconds=time.monotonic() - start_wall, events=transitions)
        (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        print("RUN_RESULT", json.dumps(summary), flush=True)
        executor.shutdown()
        for node in (driver, arm_driver, vision, manager, loader):
            if node:
                node.destroy_node()
        rclpy.shutdown()

    if args.overview and app.is_running():
        world.pause()
        print("OVERVIEW_OPEN_AFTER_RUN", status, flush=True)
        while app.is_running():
            if world.is_playing():
                world.pause()
            app.update()
            time.sleep(0.025)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("build", "view", "mission", "drive", "arm", "manual"), nargs="?", default="mission")
    parser.add_argument("--start", choices=STARTS, default="A-01")
    parser.add_argument("--seconds", type=float, default=45.0)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--wrist-view", action="store_true", help="Use the SO-101 wrist camera in the viewport")
    parser.add_argument("--camera-source", choices=("auto", "isaac", "software"), default="auto")
    parser.add_argument("--wait-for-play", action="store_true", help="Wait for Play before starting GUI control")
    parser.add_argument("--hold", type=float, default=12.0)
    parser.add_argument("--graphics", choices=("d3d12", "vulkan"), default="d3d12")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--portable-root")
    args, kit_args = parser.parse_known_args()
    args.overview = args.mode == "view"
    if args.overview:
        args.mode = "drive"
        args.gui = True
        args.wait_for_play = True
    if args.wait_for_play and (not args.gui or args.mode == "build"):
        parser.error("--wait-for-play requires a simulation mode with --gui")
    sys.argv[1:] = (["--portable-root", args.portable_root] if args.portable_root else []) + kit_args
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui, "create_new_stage": False, "multi_gpu": False,
                         "enable_crashreporter": False, "width": 960, "height": 540, "anti_aliasing": 0,
                         "extra_args": [f"--/app/vulkan={'true' if args.graphics == 'vulkan' else 'false'}", "--/app/extensions/registryEnabled=false",
                                        "--/rtx/post/aa/op=0", "--/rtx/post/dlss/execMode=2"]})
    try:
        run(app, args)
    except Exception:
        traceback.print_exc()
        sys.stderr.flush()
        app.close()
        raise
    app.close()


if __name__ == "__main__":
    main()
