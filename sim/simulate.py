"""Build or run the Duckiebot and SO-101 mission under Isaac Sim 5.1.0."""

import argparse
import csv
from datetime import datetime
from itertools import product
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
ACT_MODELS = PROJECT / "models" / "act"
FPS = 20
PHYSICS_HZ = 120


def run(app, args):
    import carb
    import numpy as np
    import omni.usd
    from PIL import Image
    from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics, UsdShade
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.sensors.camera import Camera

    from arm_scene import CUBE, CUBE_EDGE, add_arm, read_plan
    from act_client import ACT_FPS, ACT_PYTHON, ActClient
    from act_worker import SHAPE
    from controller import IMAGE_HEIGHT, IMAGE_WIDTH
    from scene import (BODY, BOT, CAMERA, DOCK_LIMITS, DOCK_X, STOP_LINE, TRACK_START,
                       WHEEL_NAMES, build_scene, line_y, track_heading)

    context = omni.usd.get_context()
    plan = json.loads(args.plan.read_text(encoding="utf-8")) if args.plan else read_plan()
    scene_path = args.scene or USD
    if args.mode == "build":
        enable_extension("isaacsim.asset.importer.urdf")
        context.new_stage()
        stage = context.get_stage()
        build_scene(stage)
        add_arm(stage, plan)
        if not stage.GetRootLayer().Export(str(scene_path)):
            raise RuntimeError(f"Could not write {scene_path}")
        print(f"SCENE_BUILT {scene_path}", flush=True)
        return

    if not scene_path.is_file() or not context.open_stage(scene_path.resolve().as_posix()):
        raise RuntimeError("Scene missing or invalid. Run run.cmd build first.")
    stage = context.get_stage()
    wrist_camera_path = stage.GetRootLayer().customLayerData.get("so101WristCamera")
    enable_extension("isaacsim.ros2.bridge")
    app.update()
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from ros_nodes import ArmAct, ArmDriver, ArmWaypoints, DuckieDriver, MissionManager, VisionNode
    from eval_r1 import InterfaceProbe

    start_offset, lateral_offset, yaw_offset = STARTS[args.start]
    x = TRACK_START + start_offset
    start = ((DOCK_X, 0.0, 0.0) if args.mode == "arm" else
             (x, line_y(x) + lateral_offset, math.degrees(track_heading(x)) + yaw_offset))
    stage.SetEditTarget(stage.GetSessionLayer())
    wrist_optics = None
    if args.act_path:
        wrist_optics = UsdGeom.Camera.Get(stage, wrist_camera_path) if wrist_camera_path else None
        if not wrist_optics:
            raise RuntimeError("The scene is missing the SO-101 wrist camera")
        if args.act_wrist_focal_mm is not None:
            wrist_optics.GetFocalLengthAttr().Set(args.act_wrist_focal_mm)
    stop_line = UsdGeom.Imageable(stage.GetPrimAtPath(STOP_LINE)) if args.hide_stop_line_after_dock else None
    if args.hide_stop_line_after_dock and not stop_line:
        raise RuntimeError(f"Scene is missing the stop line at {STOP_LINE}")
    bot = stage.GetPrimAtPath(BOT)
    bot.GetAttribute("xformOp:translate").Set(Gf.Vec3d(start[0], start[1], 0.0))
    bot.GetAttribute("xformOp:rotateZ").Set(start[2])
    arm_path = stage.GetRootLayer().customLayerData["so101Articulation"]
    arm_root = stage.GetPrimAtPath(arm_path).GetParent()
    for prim in Usd.PrimRange(arm_root):
        if prim.IsA(UsdPhysics.RevoluteJoint):
            inertia = 0.0008 if prim.GetName() == "gripper" else 0.004
            PhysxSchema.PhysxJointAPI.Apply(prim).CreateArmatureAttr(inertia)
    stand = stage.GetPrimAtPath("/World/LoadingStation/PickStand")
    PhysxSchema.PhysxCollisionAPI.Apply(stand).CreateContactOffsetAttr(0.001)
    carb.settings.get_settings().set_bool("/rtx/post/tonemap/enable", False)
    carb.settings.get_settings().set_int("/rtx/post/aa/op", 0)

    fps = ACT_FPS if args.act_path else FPS
    physics_hz = 6 * fps if args.act_path else PHYSICS_HZ
    world = World(physics_dt=1 / physics_hz, rendering_dt=1 / fps, stage_units_in_meters=1.0,
                  physics_prim_path="/World/PhysicsScene", set_defaults=False)
    duck = world.scene.add(SingleArticulation(BODY, name="duckiebot"))
    arm = world.scene.add(SingleArticulation(arm_path, name="so101"))
    cube = world.scene.add(SingleRigidPrim(CUBE, name="cargo"))
    if args.cube_mass_g is not None:
        cube.set_mass(args.cube_mass_g / 1000)
    if args.gui:
        if args.wrist_view or args.overview or (args.mode == "drive" and not args.r1_first):
            from omni.kit.viewport.utility import get_active_viewport
            viewport = get_active_viewport()
            viewport.camera_path = wrist_camera_path if args.wrist_view else "/World/TrackOverview"
            print("SCENE_OPEN", scene_path, "camera", viewport.camera_path, flush=True)
        else:
            from isaacsim.core.utils.viewports import set_camera_view
            if args.mode in ("arm", "teleop"):
                set_camera_view(eye=[3.65, -0.66, 0.59], target=[3.10, -0.03, 0.10])
            elif args.mode == "r1" or args.r1_first:
                set_camera_view(eye=[1.80, -1.28, 0.65], target=[1.31, -0.40, 0.04])
            else:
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

    # Bind the articulations after Play, since Stop invalidates PhysX handles.
    world.reset()
    # The arm servos compensate their own link weight while the cargo remains fully dynamic.
    arm.disable_gravity()
    camera = None
    publish_camera = args.mode not in ("arm", "teleop") or args.gui
    if publish_camera and args.camera_source != "software":
        camera = Camera(prim_path=CAMERA, resolution=(IMAGE_WIDTH, IMAGE_HEIGHT))
        camera.initialize()
    wrist_camera = None
    wrist_renderer = None
    wrist_source = None
    if args.act_path:
        if args.act_camera != "warp":
            wrist_camera = Camera(prim_path=wrist_camera_path, resolution=(SHAPE[2], SHAPE[1]))
            wrist_camera.initialize()
    software_camera = None
    camera_source = None
    arm_idxs = np.array([arm.get_dof_index(name) for name in plan["joints"]])
    wheel_idxs = np.array([duck.get_dof_index(name) for name in WHEEL_NAMES])
    output = args.output or (PROJECT / "results" / (datetime.now().strftime("%Y%m%d-%H%M%S-%f") + "-" + args.mode))
    output.mkdir(parents=True, exist_ok=False)
    grasp_probe = None
    if args.grasp_probe:
        from grasp_probe import GraspProbe, clear_pick_area
        grasp_probe = GraspProbe(stage, arm_root, CUBE, output)
        if args.empty_grasp:
            clear_pick_area(stage)
    act = (ActClient(args.act_path, args.act_python or ACT_PYTHON, args.act_device, plan["limits_rad"],
                     output / "act-worker.log") if args.act_path else None)
    start_profile = None
    if act and (act.folder / "train_config.json").is_file():
        training = json.loads((act.folder / "train_config.json").read_text(encoding="utf-8"))
        profiles = json.loads((PROJECT / "act_start_profiles.json").read_text(encoding="utf-8"))
        start_profile = profiles.get(training.get("dataset", {}).get("repo_id"))
    ready = np.asarray(plan["waypoints"][0]["q_rad"])
    if start_profile:
        ready = np.asarray(start_profile["observation_state"]) * act.scale + act.offset
        if np.any(ready < act.limits[:, 0]) or np.any(ready > act.limits[:, 1]):
            raise ValueError("Recorded ACT start pose exceeds the simulated joint limits with the current mapping")
        if args.act_wrist_focal_mm is None:
            wrist_optics.GetFocalLengthAttr().Set(7.0)
    elif act:
        # The square cube allows a half-turn of the jaw around the approach axis.
        # Use the equivalent wrist branch closer to the recorded ACT poses.
        roll = plan["joints"].index("wrist_roll")
        wrapped_roll = (ready[roll] + math.pi / 2) % math.pi - math.pi / 2
        lower, upper = plan["limits_rad"][roll]
        if lower <= wrapped_roll <= upper:
            ready[roll] = wrapped_roll
    arm_control = arm.get_articulation_controller()
    stiffness, damping = arm_control.get_gains()
    print("ARM_DOF_GAINS", stiffness.tolist(), damping.tolist(), flush=True)
    stiffness[arm_idxs] = [72.0, 85.0, 68.0, 52.0, 24.0, 10.0]
    damping[arm_idxs] = [4.0, 4.0, 3.0, 2.2, 1.0, 0.14]
    if args.grip_drive != "stock":
        gain, damping_gain, force_limit = (100.0, 0.7, 2.5) if args.grip_drive == "strong" else (55.0, 0.45, 1.5)
        stiffness[arm_idxs[-1]], damping[arm_idxs[-1]] = gain, damping_gain
        if args.grip_drive == "firm-usd":
            for prim in Usd.PrimRange(arm_root):
                if prim.IsA(UsdPhysics.RevoluteJoint) and prim.GetName() == "gripper":
                    UsdPhysics.DriveAPI.Get(prim, "angular").GetMaxForceAttr().Set(force_limit)
        else:
            arm_control.set_max_efforts(np.asarray([force_limit]), joint_indices=arm_idxs[-1:])
    arm_control.set_gains(stiffness, damping)
    applied_kp, applied_kd = arm_control.get_gains()
    grip_readback = [float(values[arm_idxs[-1]]) for values in (applied_kp, applied_kd, arm_control.get_max_efforts())]
    print("GRIP_DRIVE_READBACK", grip_readback, flush=True)
    arm.set_joint_positions(ready, arm_idxs)
    arm.set_joint_velocities(np.zeros(len(ready)), arm_idxs)
    arm.apply_action(ArticulationAction(joint_positions=ready, joint_indices=arm_idxs))
    cube_yaw = math.radians(args.cube_yaw) / 2
    cube.set_world_pose(position=np.asarray(plan["pick"]) + [0.0, 0.0, 0.0004],
                        orientation=np.asarray([math.cos(cube_yaw), 0, 0, math.sin(cube_yaw)]))
    if args.empty_grasp:
        cube.set_world_pose(position=np.asarray([1.5, 0.5, 0.025]))
    cube.set_linear_velocity(np.zeros(3))
    cube.set_angular_velocity(np.zeros(3))
    if args.wait_for_play:
        print("PLAY_STARTED", flush=True)

    colors = {"red": (0.95, 0.025, 0.035), "green": (0.025, 0.95, 0.055), "blue": (0.04, 0.28, 1.0)}
    led = UsdShade.Shader.Get(stage, "/World/Looks/StatusLED/Preview")

    def set_led(color):
        rgb = Gf.Vec3f(*colors[color])
        led.GetInput("diffuseColor").Set(rgb)
        led.GetInput("emissiveColor").Set(rgb * 0.9)

    automatic = args.mode in ("mission", "drive")
    rclpy.init(args=[])
    executor = SingleThreadedExecutor()
    driver = DuckieDriver(set_led, automatic and not args.r1_first)
    arm_driver = ArmDriver(plan["joints"], plan["limits_rad"], teleop=args.mode == "teleop")
    if args.mode == "teleop":
        print(f"R4_MODE TELEOP | command={arm_driver.command_topic} | state=/so101/joint_states", flush=True)
    vision = VisionNode(check_dock_stripe=args.dock_visual_check) if automatic else None
    probe = InterfaceProbe() if args.mode == "r1" or args.r1_first else None
    r2_start_at = None
    if args.r1_first:
        vision.enabled = False
        drive_start_pose = tuple(np.array(value, copy=True) for value in duck.get_world_pose())
    manager = MissionManager() if args.mode == "mission" else None
    loader = None
    if act:
        loader = ArmAct(plan["joints"], act, args.act_timeout, start_immediately=args.mode == "arm")
    elif args.mode in ("arm", "mission"):
        route = [(row["seconds"], row["phase"], np.asarray(row["q_rad"])) for row in plan["waypoints"]]
        loader = ArmWaypoints(plan["joints"], route, start_immediately=args.mode == "arm")
        if args.mode == "arm":
            print(f"R3_MODE WAYPOINT | joints={', '.join(plan['joints'])} | unit=rad", flush=True)
            print(f"R3_ROS command={arm_driver.command_topic} | state=/so101/joint_states | JointState", flush=True)
            print("R3_INTERPOLATION cubic smoothstep s=3u^2-2u^3 | endpoint velocity=0", flush=True)
            print(f"R3_STEP 1/6 준비 | t=0.00 s | q_rad={np.round(ready, 3).tolist()}", flush=True)
            r3_steps = {"approach": (2, "접근"), "close": (3, "파지"),
                        "lift": (4, "들어올리기"), "transfer": (5, "이동"), "release": (6, "놓기")}
            route_by_phase = {phase: (when, q) for when, phase, q in route}
    rehearsal = None
    if args.r4_rehearsal:
        from leader_bridge import add_ros_conversion, add_synthetic_source, synthetic_calibration
        rehearsal = rclpy.create_node("r4_rehearsal_source_and_bridge")
        channels = synthetic_calibration(plan["joints"])
        source_names = [channel["source"] for channel in channels.values()]
        coefficients = [(channel["rad_per_unit"], channel["zero_rad"]) for channel in channels.values()]
        topic = "/leader/joint_states"
        print("R4_SOURCE SYNTHETIC | rehearsal, no physical leader", flush=True)
        add_ros_conversion(rehearsal, topic=topic, names=plan["joints"], source_names=source_names,
                           coefficients=coefficients, limits=plan["limits_rad"], mode="SYNTHETIC")
        add_synthetic_source(rehearsal, topic, ready, source_names, coefficients)
    for node in (driver, arm_driver, vision, manager, loader, probe, rehearsal):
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
    wrist_frames = 0
    cube_in_wrist_frustum_frames = 0
    first_cube_out_of_wrist_s = None
    stop_line_hidden_at = None
    framing_started_at = None
    frame_ready_at = None
    cargo_ok = False
    status = "timeout"
    lost_frames = 0
    skew_frames = 0
    max_track_error = 0.0
    dock_error = None
    start_wall = time.monotonic()

    try:
        if args.wait_for_leader:
            print(f"R4_WAIT_INPUT {arm_driver.command_topic}", flush=True)
            deadline = time.monotonic() + args.wait_for_leader
            while app.is_running() and not arm_driver.received_commands and time.monotonic() < deadline:
                pump()
                if args.gui:
                    world.render()
                time.sleep(0.02)
            if not arm_driver.received_commands:
                raise RuntimeError("No leader joint command received. Check the leader source and ROS_DOMAIN_ID.")
            start_wall = time.monotonic()
        # Allow DDS discovery and render the first valid frame before issuing motion.
        deadline = time.monotonic() + 5.0
        while vision and driver.camera.get_subscription_count() == 0 and time.monotonic() < deadline:
            pump()
            time.sleep(0.03)
        if vision and driver.camera.get_subscription_count() == 0:
            raise RuntimeError("ROS 2 camera publisher did not discover the vision subscriber")
        for frame in range(round(args.seconds * fps)):
            while args.gui and app.is_running() and not world.is_playing() and not world.is_stopped():
                app.update()
                time.sleep(0.025)
            if not app.is_running():
                status = "closed"
                break
            if args.gui and world.is_stopped():
                status = "stopped"
                break
            seconds = frame / fps
            if grasp_probe:
                grasp_probe.seconds = seconds
            driver.seconds = seconds
            if args.r1_first and r2_start_at is None and seconds >= 8.0:
                duck.set_world_pose(*drive_start_pose)
                duck.set_linear_velocity(np.zeros(3))
                duck.set_angular_velocity(np.zeros(3))
                duck.set_joint_velocities(np.zeros(2), wheel_idxs)
                driver.targets[:] = 0
                driver.last_command[:] = -10
                driver.automatic = True
                driver.color = "red"
                set_led("red")
                vision.enabled = True
                probe.capture_enabled = False
                r2_start_at = seconds
                if args.gui:
                    from omni.kit.viewport.utility import get_active_viewport
                    get_active_viewport().camera_path = "/World/TrackOverview"
                print("R2_START: reset Duckiebot to the line start after R1", flush=True)
            if probe and r2_start_at is None:
                probe.tick(seconds)
            pump()
            if loader:
                loader.tick(seconds)
            if manager:
                manager.tick()
            pump()
            if stop_line and stop_line_hidden_at is None and loader.mission_id is not None:
                stop_line.MakeInvisible()
                stop_line_hidden_at = seconds
                print("STOP_LINE_HIDDEN", seconds, flush=True)
            if (start_profile and loader.mission_id is not None and framing_started_at is None
                    and seconds - loader.started >= 0.2):
                cache = UsdGeom.XformCache()
                module = wrist_optics.GetPrim().GetParent()
                parent_to_world = cache.GetLocalToWorldTransform(module.GetParent())
                parent_inverse = parent_to_world.GetInverse()
                aim = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
                centers = [aim.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange().GetMidpoint()
                           for path in (CUBE, f"{BODY}/CargoTray")]
                target = parent_inverse.Transform((centers[0] + centers[1]) * 0.5)
                translation = module.GetAttribute("xformOp:translate")
                eye = parent_inverse.Transform(parent_to_world.Transform(translation.Get()) + Gf.Vec3d(0, 0.12, 0.07))
                translation.Set(eye)
                rotation = Gf.Matrix4d(1).SetLookAt(eye, target, Gf.Vec3d(0, 1, 0)).GetInverse().ExtractRotation()
                module.GetAttribute("xformOp:orient").Set(rotation.GetQuat())
                framing_started_at = seconds
            wheel_target = driver.wheel_targets()
            duck.apply_action(ArticulationAction(joint_velocities=wheel_target, joint_indices=wheel_idxs))
            arm.apply_action(ArticulationAction(joint_positions=arm_driver.target, joint_velocities=np.zeros(len(ready)),
                                                joint_indices=arm_idxs))
            render_wrist = (wrist_camera is not None and wrist_renderer is None
                            and loader.mission_id is not None)
            if not render_wrist and (software_camera is not None or args.camera_source == "software"):
                for _ in range(physics_hz // fps):
                    world.step(render=False)
                if args.gui:
                    world.render()
            else:
                world.step(render=True)

            if args.gui and world.is_stopped():
                status = "stopped"
                break
            positions = arm.get_joint_positions(arm_idxs)
            joint_velocities = arm.get_joint_velocities(arm_idxs)
            if positions is None or joint_velocities is None:
                status = "physics_unavailable"
                break
            rgba = camera.get_rgba() if camera is not None and camera_source != "software" else None
            rgb = None
            if rgba is not None and rgba.shape == (IMAGE_HEIGHT, IMAGE_WIDTH, 4):
                rgb = np.ascontiguousarray(rgba[:, :, :3], dtype=np.uint8)
                if rgb.max() > 0 and camera_source is None:
                    camera_source = "isaac"
                    print("CAMERA_SOURCE isaac", flush=True)
            if publish_camera and software_camera is None and (args.camera_source == "software"
                    or (args.camera_source == "auto" and frame >= fps and camera_source is None)):
                from track_camera import TrackCamera
                software_camera = TrackCamera(stage, (IMAGE_WIDTH, IMAGE_HEIGHT))
                camera_source = "software"
                print("CAMERA_SOURCE software", flush=True)
            if software_camera is not None:
                rgb = software_camera.rgb(*duck.get_world_pose())
            if rgb is not None and rgb.max() > 0:
                driver.publish_image(rgb)
                image_frames += 1
            arm_driver.publish_state(positions, joint_velocities, seconds)
            if args.mode == "teleop" and arm_driver.received_commands and frame % fps == 0:
                print(f"R4_FOLLOW t={seconds:.2f} | target_rad={[round(float(q), 3) for q in arm_driver.target]} | "
                      f"measured_rad={[round(float(q), 3) for q in positions]}", flush=True)
            pump()

            xyz, yaw = pose()
            cargo_xyz, cargo_ok = cargo_measurement(xyz, yaw)
            if grasp_probe:
                grasp_probe.sample(loader.phase, cargo_xyz)
            if (act and loader.mission_id is not None and loader.phase not in ("loaded", "failed")
                    and (stop_line is None or stop_line_hidden_at is not None)):
                wrist_rgb = None
                if render_wrist:
                    wrist_rgba = wrist_camera.get_rgba()
                    if wrist_rgba is not None and wrist_rgba.shape == (SHAPE[1], SHAPE[2], 4):
                        candidate = np.ascontiguousarray(wrist_rgba[:, :, :3], dtype=np.uint8)
                        if candidate.any():
                            wrist_rgb = candidate
                            wrist_source = "isaac"
                if wrist_renderer is None and (args.act_camera == "warp" or
                        (args.act_camera == "auto" and wrist_source is None and seconds - loader.started >= 0.5)):
                    from wrist_render import WristRenderer
                    wrist_renderer = WristRenderer(stage, wrist_camera_path, SHAPE[2], SHAPE[1])
                    wrist_source = "warp"
                    print("ACT_WRIST_SOURCE warp", flush=True)
                if wrist_renderer is not None:
                    wrist_rgb = wrist_renderer.rgb()
                if wrist_rgb is not None:
                    if wrist_frames == 0:
                        Image.fromarray(wrist_rgb).save(output / "camera-wrist-first.png")
                    camera_to_world = UsdGeom.XformCache().GetLocalToWorldTransform(wrist_optics.GetPrim())
                    x_cam, y_cam, z_cam = camera_to_world.GetInverse().Transform(Gf.Vec3d(*cargo_xyz))
                    focal_px = SHAPE[2] * wrist_optics.GetFocalLengthAttr().Get() / wrist_optics.GetHorizontalApertureAttr().Get()
                    near, far = wrist_optics.GetClippingRangeAttr().Get()
                    if (near <= -z_cam <= far and abs(x_cam) * focal_px < -z_cam * SHAPE[2] / 2
                            and abs(y_cam) * focal_px < -z_cam * SHAPE[1] / 2):
                        cube_in_wrist_frustum_frames += 1
                    elif first_cube_out_of_wrist_s is None:
                        first_cube_out_of_wrist_s = seconds
                        Image.fromarray(wrist_rgb).save(output / "camera-wrist-first-out-of-frame.png")
                    wrist_frames += 1
                if start_profile and frame_ready_at is None:
                    loader.phase = "act_framing"
                    if wrist_rgb is not None and framing_started_at is not None and seconds - framing_started_at >= 0.2:
                        view = camera_to_world.GetInverse()
                        bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
                        corners = []
                        for path in (CUBE, f"{BODY}/CargoTray"):
                            extent = bounds.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
                            corners.extend(view.Transform(Gf.Vec3d(*corner)) for corner in product(*zip(extent.GetMin(), extent.GetMax())))
                        if all(near <= -z <= far and abs(x) * focal_px < -z * (SHAPE[2] / 2 - 8)
                               and abs(y) * focal_px < -z * (SHAPE[1] / 2 - 8) for x, y, z in corners):
                            frame_ready_at = seconds
                            loader.started = seconds
                            Image.fromarray(wrist_rgb).save(output / "camera-wrist-act-start.png")
                            print("ACT_FRAME_READY", seconds, flush=True)
                    if frame_ready_at is None and seconds - loader.started >= 3.0:
                        loader.fail("Cube and cargo tray did not both fit inside the wrist image")
                if not start_profile or frame_ready_at is not None:
                    loader.observe(wrist_rgb, positions, cargo_ok)
                pump()
            if loader and loader.end_pending:
                loader.finish(cargo_ok)
                pump()
            if manager:
                manager.tick()
            if args.mode == "drive" and vision.docked_frames >= 8 and driver.color != "green":
                driver.color = "green"
                set_led("green")
            vision_state = ("r1_interface" if args.r1_first and r2_start_at is None else
                            vision.state if vision else "manual" if not loader else "arm_only")
            arm_state = loader.phase if loader else "idle"
            mission_state = manager.state if manager else "standalone"
            states = (vision_state, arm_state, mission_state, driver.color)
            if states != last_state:
                if args.mode == "arm" and not act and (last_state is None or last_state[1] != arm_state):
                    if arm_state in r3_steps and arm_state in route_by_phase:
                        ordinal, label = r3_steps[arm_state]
                        target_time, target_q = route_by_phase[arm_state]
                        print(f"R3_STEP {ordinal}/6 {label} | t={seconds:.2f} s | "
                              f"target_t={target_time:.2f} s | q_rad={np.round(target_q, 3).tolist()}", flush=True)
                    elif arm_state in ("loaded", "failed"):
                        print(f"R3_RESULT {arm_state.upper()} | t={seconds:.2f} s | cube_settled={cargo_ok}", flush=True)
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
            skew_frames = skew_frames + 1 if vision_state == "dock_skew_stop" else 0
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
            if lost_frames >= fps * 2:
                status = "line_lost_stop"
                break
            if skew_frames >= fps * 2:
                status = "dock_skew_stop"
                break
            if vision and not image_frames and frame >= 3 * fps - 1:
                status = "camera_unavailable"
                break
            if args.gui or args.mode in ("manual", "teleop"):
                time.sleep(max(0, start_wall + (frame + 1) / fps - time.monotonic()))

        if args.gui and not args.overview and app.is_running():
            for _ in range(round(args.hold * fps)):
                if not app.is_running():
                    break
                world.render()
                time.sleep(1 / fps)
    finally:
        if grasp_probe:
            grasp_probe.close()
        if act:
            act.close()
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
                       initial_cube_yaw_deg=args.cube_yaw,
                       grip_drive=args.grip_drive,
                       grip_drive_readback=grip_readback,
                       cube_mass_g=args.cube_mass_g,
                       empty_grasp_diagnostic=args.empty_grasp,
                       camera_source=camera_source,
                       received_vision_frames=vision.count if vision else None, dock_error_m_m_deg=dock_error,
                       dock_limits_m_m_deg=DOCK_LIMITS, dock_within_limits=dock_ok,
                       max_track_center_error_m=max_track_error, cargo_settled_inside_tray=cargo_ok,
                       led=driver.color, wall_seconds=time.monotonic() - start_wall, events=transitions)
        if loader or args.mode == "teleop":
            summary.update(arm_command_messages_received=arm_driver.received_commands,
                           arm_state_messages_published=arm_driver.published_states)
        if args.mode == "teleop":
            summary["r4_input"] = "synthetic" if args.r4_rehearsal else "external_ros"
        if act:
            summary.update(act_model=args.act_model, act_device=args.act_device, act_error=loader.error,
                           wrist_rgb_frames=wrist_frames, wrist_source=wrist_source,
                           act_wrist_focal_mm=wrist_optics.GetFocalLengthAttr().Get(),
                           act_initial_joint_rad=ready.tolist(),
                           act_start_profile=start_profile, act_frame_ready_at_s=frame_ready_at,
                           cube_in_wrist_frustum_frames=cube_in_wrist_frustum_frames,
                           first_cube_out_of_wrist_s=first_cube_out_of_wrist_s,
                           act_commands=loader.action_count, act_fps=fps,
                           stop_line_hidden_at_s=stop_line_hidden_at)
        if probe:
            summary.update(led_acknowledged=probe.led_results, received_camera=probe.received,
                           received_camera_frames=probe.frames)
        if args.r1_first:
            summary["r2_start_at_s"] = r2_start_at
        (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        print("RUN_RESULT", json.dumps(summary), flush=True)
        executor.shutdown()
        for node in (driver, arm_driver, vision, manager, loader, probe, rehearsal):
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
    parser.add_argument("mode", choices=("build", "view", "mission", "drive", "arm", "manual", "r1", "teleop"), nargs="?", default="mission")
    parser.add_argument("--start", choices=STARTS, default="A-01")
    parser.add_argument("--seconds", type=float, default=45.0)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--r1-first", action="store_true",
                        help="In drive mode, run the eight-second R1 demo before the R2 route")
    parser.add_argument("--wrist-view", action="store_true", help="Use the SO-101 wrist camera in the viewport")
    parser.add_argument("--camera-source", choices=("auto", "isaac", "software"), default="auto")
    parser.add_argument("--wait-for-play", action="store_true", help="Wait for Play before starting GUI control")
    parser.add_argument("--wait-for-leader", type=float, default=0,
                        help="Seconds to wait for the first R4 command before starting simulation")
    parser.add_argument("--r4-rehearsal", action="store_true",
                        help="Run a clearly labeled simulated leader input through the R4 ROS bridge")
    parser.add_argument("--hold", type=float, default=12.0)
    parser.add_argument("--graphics", choices=("d3d12", "vulkan"), default="d3d12")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--scene", type=Path, help="Override the scene to open or export during build")
    parser.add_argument("--plan", type=Path, help="Load an archived waypoint plan")
    parser.add_argument("--cube-yaw", type=float, default=0.0, help="Initial cube yaw in degrees for grasp trials")
    parser.add_argument("--grip-drive", choices=("stock", "firm", "strong", "firm-usd"), default="stock")
    parser.add_argument("--cube-mass-g", type=float, help="Optional cube mass override for grasp trials")
    parser.add_argument("--dock-visual-check", action="store_true", help="Stop without starting the mission when the stop stripe is visibly skewed")
    parser.add_argument("--grasp-probe", action="store_true")
    parser.add_argument("--empty-grasp", action="store_true", help="Diagnostic only: move cube aside and disable pick supports")
    parser.add_argument("--portable-root")
    parser.add_argument("--act-model", metavar="FOLDER", help="Use a named checkpoint folder under models/act")
    parser.add_argument("--list-act-models", action="store_true", help="List checkpoints without starting Isaac Sim")
    parser.add_argument("--act-python", type=Path, help="Python executable in an existing LeRobot environment")
    parser.add_argument("--act-device", choices=("cpu", "cuda"), default="cuda")
    parser.add_argument("--act-camera", choices=("auto", "isaac", "warp"), default="auto")
    parser.add_argument("--act-wrist-focal-mm", type=float, metavar="MM",
                        help="Override the wrist lens focal length for ACT runs")
    parser.add_argument("--act-timeout", type=float, default=20.0, help="Seconds allowed for ACT after loading starts (default: %(default)g)")
    parser.add_argument("--hide-stop-line-after-dock", action="store_true",
                        help="Hide the red stop line when the docked Duckiebot triggers ACT loading")
    args, kit_args = parser.parse_known_args()
    if args.r4_rehearsal and args.mode != "teleop":
        parser.error("--r4-rehearsal requires teleop")
    if not math.isfinite(args.wait_for_leader) or args.wait_for_leader < 0 or (args.wait_for_leader and args.mode != "teleop"):
        parser.error("--wait-for-leader requires teleop mode and a nonnegative finite duration")
    if args.r1_first and args.mode != "drive":
        parser.error("--r1-first requires drive")
    if args.cube_mass_g is not None and (not math.isfinite(args.cube_mass_g) or args.cube_mass_g <= 0):
        parser.error("--cube-mass-g must be positive and finite")
    if args.empty_grasp and (not args.grasp_probe or args.mode != "arm"):
        parser.error("--empty-grasp requires arm --grasp-probe")
    if args.grasp_probe and args.mode not in ("arm", "mission", "view"):
        parser.error("--grasp-probe requires arm, mission or view")
    from act_worker import checkpoint_folder

    if args.list_act_models:
        for folder in sorted(ACT_MODELS.iterdir()):
            if folder.is_dir():
                try:
                    checkpoint_folder(folder)
                except (OSError, ValueError, KeyError) as exc:
                    print(f"{folder.name}: {exc}")
                else:
                    print(folder.name)
        if not any(folder.is_dir() for folder in ACT_MODELS.iterdir()):
            print(f"No ACT models in {ACT_MODELS}")
        return
    args.act_path = None
    if args.act_wrist_focal_mm is not None:
        if not args.act_model or not math.isfinite(args.act_wrist_focal_mm) or args.act_wrist_focal_mm <= 0:
            parser.error("--act-wrist-focal-mm requires --act-model and a positive finite focal length")
    if args.hide_stop_line_after_dock and (not args.act_model or args.mode not in ("mission", "view")):
        parser.error("--hide-stop-line-after-dock requires mission or view with --act-model")
    if args.act_model:
        if args.mode not in ("arm", "mission", "view"):
            parser.error("--act-model requires arm, mission or view")
        model_dir = (ACT_MODELS / args.act_model).resolve()
        if model_dir.parent != ACT_MODELS.resolve() or Path(args.act_model).name != args.act_model:
            parser.error("--act-model must be a folder name inside models/act")
        if not math.isfinite(args.act_timeout) or args.act_timeout <= 0:
            parser.error("--act-timeout must be positive and finite")
        try:
            args.act_path = checkpoint_folder(model_dir)
        except (OSError, ValueError, KeyError) as exc:
            parser.error(str(exc))
    args.overview = args.mode == "view"
    if args.overview:
        args.mode = "mission"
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
