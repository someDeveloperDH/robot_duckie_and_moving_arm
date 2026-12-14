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
ACT_GRASP_USD = PROJECT / "Duckiebot_SO101_ACT_Grasp.usd"
STARTS = {"A-01": (0.00, 0.000, 0.0), "A-02": (0.05, 0.018, -5.0),
          "A-03": (0.12, -0.019, 6.0), "A-04": (0.00, 0.46, 0.0)}  # x, y and heading offsets
ACT_MODELS = PROJECT / "models" / "act"
ACT_CUBE_EDGE = 0.025
ACT_TUNED_DEFAULTS = {
    "act_demo_layout": True,
    "act_demo_camera": True,
    "act_demo_center_optics": True,
    "act_demo_cantilever": True,
    "act_demo_cube_edge": ACT_CUBE_EDGE,
    "act_demo_cube_mass_g": 2.5,
    "act_demo_pick_rise": 0.145,
    "act_demo_tray_rise": 0.075,
    "act_demo_pick_xy": (-0.042, -0.029),
    "act_demo_jaw_map": (0.022, -0.29),
    "act_wrist_focal_mm": 7.0,
    "act_temporal_ensemble": 0.01,
    "act_jaw_open_step_deg": 0.35,
    "act_joint_offset_deg": (0.16, 1.15, 7.45, -6.59, 0.14),
    "act_level_grip": True,
    "act_assisted_descent": True,
    "camera_source": "software",
    "act_camera": "warp",
    "hide_stop_line_after_dock": True,
}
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
                       WHEEL_NAMES, box, build_scene, line_y, surface, track_heading)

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

    improved_grasp = bool(args.act_path and not args.act_legacy_grasp)
    scene_path = ACT_GRASP_USD if improved_grasp else USD
    if not scene_path.is_file() or not context.open_stage(scene_path.as_posix()):
        raise RuntimeError(f"Scene missing or invalid: {scene_path}")
    stage = context.get_stage()
    wrist_camera_path = stage.GetRootLayer().customLayerData.get("so101WristCamera")
    enable_extension("isaacsim.ros2.bridge")
    app.update()
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from ros_nodes import ArmAct, ArmDriver, ArmWaypoints, DuckieDriver, MissionManager, VisionNode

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
        if args.act_demo_optics:
            # Rotation fitted to the recorded cube in episode 3. The camera mount stays fixed.
            axis = Gf.Vec3d(-0.03785, -0.00451, -0.18411)
            orientation = Gf.Rotation(axis.GetNormalized(), math.degrees(axis.GetLength()))
            wrist_optics.GetPrim().GetAttribute("xformOp:orient").Set(orientation.GetQuat())
    stop_line = UsdGeom.Imageable(stage.GetPrimAtPath(STOP_LINE)) if args.hide_stop_line_after_dock else None
    if args.hide_stop_line_after_dock and not stop_line:
        raise RuntimeError(f"Scene is missing the stop line at {STOP_LINE}")
    bot = stage.GetPrimAtPath(BOT)
    bot.GetAttribute("xformOp:translate").Set(Gf.Vec3d(start[0], start[1], 0.0))
    bot.GetAttribute("xformOp:rotateZ").Set(start[2])
    arm_path = stage.GetRootLayer().customLayerData["so101Articulation"]
    arm_root = stage.GetPrimAtPath(arm_path).GetParent()
    pick_position = np.asarray(plan["pick"], dtype=float)
    cube_edge = args.act_demo_cube_edge if args.act_demo_layout else ACT_CUBE_EDGE if args.act_path else CUBE_EDGE
    if args.act_path and not args.act_demo_layout:
        pick_position[2] += (cube_edge - CUBE_EDGE) / 2
        stage.GetPrimAtPath(f"{CUBE}/Geometry").GetAttribute("xformOp:scale").Set(Gf.Vec3f(cube_edge))
        if args.act_demo_slot:
            # Register the tray-to-slot offset to the tray-to-arm direction of this scene.
            pick_position[:2] = [DOCK_X - 0.040 + 0.088, 0.113]
            pedestal = stage.GetPrimAtPath("/World/LoadingStation/CubePedestal")
            translate = pedestal.GetAttribute("xformOp:translate")
            translate.Set(Gf.Vec3d(*pick_position[:2], translate.Get()[2]))
    if args.act_demo_layout:
        # Register episode 3's release point to the docked tray, with the pick on the clear side.
        demo_place = np.asarray([3.090, 0.108, 0.101])
        demo_pick = np.asarray([3.162, 0.096, 0.052])
        simulated_place = np.asarray([DOCK_X - 0.046, 0.012, 0.117])
        alignment = np.asarray([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        pick_position = simulated_place + alignment @ (demo_pick - demo_place)
        pick_position[1] += 0.030
        pick_position[2] += args.act_demo_pick_rise
        pick_position[:2] += args.act_demo_pick_xy
        base = simulated_place + alignment @ (np.asarray(plan["base"]) - demo_place)
        arm_root.GetAttribute("xformOp:translate:mount").Set(Gf.Vec3d(*base))
        arm_root.GetAttribute("xformOp:rotateZ:mount").Set(float(plan["base_yaw_deg"]) + 90.0)
        stand = stage.GetPrimAtPath("/World/LoadingStation/PickStand")
        stand.GetAttribute("visibility").Set("invisible")
        UsdPhysics.CollisionAPI(stand).GetCollisionEnabledAttr().Set(False)
        pedestal = stage.GetPrimAtPath("/World/LoadingStation/CubePedestal")
        if not pedestal:
            raise RuntimeError("The demonstration layout requires the improved grasp scene")
        height = pick_position[2] - cube_edge / 2
        pick_x, pick_y, _ = map(float, pick_position)
        if args.act_demo_cantilever:
            post_y = 0.15
            thickness = 0.008
            tip_height = 0.012
            ledge_top = height - tip_height
            pedestal.GetAttribute("xformOp:translate").Set(Gf.Vec3d(pick_x, pick_y, height - tip_height / 2))
            pedestal.GetAttribute("xformOp:scale").Set(Gf.Vec3f(0.010, 0.010, tip_height))
            post_material, _ = surface(stage, "ACTPedestalPost", (0.30, 0.36, 0.39))
            box(stage, "/World/LoadingStation/ACTPedestalLedge",
                (pick_x, (pick_y + post_y) / 2, ledge_top - thickness / 2),
                (0.016, abs(post_y - pick_y) + 0.016, thickness), post_material)
            box(stage, "/World/LoadingStation/ACTPedestalPost", (pick_x, post_y, (ledge_top - thickness) / 2),
                (0.016, 0.016, ledge_top - thickness), post_material)
        else:
            pedestal.GetAttribute("xformOp:translate").Set(Gf.Vec3d(pick_x, pick_y, height / 2))
            pedestal.GetAttribute("xformOp:scale").Set(Gf.Vec3f(0.016, 0.016, height))
        stage.GetPrimAtPath(f"{CUBE}/Geometry").GetAttribute("xformOp:scale").Set(Gf.Vec3f(cube_edge))
        if args.act_demo_tray_rise:
            tray = stage.GetPrimAtPath(f"{BODY}/CargoTray")
            tray.SetTypeName("Xform")
            UsdGeom.Xformable(tray).AddTranslateOp().Set(Gf.Vec3d(0, 0, args.act_demo_tray_rise))
            support, _ = surface(stage, "ACTTrayRiser", (0.55, 0.40, 0.18))
            box(stage, f"{BODY}/ACTTrayRiser", (-0.040, 0, 0.059 + args.act_demo_tray_rise / 2),
                (0.075, 0.075, args.act_demo_tray_rise), support)
        if args.act_demo_camera:
            wrist_color, _ = surface(stage, "DemoJawColor", (0.018, 0.24, 0.34))
            for link_name in ("gripper_link", "moving_jaw_so101_v1_link"):
                link = arm_root.GetChild(link_name)
                UsdShade.MaterialBindingAPI.Apply(link).Bind(wrist_color, UsdShade.Tokens.strongerThanDescendants)
                pad = link.GetChild("ContactPad")
                if pad:
                    UsdGeom.Imageable(pad).MakeInvisible()
    descent_joints = {}
    for prim in Usd.PrimRange(arm_root):
        if prim.IsA(UsdPhysics.RevoluteJoint):
            inertia = 0.0008 if prim.GetName() == "gripper" else 0.004
            PhysxSchema.PhysxJointAPI.Apply(prim).CreateArmatureAttr(inertia)
            if args.act_assisted_descent:
                joint = UsdPhysics.RevoluteJoint(prim)
                parents = joint.GetBody0Rel().GetTargets()
                if parents:
                    axis = ("X", "Y", "Z").index(joint.GetAxisAttr().Get())
                    joint_axis = Gf.Vec3d(*np.eye(3)[axis].tolist())
                    orientation = Gf.Rotation(Gf.Quatd(joint.GetLocalRot0Attr().Get()))
                    descent_joints[prim.GetName()] = (
                        stage.GetPrimAtPath(parents[0]), Gf.Vec3d(joint.GetLocalPos0Attr().Get()),
                        orientation.TransformDir(joint_axis),
                    )

    def assisted_arm_target(cache, tool_xyz, positions, delta):
        columns = []
        for name in plan["joints"][:5]:
            body, local_pivot, local_axis = descent_joints[name]
            body_to_world = cache.GetLocalToWorldTransform(body)
            axis = body_to_world.TransformDir(local_axis).GetNormalized()
            columns.append(list(Gf.Cross(axis, tool_xyz - body_to_world.Transform(local_pivot))))
        jacobian = np.asarray(columns).T
        step = jacobian.T @ np.linalg.solve(
            jacobian @ jacobian.T + 0.0004 * np.eye(3), np.clip(delta, -0.003, 0.003))
        return np.clip(positions[:5] + np.clip(step, -0.025, 0.025), act.limits[:5, 0], act.limits[:5, 1])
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
    if args.act_demo_cube_mass_g is not None:
        cube.set_mass(args.act_demo_cube_mass_g / 1000)
    if args.gui:
        if args.wrist_view or args.overview:
            from omni.kit.viewport.utility import get_active_viewport
            viewport = get_active_viewport()
            viewport.camera_path = wrist_camera_path if args.wrist_view else "/World/TrackOverview"
            print("SCENE_OPEN", scene_path, "camera", viewport.camera_path, flush=True)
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

    # Bind the articulations after Play, since Stop invalidates PhysX handles.
    world.reset()
    # The arm servos compensate their own link weight while the cargo remains fully dynamic.
    arm.disable_gravity()
    camera = None
    publish_camera = args.mode != "arm" or args.gui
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
    act = (ActClient(args.act_path, args.act_python or ACT_PYTHON, args.act_device, plan["limits_rad"],
                     output / "act-worker.log", chunk_steps=args.act_chunk_steps,
                     arm_step_deg=args.act_arm_step_deg,
                     temporal_ensemble=args.act_temporal_ensemble,
                     jaw_open_step_deg=args.act_jaw_open_step_deg) if args.act_path else None)
    start_profile = None
    if act and args.act_demo_layout:
        act.scale[-1], act.offset[-1] = args.act_demo_jaw_map
    if act and args.act_joint_offset_deg is not None:
        act.offset[:5] += np.deg2rad(args.act_joint_offset_deg)
    if act and (act.folder / "train_config.json").is_file():
        training = json.loads((act.folder / "train_config.json").read_text(encoding="utf-8"))
        profiles = json.loads((PROJECT / "act_start_profiles.json").read_text(encoding="utf-8"))
        source_dataset = training.get("dataset", {}).get("repo_id")
        profile_key = f"{source_dataset}:pregrasp" if args.act_pregrasp_start else source_dataset
        start_profile = profiles.get(profile_key)
    if args.act_pregrasp_start and not start_profile:
        raise ValueError("No recorded pregrasp pose exists for the selected model")
    ready = np.asarray(plan["waypoints"][0]["q_rad"])
    if start_profile:
        ready = np.asarray(start_profile["observation_state"]) * act.scale + act.offset
        if np.any(ready < act.limits[:, 0]) or np.any(ready > act.limits[:, 1]):
            raise ValueError("Recorded ACT start pose exceeds the simulated joint limits with the current mapping")
        if args.act_wrist_focal_mm is None:
            wrist_optics.GetFocalLengthAttr().Set(15.0 if args.act_demo_layout else 7.0)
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
    if improved_grasp:
        stiffness[arm_idxs[-1]], damping[arm_idxs[-1]] = 55.0, 0.45
        arm_control.set_max_efforts(np.asarray([1.5]), joint_indices=arm_idxs[-1:])
    arm_control.set_gains(stiffness, damping)
    applied_kp, applied_kd = arm_control.get_gains()
    grip_readback = [float(v[arm_idxs[-1]]) for v in (applied_kp, applied_kd, arm_control.get_max_efforts())]
    arm.set_joint_positions(ready, arm_idxs)
    arm.set_joint_velocities(np.zeros(len(ready)), arm_idxs)
    arm.apply_action(ArticulationAction(joint_positions=ready, joint_indices=arm_idxs))
    cube_yaw_deg = 103.0 if args.act_demo_layout else 45.0 if improved_grasp else 0.0
    cube_half_yaw = math.radians(cube_yaw_deg) / 2
    cube.set_world_pose(position=pick_position + [0.0, 0.0, 0.0004],
                        orientation=np.asarray([math.cos(cube_half_yaw), 0, 0, math.sin(cube_half_yaw)]))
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
    driver = DuckieDriver(set_led, automatic)
    arm_driver = ArmDriver(plan["joints"], plan["limits_rad"])
    vision = VisionNode() if automatic else None
    manager = MissionManager() if args.mode == "mission" else None
    loader = None
    if act:
        loader = ArmAct(plan["joints"], act, args.act_timeout, start_immediately=args.mode == "arm")
    elif args.mode in ("arm", "mission"):
        route = [(row["seconds"], row["phase"], np.asarray(row["q_rad"])) for row in plan["waypoints"]]
        loader = ArmWaypoints(plan["joints"], route, start_immediately=args.mode == "arm")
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
        inside = (abs(local_x + 0.040) <= 0.042 - cube_edge / 2
                  and abs(local_y) <= 0.045 - cube_edge / 2
                  and 0.050 <= cube_xyz[2] - xyz[2] - args.act_demo_tray_rise <= 0.109)
        still = np.linalg.norm(cube.get_linear_velocity()) < 0.018
        return list(map(float, cube_xyz)), bool(inside and still)

    snapshot_states = set()
    telemetry = []
    raw_act_actions = []
    transitions = []
    last_state = None
    image_frames = 0
    wrist_frames = 0
    next_wrist_sample = 0.0
    cube_in_wrist_frustum_frames = 0
    first_cube_out_of_wrist_s = None
    min_act_tool_distance_m = None
    act_cube_start_z = None
    act_cube_max_z = None
    act_pick_origin = None
    closest_act_tray_m = None
    tray_near_at_s = None
    grip_trigger_at_s = None
    grip_pose = None
    grip_tool_xyz = None
    stop_line_hidden_at = None
    framing_started_at = None
    frame_ready_at = None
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
            driver.seconds = seconds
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
                # Check framing from the original gripper-mounted camera pose.
                if args.act_demo_center_optics:
                    # Calibrate optical direction once, with the lens at its mounted position.
                    cache = UsdGeom.XformCache()
                    optics = wrist_optics.GetPrim()
                    inverse = cache.GetLocalToWorldTransform(optics.GetParent()).GetInverse()
                    cube_center = inverse.Transform(Gf.Vec3d(*map(float, cube.get_world_pose()[0])))
                    tray = stage.GetPrimAtPath(f"{BODY}/CargoTray/Base")
                    tray_center = inverse.Transform(cache.GetLocalToWorldTransform(tray).ExtractTranslation())
                    eye = optics.GetAttribute("xformOp:translate").Get()
                    target = 0.6 * cube_center + 0.4 * tray_center
                    up = Gf.Cross(cube_center - tray_center, target - eye)
                    rotation = Gf.Matrix4d(1).SetLookAt(eye, target, up).GetInverse().ExtractRotation()
                    optics.GetAttribute("xformOp:orient").Set(rotation.GetQuat())
                framing_started_at = seconds
                if args.act_demo_camera:
                    UsdGeom.Imageable(stage.GetPrimAtPath("/World/Track")).MakeInvisible()
            wheel_target = driver.wheel_targets()
            duck.apply_action(ArticulationAction(joint_velocities=wheel_target, joint_indices=wheel_idxs))
            arm.apply_action(ArticulationAction(joint_positions=arm_driver.target, joint_velocities=np.zeros(len(ready)),
                                                joint_indices=arm_idxs))
            render_wrist = (wrist_camera is not None and wrist_renderer is None
                            and loader.mission_id is not None)
            if not render_wrist and not args.gui and (software_camera is not None or args.camera_source == "software"):
                for _ in range(physics_hz // fps):
                    world.step(render=False)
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
            pump()

            xyz, yaw = pose()
            cargo_xyz, cargo_ok = cargo_measurement(xyz, yaw)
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
                if (wrist_renderer is None and (not args.act_demo_camera or framing_started_at is not None)
                        and (args.act_camera == "warp" or
                        (args.act_camera == "auto" and wrist_source is None and seconds - loader.started >= 0.5))):
                    from wrist_render import WristRenderer
                    wrist_renderer = WristRenderer(stage, wrist_camera_path, SHAPE[2], SHAPE[1],
                                                   demo_view=args.act_demo_camera)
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
                    gripper = wrist_optics.GetPrim().GetParent().GetParent().GetParent()
                    cache = UsdGeom.XformCache()
                    tool_xyz = cache.GetLocalToWorldTransform(gripper).Transform(Gf.Vec3d(*plan["tool_center"]))
                    gap = (tool_xyz - Gf.Vec3d(*map(float, cargo_xyz))).GetLength()
                    min_act_tool_distance_m = gap if min_act_tool_distance_m is None else min(min_act_tool_distance_m, gap)
                    if act_cube_start_z is None:
                        act_cube_start_z = float(cargo_xyz[2])
                        act_cube_max_z = act_cube_start_z
                        act_pick_origin = np.asarray(cargo_xyz, dtype=float)
                    act_cube_max_z = max(act_cube_max_z, float(cargo_xyz[2]))
                    tray_base = stage.GetPrimAtPath(f"{BODY}/CargoTray/Base")
                    tray_xyz = cache.GetLocalToWorldTransform(tray_base).ExtractTranslation()
                    tray_gap = math.hypot(cargo_xyz[0] - tray_xyz[0], cargo_xyz[1] - tray_xyz[1])
                    closest_act_tray_m = tray_gap if closest_act_tray_m is None else min(closest_act_tray_m, tray_gap)
                    travel = np.linalg.norm(cargo_xyz[:2] - act_pick_origin[:2])
                    if (tray_near_at_s is None and travel >= 0.035 and tray_gap <= 0.075
                            and tray_gap + 0.025 <= math.hypot(act_pick_origin[0] - tray_xyz[0],
                                                               act_pick_origin[1] - tray_xyz[1])):
                        tray_near_at_s = seconds
                        print("ACT_CUBE_NEAR_TRAY", seconds, flush=True)
                    jaw_target = None
                    hold_arm = None
                    if args.act_level_grip:
                        xy_error = math.hypot(tool_xyz[0] - cargo_xyz[0], tool_xyz[1] - cargo_xyz[1])
                        dz = tool_xyz[2] - cargo_xyz[2]
                        if grip_trigger_at_s is None and xy_error <= 0.012 and -0.005 <= dz <= 0.008:
                            grip_trigger_at_s = seconds
                            grip_pose = positions[:5].copy()
                            grip_tool_xyz = np.asarray(tool_xyz)
                            print("ACT_LEVEL_GRIP_CLOSE", seconds, flush=True)
                        if grip_trigger_at_s is None:
                            jaw_target = min(0.40, act.limits[-1, 1], positions[-1] + math.radians(2))
                            if args.act_assisted_descent and xy_error <= 0.05 and -0.010 <= dz <= 0.055:
                                delta = np.asarray(cargo_xyz) + [0, 0, 0.003] - np.asarray(tool_xyz)
                                hold_arm = assisted_arm_target(cache, tool_xyz, positions, delta)
                        elif seconds - grip_trigger_at_s < (0.68 if args.act_assisted_lift else 0.36):
                            jaw_target = max(act.limits[-1, 0], positions[-1] - math.radians(8))
                            hold_arm = grip_pose
                        elif args.act_assisted_lift and seconds - grip_trigger_at_s < 1.52:
                            jaw_target = max(act.limits[-1, 0], positions[-1] - math.radians(8))
                            delta = grip_tool_xyz + [0, 0, 0.030] - np.asarray(tool_xyz)
                            hold_arm = assisted_arm_target(cache, tool_xyz, positions, delta)
                    if args.act_record_wrist and wrist_rgb is not None and seconds >= next_wrist_sample:
                        snapshots = output / "wrist-sequence"
                        snapshots.mkdir(exist_ok=True)
                        Image.fromarray(wrist_rgb).save(snapshots / f"{seconds:06.2f}.png")
                        next_wrist_sample = seconds + 0.8
                    previous_action_count = loader.action_count
                    loader.observe(wrist_rgb, positions, cargo_ok, jaw_target=jaw_target, hold_arm=hold_arm)
                    if args.act_record_wrist and loader.action_count > previous_action_count:
                        raw_act_actions.append([seconds, *act.last_raw_action.tolist()])
                pump()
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
            if lost_frames >= fps * 2:
                status = "line_lost_stop"
                break
            if vision and not image_frames and frame >= 3 * fps - 1:
                status = "camera_unavailable"
                break
            if args.gui or args.mode == "manual":
                time.sleep(max(0, start_wall + (frame + 1) / fps - time.monotonic()))

        if args.gui and not args.overview and app.is_running():
            for _ in range(round(args.hold * fps)):
                if not app.is_running():
                    break
                world.render()
                time.sleep(1 / fps)
    finally:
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
        if raw_act_actions:
            with (output / "act-raw-actions.csv").open("w", newline="", encoding="utf-8") as file:
                writer = csv.writer(file)
                writer.writerow(["t_s", *plan["joints"]])
                writer.writerows(raw_act_actions)
        dock_ok = bool(dock_error and all(abs(err) <= limit for err, limit in zip(dock_error, DOCK_LIMITS)))
        summary = dict(mode=args.mode, test_id=args.start, initial_xy_yaw=start, status=status, rgb_frames=image_frames,
                       camera_source=camera_source,
                       received_vision_frames=vision.count if vision else None, dock_error_m_m_deg=dock_error,
                       dock_limits_m_m_deg=DOCK_LIMITS, dock_within_limits=dock_ok,
                       max_track_center_error_m=max_track_error, cargo_settled_inside_tray=cargo_ok,
                       led=driver.color, wall_seconds=time.monotonic() - start_wall, events=transitions)
        if act:
            summary.update(act_model=args.act_model, act_device=args.act_device, act_error=loader.error,
                           scene_file=scene_path.name, act_improved_grasp=improved_grasp,
                           initial_cube_yaw_deg=cube_yaw_deg, grip_drive_readback=grip_readback,
                           act_demo_layout=args.act_demo_layout, initial_pick_m=pick_position.tolist(),
                           act_tuned=args.act_tuned, cube_edge_m=cube_edge,
                           act_demo_camera=args.act_demo_camera,
                           act_demo_optics=args.act_demo_optics,
                           act_demo_center_optics=args.act_demo_center_optics,
                           act_demo_cantilever=args.act_demo_cantilever,
                           act_demo_pick_rise=args.act_demo_pick_rise, act_demo_tray_rise=args.act_demo_tray_rise,
                           act_demo_pick_xy=args.act_demo_pick_xy,
                           act_demo_cube_edge=cube_edge,
                           act_demo_cube_mass_g=args.act_demo_cube_mass_g, act_demo_jaw_map=args.act_demo_jaw_map,
                           act_chunk_steps=args.act_chunk_steps,
                           wrist_rgb_frames=wrist_frames, wrist_source=wrist_source,
                           act_wrist_focal_mm=wrist_optics.GetFocalLengthAttr().Get(),
                           act_initial_joint_rad=ready.tolist(),
                           act_start_profile=start_profile, act_frame_ready_at_s=frame_ready_at,
                           cube_in_wrist_frustum_frames=cube_in_wrist_frustum_frames,
                           first_cube_out_of_wrist_s=first_cube_out_of_wrist_s,
                           act_commands=loader.action_count, act_fps=fps, act_arm_step_deg=args.act_arm_step_deg,
                           act_temporal_ensemble=args.act_temporal_ensemble,
                           act_jaw_open_step_deg=args.act_jaw_open_step_deg,
                           act_joint_offset_deg=args.act_joint_offset_deg,
                           act_level_grip=args.act_level_grip, act_level_grip_at_s=grip_trigger_at_s,
                           act_assisted_descent=args.act_assisted_descent,
                           act_assisted_lift=args.act_assisted_lift,
                           closest_act_cube_to_tray_xy_m=closest_act_tray_m, act_cube_near_tray_at_s=tray_near_at_s,
                           min_act_tool_distance_m=min_act_tool_distance_m,
                           act_cube_rise_m=None if act_cube_start_z is None else act_cube_max_z - act_cube_start_z,
                           stop_line_hidden_at_s=stop_line_hidden_at)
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
    parser.add_argument("--act-model", metavar="FOLDER", help="Use a named checkpoint folder under models/act")
    parser.add_argument("--list-act-models", action="store_true", help="List checkpoints without starting Isaac Sim")
    parser.add_argument("--act-python", type=Path, help="Python executable in an existing LeRobot environment")
    parser.add_argument("--act-device", choices=("cpu", "cuda"), default="cuda")
    parser.add_argument("--act-camera", choices=("auto", "isaac", "warp"), default="auto")
    parser.add_argument("--act-legacy-grasp", action="store_true",
                        help="Use the original scene and gripper drive for ACT comparison")
    parser.add_argument("--act-demo-layout", action="store_true", help="Align the workcell to the recorded data2_20 demonstration")
    parser.add_argument("--act-demo-camera", action="store_true", help="Match demo wrist framing and jaw appearance")
    parser.add_argument("--act-demo-optics", action="store_true",
                        help="Use the episode 3 optical alignment inside the fixed wrist mount")
    parser.add_argument("--act-demo-center-optics", action="store_true",
                        help="Frame the initial cube and tray with a one-time optical rotation in the fixed mount")
    parser.add_argument("--act-demo-cantilever", action="store_true",
                        help="Support the elevated cube with a ledge whose post clears the Duckiebot")
    parser.add_argument("--act-pregrasp-start", action="store_true", help="Initialize the arm at a recorded pregrasp pose")
    parser.add_argument("--act-demo-pick-rise", type=float, default=0.0)
    parser.add_argument("--act-demo-pick-xy", type=float, nargs=2, default=(0.0, 0.0))
    parser.add_argument("--act-demo-slot", choices=("2",),
                        help="Use a numbered cube position from the ACT demonstration layout")
    parser.add_argument("--act-demo-tray-rise", type=float, default=0.0)
    parser.add_argument("--act-demo-cube-edge", type=float, default=0.022)
    parser.add_argument("--act-demo-cube-mass-g", type=float)
    parser.add_argument("--act-demo-jaw-map", type=float, nargs=2, default=(0.024, -0.36))
    parser.add_argument("--act-chunk-steps", type=int, default=100,
                        help="ACT commands per prediction at 25 Hz (default: %(default)s)")
    parser.add_argument("--act-arm-step-deg", type=float, default=2.0,
                        help="Maximum arm target change per ACT tick in degrees (default: %(default)s)")
    parser.add_argument("--act-temporal-ensemble", type=float,
                        help="Blend overlapping ACT predictions at every control tick")
    parser.add_argument("--act-jaw-open-step-deg", type=float,
                        help="Limit gripper opening per tick without slowing closure")
    parser.add_argument("--act-joint-offset-deg", nargs=5, type=float,
                        help="Experimental fixed calibration offsets for the five arm joints")
    parser.add_argument("--act-level-grip", action="store_true",
                        help="Experimentally hold the jaw open until aligned with the cube at grasp height")
    parser.add_argument("--act-assisted-descent", action="store_true",
                        help="Use a bounded final Cartesian descent only with --act-level-grip")
    parser.add_argument("--act-assisted-lift", action="store_true",
                        help="Briefly lift with a closed jaw after the experimental descent")
    parser.add_argument("--act-baseline", action="store_true",
                        help="Use the original workcell and ACT control settings with the 25 mm cube")
    parser.add_argument("--act-record-wrist", action="store_true", help="Save wrist frames periodically during ACT")
    parser.add_argument("--act-wrist-focal-mm", type=float, metavar="MM",
                        help="Override the wrist lens focal length for ACT runs")
    parser.add_argument("--act-timeout", type=float, default=20.0, help="Seconds allowed for ACT after loading starts (default: %(default)g)")
    parser.add_argument("--hide-stop-line-after-dock", action="store_true",
                        help="Hide the red stop line when the docked Duckiebot triggers ACT loading")
    args, kit_args = parser.parse_known_args()
    from act_worker import checkpoint_folder
    explicit = {value.split("=", 1)[0] for value in sys.argv[1:] if value.startswith("--")}
    comparison_flags = {"--" + name.replace("_", "-") for name in ACT_TUNED_DEFAULTS}
    comparison_flags -= {"--hide-stop-line-after-dock"}
    comparison_flags.update(("--act-chunk-steps", "--act-pregrasp-start", "--act-demo-optics",
                             "--act-assisted-lift", "--act-arm-step-deg"))
    args.act_tuned = False
    if (args.act_model == "pretrained_model" and args.mode in ("mission", "view")
            and not args.act_baseline and not args.act_legacy_grasp and not explicit & comparison_flags):
        config_path = ACT_MODELS / args.act_model / "train_config.json"
        if config_path.is_file():
            training_config = json.loads(config_path.read_text(encoding="utf-8"))
            args.act_tuned = training_config.get("dataset", {}).get("repo_id") == "local/data2_20"
        if args.act_tuned:
            for name, value in ACT_TUNED_DEFAULTS.items():
                setattr(args, name, value)

    if args.act_demo_slot:
        if not args.act_model or args.act_legacy_grasp or "--act-demo-pick-xy" in explicit:
            parser.error("--act-demo-slot requires the ACT grasp scene and selects its own cube position")
        if args.act_demo_layout:
            args.act_demo_pick_xy = (-0.049, 0.023)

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
    if args.act_chunk_steps < 1:
        parser.error("--act-chunk-steps must be positive")
    if not 0 < args.act_arm_step_deg <= 5:
        parser.error("--act-arm-step-deg must be in (0, 5]")
    if args.act_jaw_open_step_deg is not None and not 0 < args.act_jaw_open_step_deg <= 8:
        parser.error("--act-jaw-open-step-deg must be in (0, 8]")
    if args.act_joint_offset_deg is not None and any(not abs(value) <= 15 for value in args.act_joint_offset_deg):
        parser.error("--act-joint-offset-deg values must be in [-15, 15]")
    if args.act_assisted_descent and not args.act_level_grip:
        parser.error("--act-assisted-descent requires --act-level-grip")
    if args.act_assisted_lift and not args.act_assisted_descent:
        parser.error("--act-assisted-lift requires --act-assisted-descent")
    if args.act_temporal_ensemble is not None:
        if not math.isfinite(args.act_temporal_ensemble) or args.act_temporal_ensemble <= 0:
            parser.error("--act-temporal-ensemble must be finite and positive")
        args.act_chunk_steps = 1
    if args.act_demo_layout and (not args.act_model or args.act_legacy_grasp):
        parser.error("--act-demo-layout requires ACT with the improved grasp scene")
    if args.act_demo_camera and not args.act_demo_layout:
        parser.error("--act-demo-camera requires --act-demo-layout")
    if (args.act_demo_optics or args.act_demo_center_optics) and not args.act_demo_layout:
        parser.error("ACT demo optical calibration requires --act-demo-layout")
    if args.act_demo_cantilever and (not args.act_demo_layout or args.act_demo_pick_rise < 0.09):
        parser.error("--act-demo-cantilever requires --act-demo-layout and a pick rise of at least 0.09 m")
    if args.act_pregrasp_start and not args.act_demo_layout:
        parser.error("--act-pregrasp-start requires --act-demo-layout")
    for rise in (args.act_demo_pick_rise, args.act_demo_tray_rise):
        if not math.isfinite(rise) or rise < 0 or (rise and not args.act_demo_layout):
            parser.error("Demo platform adjustments require --act-demo-layout and a nonnegative finite height")
    if not .01 <= args.act_demo_cube_edge <= .045 or (args.act_demo_cube_edge != .022 and not args.act_demo_layout):
        parser.error("--act-demo-cube-edge requires --act-demo-layout and a cube size between 0.01 and 0.045 m")
    if any(not math.isfinite(x) or (x != 0 and not args.act_demo_layout) for x in args.act_demo_pick_xy):
        parser.error("--act-demo-pick-xy requires finite offsets and --act-demo-layout")
    if (not all(map(math.isfinite, args.act_demo_jaw_map)) or args.act_demo_jaw_map[0] <= 0
            or (tuple(args.act_demo_jaw_map) != (0.024, -0.36) and not args.act_demo_layout)):
        parser.error("Demo jaw mapping requires --act-demo-layout and a positive finite scale")
    if args.act_demo_cube_mass_g is not None and (not args.act_demo_layout
            or not math.isfinite(args.act_demo_cube_mass_g) or args.act_demo_cube_mass_g <= 0):
        parser.error("Demo cube mass requires --act-demo-layout and a positive finite mass")
    if args.act_legacy_grasp and not args.act_model:
        parser.error("--act-legacy-grasp requires --act-model")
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
