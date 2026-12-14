"""Import the official SO-101 and configure contact surfaces for a physical grasp."""

import json
from pathlib import Path

import omni.kit.commands
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

from scene import box, friction, make_camera, rigid, surface

PROJECT = Path(__file__).resolve().parent
CUBE = "/World/LoadingStation/Cube"
CUBE_EDGE = 0.022


def inline_arm_visuals(stage, arm):
    """Replace each CAD visual instance with concrete geometry under its moving link."""
    visuals = [link.GetChild("visuals") for link in arm.GetChildren()]
    paths = [prim.GetPath() for prim in visuals if prim and prim.HasAuthoredReferences()]
    if not paths:
        return
    for path in paths:
        stage.GetPrimAtPath(path).SetInstanceable(False)
    flattened = stage.Flatten(addSourceFileComment=False)
    layer = stage.GetRootLayer()
    for path in paths:
        if not Sdf.CopySpec(flattened, path, layer, path):
            raise RuntimeError(f"Could not inline SO-101 geometry at {path}")


def read_plan():
    return json.loads((PROJECT / "waypoints.json").read_text(encoding="utf-8"))


def add_wrist_camera(stage, gripper, tool_center):
    bracket, _ = surface(stage, "WristCameraPurple", (0.32, 0.075, 0.54))
    housing, _ = surface(stage, "WristCameraHousing", (0.045, 0.05, 0.062))
    glass, _ = surface(stage, "WristCameraGlass", (0.055, 0.11, 0.18))
    base = gripper.GetPath().AppendChild("WristCameraMount")
    UsdGeom.Xform.Define(stage, base)
    # The camera sits on the fixed gripper housing, outside the jaw sweep.
    box(stage, f"{base}/PurpleBracket", (-0.004, 0.027, -0.027), (0.031, 0.012, 0.028), bracket)
    eye = Gf.Vec3d(-0.004, 0.041, -0.049)
    target = Gf.Vec3d(tool_center[0], tool_center[1], tool_center[2] - 0.020)
    rotation = Gf.Matrix4d(1).SetLookAt(eye, target, Gf.Vec3d(0, 1, 0)).GetInverse().ExtractRotation()

    module = UsdGeom.Xform.Define(stage, base.AppendChild("CameraModule"))
    module.AddTranslateOp().Set(eye)
    module.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(rotation.GetQuat())
    box(stage, f"{module.GetPath()}/PurplePlate", (0, 0, 0.009), (0.027, 0.020, 0.004), bracket)
    box(stage, f"{module.GetPath()}/Housing", (0, 0, 0.005), (0.022, 0.016, 0.006), housing)
    lens = UsdGeom.Cylinder.Define(stage, module.GetPath().AppendChild("Lens"))
    lens.CreateRadiusAttr(0.0038)
    lens.CreateHeightAttr(0.0025)
    lens.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.0015))
    UsdShade.MaterialBindingAPI.Apply(lens.GetPrim()).Bind(glass)
    camera = make_camera(stage, module.GetPath().AppendChild("WristCamera"), (0, 0, 0), Gf.Rotation())
    camera.GetFocalLengthAttr().Set(14.5)
    camera.GetClippingRangeAttr().Set(Gf.Vec2f(0.004, 10.0))
    return camera.GetPath()


def add_arm(stage, plan):
    ok, config = omni.kit.commands.execute("URDFCreateImportConfig")
    if not ok:
        raise RuntimeError("Could not create URDF import configuration")
    config.fix_base = True
    config.merge_fixed_joints = True
    config.import_inertia_tensor = True
    config.create_physics_scene = False
    config.self_collision = False
    config.collision_from_visuals = False
    ok, arm_path = omni.kit.commands.execute(
        "URDFParseAndImportFile", urdf_path=(PROJECT / "so101/so101_new_calib.urdf").as_posix(),
        import_config=config,
    )
    if not ok or not arm_path:
        raise RuntimeError("SO-101 URDF import failed")
    arm = stage.GetPrimAtPath(arm_path)
    if not arm:
        raise RuntimeError(f"URDF importer returned an invalid prim {arm_path}")
    arm_xform = UsdGeom.Xformable(arm)
    arm_xform.ClearXformOpOrder()
    arm_xform.AddTranslateOp(opSuffix="mount").Set(Gf.Vec3d(*plan["base"]))
    arm_xform.AddRotateZOp(opSuffix="mount").Set(plan["base_yaw_deg"])
    subtree = list(Usd.PrimRange(arm))
    roots = [prim for prim in subtree if prim.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if len(roots) != 1:
        raise RuntimeError(f"Expected one SO-101 articulation, found {len(roots)}")
    physx = PhysxSchema.PhysxArticulationAPI.Apply(roots[0])
    physx.CreateEnabledSelfCollisionsAttr(False)
    physx.CreateSolverPositionIterationCountAttr(24)
    physx.CreateSolverVelocityIterationCountAttr(4)
    gripper = next(prim for prim in subtree if prim.GetName() == "gripper_link")
    camera_path = add_wrist_camera(stage, gripper, plan["tool_center"])

    pad_material, _ = surface(stage, "FingerPad", (0.12, 0.13, 0.15))
    cube_material, _ = surface(stage, "CubeRed", (0.84, 0.036, 0.035))
    support, _ = surface(stage, "PickStand", (0.30, 0.39, 0.45))
    grip = friction(stage, "GripPhysics", 3.0, 2.5, "max")
    stand = friction(stage, "StandPhysics", 0.55, 0.46)

    for prim in subtree:
        name = prim.GetName()
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            # Keep the detailed CAD purely visual. Contact uses the calibrated jaw pads.
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
        if prim.IsA(UsdPhysics.RevoluteJoint) and name in plan["joints"]:
            drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
            drive.CreateStiffnessAttr(0.7 if name == "gripper" else 4.5)
            drive.CreateDampingAttr(0.025 if name == "gripper" else 0.16)
            drive.CreateMaxForceAttr(0.45 if name == "gripper" else 3.5)
        if name in ("gripper_link", "moving_jaw_so101_v1_link"):
            # Replace the finger hulls with thin contact pads matching the inner jaw surfaces.
            # A convex hull of the fixed CAD part also fills the empty volume between fingers.
            if name == "gripper_link":
                pos, size = (-0.0286, 0.0, -0.077), (0.012, 0.015, 0.040)
            else:
                pos, size = (-0.00855, -0.05432, 0.0188), (0.012, 0.040, 0.015)
            pad_path = f"{prim.GetPath()}/ContactPad"
            box(stage, pad_path, pos, size, pad_material, grip)
            PhysxSchema.PhysxCollisionAPI.Apply(stage.GetPrimAtPath(pad_path)).CreateContactOffsetAttr(0.001)
    for prim in subtree:
        if prim.GetName() == "gripper_frame_link":
            stage.RemovePrim(prim.GetPath().AppendChild("visuals"))
            break
    inline_arm_visuals(stage, arm)
    # URDF collision geometry can live inside instances, which the earlier traversal skips.
    for link in arm.GetChildren():
        collisions = link.GetChild("collisions")
        if not collisions:
            continue
        while True:
            instances = [prim for prim in Usd.PrimRange(collisions) if prim.IsInstance()]
            if not instances:
                break
            for prim in instances:
                prim.SetInstanceable(False)
        for prim in Usd.PrimRange(collisions):
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)

    x, y, height = plan["base"]
    box(stage, "/World/LoadingStation/ArmMount", (x, y, height / 2), (0.08, 0.075, height), support, stand)
    x, y, z = plan["pick"]
    height = z - CUBE_EDGE / 2
    # Keep the cube height fixed while providing finger clearance around its support.
    pedestal_height = 0.026
    table_height = height - pedestal_height
    box(stage, "/World/LoadingStation/PickStand", (x + 0.067, y, table_height / 2),
        (0.215, 0.245, table_height), support, stand)
    box(stage, "/World/LoadingStation/CubePedestal", (x, y, table_height + pedestal_height / 2),
        (0.016, 0.016, pedestal_height), support, stand)
    cube = rigid(stage, CUBE, (x, y, z + 0.0004), 0.005)
    PhysxSchema.PhysxRigidBodyAPI.Apply(cube).CreateEnableCCDAttr(True)
    box(stage, f"{CUBE}/Geometry", (0, 0, 0), (CUBE_EDGE,) * 3, cube_material, grip)
    PhysxSchema.PhysxCollisionAPI.Apply(stage.GetPrimAtPath(f"{CUBE}/Geometry")).CreateContactOffsetAttr(0.001)
    stage.GetRootLayer().customLayerData = {
        "so101Articulation": str(roots[0].GetPath()),
        "so101WristCamera": str(camera_path),
    }
