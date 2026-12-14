"""Generate the self-contained USD model, track and dock using the OpenUSD API."""

import math

from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade

WORLD = "/World"
STOP_LINE = f"{WORLD}/Track/StopLine"
BOT = f"{WORLD}/Duckiebot"
BODY = f"{BOT}/Chassis"
CAMERA = f"{BODY}/FrontCamera"
WHEEL_NAMES = ("left_wheel_joint", "right_wheel_joint")
RADIUS = 0.034
TRACK = 0.134
STOP_X = 3.21
DOCK_X = 2.98
DOCK_LIMITS = (0.045, 0.035, 6.0)  # x/y (m), yaw (deg)
LINE_WIDTH = 0.038
TRACK_START = 1.20
TRACK_FLAT = 2.40
TRACK_RISE = 0.46
TRACK_LEAD_IN = 0.12
DEFAULT_START = (TRACK_START, -TRACK_RISE, math.degrees(math.atan(2 * TRACK_RISE / (TRACK_FLAT - TRACK_START))))


def line_y(x):
    if x < TRACK_START:
        return -TRACK_RISE + 2 * TRACK_RISE * (x - TRACK_START) / (TRACK_FLAT - TRACK_START)
    t = min(1.0, (x - TRACK_START) / (TRACK_FLAT - TRACK_START))
    return -TRACK_RISE * (1.0 - t) ** 2


def track_heading(x):
    t = min(1.0, max(0.0, (x - TRACK_START) / (TRACK_FLAT - TRACK_START)))
    return math.atan(2 * TRACK_RISE * (1.0 - t) / (TRACK_FLAT - TRACK_START))


def surface(stage, name, color, glow=0.0):
    material = UsdShade.Material.Define(stage, f"/World/Looks/{name}")
    shader = UsdShade.Shader.Define(stage, f"{material.GetPath()}/Preview")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.82)
    shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color) * glow)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return material, shader


def friction(stage, name, static, dynamic, combine="average"):
    material = UsdShade.Material.Define(stage, f"/World/Looks/{name}")
    api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    api.CreateStaticFrictionAttr(static)
    api.CreateDynamicFrictionAttr(dynamic)
    api.CreateRestitutionAttr(0.0)
    PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr(combine)
    return material


def bind(prim, material, physics=None):
    binding = UsdShade.MaterialBindingAPI.Apply(prim)
    binding.Bind(material)
    if physics:
        binding.Bind(physics, UsdShade.Tokens.weakerThanDescendants, "physics")
        UsdPhysics.CollisionAPI.Apply(prim)


def box(stage, path, pos, size, material, physics=None):
    geom = UsdGeom.Cube.Define(stage, path)
    geom.CreateSizeAttr(1.0)
    geom.AddTranslateOp().Set(Gf.Vec3d(*pos))
    geom.AddScaleOp().Set(Gf.Vec3f(*size))
    bind(geom.GetPrim(), material, physics)


def rigid(stage, path, center, mass):
    xform = UsdGeom.Xform.Define(stage, path)
    xform.AddTranslateOp().Set(Gf.Vec3d(*center))
    prim = xform.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(mass)
    return prim


def make_camera(stage, path, position, rotation):
    camera = UsdGeom.Camera.Define(stage, path)
    camera.AddTranslateOp().Set(Gf.Vec3d(*position))
    camera.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(rotation.GetQuat())
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.015, 30.0))
    camera.CreateHorizontalApertureAttr(24.0)
    camera.CreateVerticalApertureAttr(13.5)
    camera.CreateFocalLengthAttr(19.0)
    return camera


def build_scene(stage):
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, WORLD).GetPrim())
    physics = UsdPhysics.Scene.Define(stage, f"{WORLD}/PhysicsScene")
    physics.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    physics.CreateGravityMagnitudeAttr(9.81)
    PhysxSchema.PhysxSceneAPI.Apply(physics.GetPrim()).CreateTimeStepsPerSecondAttr(120)

    asphalt, _ = surface(stage, "Floor", (0.68, 0.69, 0.65), 0.16)
    black, _ = surface(stage, "Tape", (0.008, 0.009, 0.010))
    red, _ = surface(stage, "StopRed", (0.76, 0.012, 0.018), 0.25)
    blue, _ = surface(stage, "ChassisBlue", (0.035, 0.26, 0.47))
    rubber, _ = surface(stage, "Rubber", (0.026, 0.032, 0.04))
    silver, _ = surface(stage, "Hub", (0.43, 0.51, 0.58))
    tray, _ = surface(stage, "Tray", (0.83, 0.57, 0.18))
    station, _ = surface(stage, "Station", (0.36, 0.58, 0.65), 0.08)
    led, _ = surface(stage, "StatusLED", (0.95, 0.025, 0.035), 0.9)
    floor_friction = friction(stage, "FloorPhysics", 0.9, 0.8)
    tire_friction = friction(stage, "TirePhysics", 1.15, 0.95)
    caster_friction = friction(stage, "CasterPhysics", 0.025, 0.018, "min")
    box(stage, f"{WORLD}/Floor", (2.24, -0.25, -0.035), (2.90, 1.45, 0.07), asphalt, floor_friction)

    points = []
    line_start = TRACK_START - TRACK_LEAD_IN
    line_end = STOP_X + 0.04
    segment_count = math.ceil((line_end - line_start) / 0.01)
    for index in range(segment_count + 1):
        x = line_start + (line_end - line_start) * index / segment_count
        y = line_y(x)
        angle = track_heading(x)
        dx, dy = -math.sin(angle) * LINE_WIDTH / 2, math.cos(angle) * LINE_WIDTH / 2
        points.extend([(x - dx, y - dy, 0.001), (x + dx, y + dy, 0.001)])
    line = UsdGeom.Mesh.Define(stage, f"{WORLD}/Track/BlackLine")
    line.CreatePointsAttr(points)
    line.CreateFaceVertexCountsAttr([4] * segment_count)
    line.CreateFaceVertexIndicesAttr([v for i in range(segment_count) for v in (2*i, 2*i+2, 2*i+3, 2*i+1)])
    line.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    bind(line.GetPrim(), black)
    box(stage, STOP_LINE, (STOP_X, 0, 0.0016), (0.036, 0.42, 0.001), red)
    # The dashed outline is a visual dock marker. The evaluation uses DOCK_LIMITS.
    for side in (-1, 1):
        for index in range(6):
            box(stage, f"{WORLD}/Track/DockSide_{side + 1}_{index}", (DOCK_X - 0.19 + 0.065 * index, side * 0.125, 0.0012),
                (0.042, 0.007, 0.001), station)
        for index in range(4):
            box(stage, f"{WORLD}/Track/DockEnd_{side + 1}_{index}", (DOCK_X - 0.03 + side * 0.185, -0.096 + 0.064 * index, 0.0012),
                (0.007, 0.038, 0.001), station)

    rig = UsdGeom.Xform.Define(stage, BOT)
    rig.AddTranslateOp().Set(Gf.Vec3d(*DEFAULT_START[:2], 0.0))
    rig.AddRotateZOp().Set(DEFAULT_START[2])
    chassis = rigid(stage, BODY, (0, 0, RADIUS + 0.001), 0.49)
    UsdPhysics.ArticulationRootAPI.Apply(chassis)
    articulation = PhysxSchema.PhysxArticulationAPI.Apply(chassis)
    articulation.CreateEnabledSelfCollisionsAttr(False)
    articulation.CreateSolverPositionIterationCountAttr(16)
    UsdPhysics.MassAPI(chassis).CreateCenterOfMassAttr(Gf.Vec3f(0.020, 0, 0.021))
    box(stage, f"{BODY}/Shell", (0.003, 0, 0.029), (0.178, 0.108, 0.045), blue, floor_friction)
    box(stage, f"{BODY}/Bumper", (0.090, 0, 0.018), (0.023, 0.116, 0.024), rubber)
    box(stage, f"{BODY}/CargoTray/Base", (-0.040, 0, 0.059), (0.096, 0.102, 0.009), tray, floor_friction)
    for side in (-1, 1):
        box(stage, f"{BODY}/CargoTray/Side_{side + 1}", (-0.040, side * 0.048, 0.071),
            (0.096, 0.006, 0.023), tray, floor_friction)
        box(stage, f"{BODY}/CargoTray/End_{side + 1}", (-0.040 + side * 0.045, 0, 0.071),
            (0.006, 0.09, 0.023), tray, floor_friction)
    box(stage, f"{BODY}/CameraMount", (0.075, 0, 0.090), (0.018, 0.020, 0.085), silver)
    box(stage, f"{BODY}/CameraHousing", (0.079, 0, 0.136), (0.028, 0.038, 0.022), rubber)
    # USD camera axes in world at 0° pitch: right=-Y, up=+Z, back=-X.
    forward_camera = (Gf.Rotation(Gf.Vec3d(1, 0, 0), 90) *
                      Gf.Rotation(Gf.Vec3d(0, 0, 1), -90) *
                      Gf.Rotation(Gf.Vec3d(0, 1, 0), 38))
    make_camera(stage, CAMERA, (0.100, 0, 0.137), forward_camera)
    box(stage, f"{BODY}/LEDPanel", (0.039, -0.046, 0.057), (0.042, 0.018, 0.007), rubber)
    box(stage, f"{BODY}/LED", (0.039, -0.049, 0.065), (0.025, 0.011, 0.009), led)

    caster = UsdGeom.Sphere.Define(stage, f"{BODY}/Caster")
    caster.CreateRadiusAttr(0.010)
    caster.AddTranslateOp().Set(Gf.Vec3d(0.075, 0, -RADIUS + 0.010))
    bind(caster.GetPrim(), silver, caster_friction)
    for name, sign, joint_name in zip(("LeftWheel", "RightWheel"), (1, -1), WHEEL_NAMES):
        y = sign * TRACK / 2
        wheel = rigid(stage, f"{BOT}/{name}", (0, y, RADIUS + 0.001), 0.052)
        tire = UsdGeom.Cylinder.Define(stage, f"{wheel.GetPath()}/Tire")
        tire.CreateAxisAttr(UsdGeom.Tokens.y)
        tire.CreateRadiusAttr(RADIUS)
        tire.CreateHeightAttr(0.017)
        bind(tire.GetPrim(), rubber, tire_friction)
        hub = UsdGeom.Cylinder.Define(stage, f"{wheel.GetPath()}/Hub")
        hub.CreateAxisAttr(UsdGeom.Tokens.y)
        hub.CreateRadiusAttr(0.020)
        hub.CreateHeightAttr(0.003)
        hub.AddTranslateOp().Set(Gf.Vec3d(0, sign * 0.009, 0))
        bind(hub.GetPrim(), silver)
        joint = UsdPhysics.RevoluteJoint.Define(stage, f"{BOT}/Joints/{joint_name}")
        joint.CreateBody0Rel().SetTargets([chassis.GetPath()])
        joint.CreateBody1Rel().SetTargets([wheel.GetPath()])
        joint.CreateAxisAttr(UsdPhysics.Tokens.y)
        joint.CreateLocalPos0Attr(Gf.Vec3f(0, y, 0))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0))
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(0.0)
        drive.CreateDampingAttr(0.027)
        drive.CreateMaxForceAttr(0.32)
        drive.CreateTargetVelocityAttr(0.0)

    lamp = UsdLux.DistantLight.Define(stage, f"{WORLD}/KeyLight")
    lamp.CreateIntensityAttr(1450)
    lamp.CreateAngleAttr(8.0)
    lamp.AddRotateXYZOp().Set(Gf.Vec3f(12, -28, -32))
    fill = UsdLux.DomeLight.Define(stage, f"{WORLD}/FillLight")
    fill.CreateIntensityAttr(320)
    make_camera(stage, f"{WORLD}/TrackOverview", (2.27, -0.23, 2.45), Gf.Rotation(Gf.Vec3d(0, 0, 1), 0))
