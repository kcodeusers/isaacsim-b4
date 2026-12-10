"""Build the reusable parking AMR and its two-robot Isaac Sim demo."""
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

OUTPUT = Path(__file__).resolve().parent
AMR = "/ParkingRobot"
WORLD = "/World"
ORANGE = (1.0, 0.32, 0.035)
DARK = (0.055, 0.07, 0.085)
STEEL = (0.47, 0.55, 0.60)
RUBBER = (0.025, 0.028, 0.032)
CLAMPS = ("FL", "FR", "RL", "RR")
CLAMP_TARGET = 0.14


def stage_for(path):
    stage = Usd.Stage.CreateInMemory()
    root = UsdGeom.Xform.Define(stage, path).GetPrim()
    stage.SetDefaultPrim(root)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1)
    return stage


def translate(geom, xyz):
    geom.AddTranslateOp().Set(Gf.Vec3d(*xyz))


def shape(geom, xyz, color, collision, material):
    translate(geom, xyz)
    geom.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if collision:
        UsdPhysics.CollisionAPI.Apply(geom.GetPrim())
    if material is not None:
        UsdShade.MaterialBindingAPI.Apply(geom.GetPrim()).Bind(
            material, materialPurpose="physics"
        )


def box(stage, path, xyz, size, color, collision=True, material=None):
    geom = UsdGeom.Cube.Define(stage, path)
    geom.CreateSizeAttr(1)
    shape(geom, xyz, color, collision, material)
    geom.AddScaleOp().Set(Gf.Vec3f(*size))


def cylinder(stage, path, xyz, radius, width, color, axis="Y",
             collision=True, material=None):
    geom = UsdGeom.Cylinder.Define(stage, path)
    geom.CreateAxisAttr(axis)
    geom.CreateRadiusAttr(radius)
    geom.CreateHeightAttr(width)
    shape(geom, xyz, color, collision, material)


def body(stage, path, xyz, kg):
    geom = UsdGeom.Xform.Define(stage, path)
    translate(geom, xyz)
    prim = geom.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(kg)
    return prim


def surface(stage, path, static, dynamic):
    material = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    api.CreateStaticFrictionAttr(static)
    api.CreateDynamicFrictionAttr(dynamic)
    api.CreateRestitutionAttr(0)
    return material


def connect(joint, chassis, link, anchor, reverse=False):
    joint.CreateBody0Rel().SetTargets([chassis])
    joint.CreateBody1Rel().SetTargets([link])
    joint.CreateLocalPos0Attr(Gf.Vec3f(*anchor))
    joint.CreateCollisionEnabledAttr(False)
    if reverse:
        # Rotate both joint frames so positive X travel always closes the clamp.
        frame = Gf.Quatf(0, 0, 0, 1)
        joint.CreateLocalRot0Attr(frame)
        joint.CreateLocalRot1Attr(frame)


def drive(joint, axis, stiffness, damping, force):
    api = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), axis)
    api.CreateTypeAttr("force")
    api.CreateStiffnessAttr(stiffness)
    api.CreateDampingAttr(damping)
    api.CreateMaxForceAttr(force)
    return api


def build_robot():
    stage = stage_for(AMR)
    grippy = surface(stage, AMR + "/Materials/Wheel", 0.95, 0.8)
    smooth = surface(stage, AMR + "/Materials/Roller", 0.18, 0.13)
    glide = surface(stage, AMR + "/Materials/Skid", 0.04, 0.03)
    chassis = AMR + "/chassis"
    prim = body(stage, chassis, (0, 0, 0), 110)
    UsdPhysics.ArticulationRootAPI.Apply(prim)
    prim.AddAppliedSchema("PhysxArticulationAPI")
    for name, value_type, value in (
        ("enabledSelfCollisions", Sdf.ValueTypeNames.Bool, False),
        ("solverPositionIterationCount", Sdf.ValueTypeNames.Int, 32),
        ("solverVelocityIterationCount", Sdf.ValueTypeNames.Int, 4),
    ):
        prim.CreateAttribute("physxArticulation:" + name, value_type, custom=False).Set(value)
    box(stage, chassis + "/Frame", (0, 0, 0.057), (0.74, 0.96, 0.070), DARK)
    box(stage, chassis + "/UpperCover", (0, 0, 0.0965), (0.65, 0.88, 0.007), ORANGE)
    box(stage, chassis + "/ServicePanel", (0, 0, 0.1002), (0.37, 0.39, 0.0004), DARK, False)
    for side in (-1, 1):
        label = "L" if side == 1 else "R"
        anchor = (0, side * 0.511, 0.042)
        wheel = AMR + "/wheel_" + label
        body(stage, wheel, anchor, 3.5)
        cylinder(stage, wheel + "/Tread", (0, 0, 0), 0.042, 0.053, RUBBER, material=grippy)
        cylinder(stage, wheel + "/Hub", (0, side * 0.028, 0), 0.026, 0.004, STEEL, collision=False)
        joint = UsdPhysics.RevoluteJoint.Define(stage, AMR + "/Joints/drive_" + label)
        joint.CreateAxisAttr("Y")
        connect(joint, chassis, wheel, anchor)
        drive(joint, "angular", 0, 0.5, 28).CreateTargetVelocityAttr(0)
        for longitudinal in (-1, 1):
            corner = ("F" if longitudinal == 1 else "R") + label
            geom = UsdGeom.Sphere.Define(stage, chassis + "/Skid_" + corner)
            geom.CreateRadiusAttr(0.022)
            shape(geom, (longitudinal * 0.30, side * 0.39, 0.0225), DARK, True, glide)

            arm = AMR + "/clamp_arm_" + corner
            anchor = (longitudinal * 0.24, side * 0.48, 0.039)
            body(stage, arm, anchor, 5)
            box(stage, arm + "/Beam", (0, side * 0.09, 0), (0.075, 0.20, 0.047), ORANGE)
            joint = UsdPhysics.PrismaticJoint.Define(stage, AMR + "/Joints/clamp_" + corner)
            joint.CreateAxisAttr("X")
            joint.CreateLowerLimitAttr(0)
            joint.CreateUpperLimitAttr(CLAMP_TARGET)
            connect(joint, chassis, arm, anchor, reverse=longitudinal == 1)
            drive(joint, "linear", 150_000, 4_000, 5_000).CreateTargetPositionAttr(0)

            roller = AMR + "/roller_" + corner
            offset = (0, side * 0.300, 0)
            roller_anchor = (anchor[0], anchor[1] + offset[1], anchor[2])
            body(stage, roller, roller_anchor, 2.5)
            cylinder(stage, roller + "/Drum", (0, 0, 0), 0.033, 0.23, STEEL, material=smooth)
            joint = UsdPhysics.RevoluteJoint.Define(stage, AMR + "/Joints/roller_" + corner)
            joint.CreateAxisAttr("Y")
            connect(joint, arm, roller, offset)

    for name, direction in (("Front", 1), ("Rear", -1)):
        xyz = (direction * 0.387, 0, 0.068)
        cylinder(stage, chassis + "/SensorHousing_" + name, xyz, 0.017, 0.025, DARK,
                 axis="Z", collision=False)
        lidar = stage.DefinePrim(chassis + "/Lidar_" + name, "Lidar")
        transform = UsdGeom.Xformable(lidar)
        translate(transform, xyz)
        transform.AddRotateZOp().Set(0 if direction == 1 else 180)
        for attr, value in {
            "horizontalFov": 120, "horizontalResolution": 1, "verticalFov": 4,
            "verticalResolution": 4, "minRange": 0.25, "maxRange": 10, "rotationRate": 0,
        }.items():
            lidar.CreateAttribute(attr, Sdf.ValueTypeNames.Float, custom=False).Set(value)
        lidar.CreateAttribute("highLod", Sdf.ValueTypeNames.Bool, custom=False).Set(False)
    stage.GetRootLayer().Export(str(OUTPUT / "parking_robot.usda"))


def build_demo():
    stage = stage_for(WORLD)
    destination = OUTPUT / "parking_robot_demo.usda"
    stage.GetRootLayer().Export(str(destination))
    stage = Usd.Stage.Open(str(destination))
    scene = UsdPhysics.Scene.Define(stage, WORLD + "/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    scene.GetPrim().AddAppliedSchema("PhysxSceneAPI")
    scene.GetPrim().CreateAttribute("physxScene:broadphaseType", Sdf.ValueTypeNames.Token,
                                   custom=False).Set("MBP")
    scene.GetPrim().CreateAttribute("physxScene:enableGPUDynamics", Sdf.ValueTypeNames.Bool,
                                   custom=False).Set(False)
    scene.GetPrim().CreateAttribute("physxScene:timeStepsPerSecond", Sdf.ValueTypeNames.UInt,
                                   custom=False).Set(120)
    road = surface(stage, WORLD + "/Materials/Asphalt", 0.85, 0.75)
    rubber = surface(stage, WORLD + "/Materials/Tire", 0.95, 0.85)
    box(stage, WORLD + "/Ground", (0, 0, -0.08), (14, 10, 0.16), (0.20, 0.23, 0.27), material=road)
    car = WORLD + "/TestVehicle"
    body(stage, car, (0, 0, 0.31), 1100)
    blue = (0.09, 0.29, 0.52)
    box(stage, car + "/Underbody", (0, 0, -0.122), (3.65, 1.31, 0.112), DARK)
    box(stage, car + "/Body", (0, 0, 0.25), (4.13, 1.42, 0.43), blue)
    box(stage, car + "/Cabin", (-0.19, 0, 0.65), (1.92, 1.26, 0.37), (0.14, 0.20, 0.28))
    for tag, x in (("front", 1.36), ("rear", -1.36)):
        path = WORLD + "/robot_" + tag
        asset = UsdGeom.Xform.Define(stage, path)
        translate(asset, (x, 0, 0))
        asset.GetPrim().GetReferences().AddReference("./parking_robot.usda")
        for corner in CLAMPS:
            prim = stage.OverridePrim(path + "/Joints/clamp_" + corner)
            UsdPhysics.DriveAPI(prim, "linear").CreateTargetPositionAttr(CLAMP_TARGET)
        for label, y in (("L", 0.78), ("R", -0.78)):
            cylinder(stage, car + "/Tire_" + tag + label, (x, y, 0), 0.31, 0.205, RUBBER, material=rubber)
            cylinder(stage, car + "/Rim_" + tag + label, (x, y * 1.134, 0), 0.19, 0.014, STEEL, collision=False)
    UsdLux.DomeLight.Define(stage, WORLD + "/Ambient").CreateIntensityAttr(450)
    light = UsdLux.DistantLight.Define(stage, WORLD + "/Sun")
    light.CreateIntensityAttr(1600)
    light.AddRotateXYZOp().Set(Gf.Vec3f(25, -33, -35))
    stage.GetRootLayer().Save()


if __name__ == "__main__":
    build_robot()
    build_demo()
