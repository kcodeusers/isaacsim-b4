from math import radians, sin, cos
from statistics import median
from pathlib import Path
from tempfile import TemporaryDirectory

import omni.kit.commands
import omni.kit.app
import omni.physx
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, UsdUtils

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent

def build(export_dir):
    imported = str(Path(export_dir) / "carrier.usd")
    ok, config = omni.kit.commands.execute("URDFCreateImportConfig")
    if not ok:
        raise RuntimeError("Could not create the URDF importer configuration.")
    config.fix_base = False
    config.merge_fixed_joints = True
    config.self_collision = False
    config.import_inertia_tensor = True
    config.collision_from_visuals = False
    ok, prim_path = omni.kit.commands.execute(
        "URDFParseAndImportFile", urdf_path=str(HERE / "four_tire_parking_carrier.urdf"),
        import_config=config, dest_path=imported,
    )
    if not ok or not prim_path:
        raise RuntimeError("Could not import the parking carrier.")
    stage = Usd.Stage.Open(str(PROJECT / "parking_robot" / "parking_robot_demo.usda"))
    stage.SetEditTarget(stage.GetSessionLayer())
    for tag in ("front", "rear"):
        stage.GetPrimAtPath("/World/robot_" + tag).SetActive(False)
    root = UsdGeom.Xform.Define(stage, "/World/Carrier").GetPrim()
    root.GetReferences().AddReference(imported, prim_path)
    root.GetAttribute("xformOp:translate").Set(Gf.Vec3d(-3.1,0,0))
    drives = {}
    traction = []
    scan = omni.physx.get_physx_scene_query_interface()
    physx = omni.physx.get_physx_interface()
    for prim in Usd.PrimRange(root):
        if prim.GetName().startswith("drive_"):
            drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
            drive.CreateStiffnessAttr(0)
            drive.CreateDampingAttr(.5)
            drive.CreateMaxForceAttr(45)
            traction.append(drive.CreateTargetVelocityAttr(360))
    for prim in Usd.PrimRange(root):
        if prim.IsA(UsdPhysics.PrismaticJoint):
            drive = UsdPhysics.DriveAPI.Apply(prim, "linear")
            drive.CreateTypeAttr("force")
            drive.CreateStiffnessAttr(150000)
            drive.CreateDampingAttr(4000)
            drive.CreateMaxForceAttr(6000 if prim.GetName().startswith("deploy_") else 5000)
            drive.CreateTargetPositionAttr(0)
            drives[prim.GetName()] = drive.GetTargetPositionAttr()
        if prim.GetName().startswith("spin_") and prim.HasAPI(UsdPhysics.DriveAPI, "angular"):
            prim.RemoveAPI(UsdPhysics.DriveAPI, "angular")
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            prim.AddAppliedSchema("PhysxArticulationAPI")
            prim.CreateAttribute("physxArticulation:solverPositionIterationCount", Sdf.ValueTypeNames.Int, custom=False).Set(32)
    simulation = omni.physx.get_physx_simulation_interface()
    assert simulation.attach_stage(UsdUtils.StageCache.Get().Insert(stage).ToLongInt())
    rigid_paths = [prim.GetPath() for prim in stage.Traverse()
                   if prim.HasAPI(UsdPhysics.RigidBodyAPI)]
    replay = Usd.Stage.Open(stage.Flatten())
    replay.SetTimeCodesPerSecond(30)
    replay.SetFramesPerSecond(30)
    replay.SetStartTimeCode(0)
    replay.RemovePrim("/World/PhysicsScene")
    for tag in ("front", "rear"):
        replay.RemovePrim("/World/robot_" + tag)
    for prim in replay.Traverse():
        if prim.IsA(UsdPhysics.Joint):
            UsdPhysics.Joint(prim).CreateJointEnabledAttr(False)
    replay_ops = {}
    for path in rigid_paths:
        prim = replay.GetPrimAtPath(path)
        UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(False)
        transform = UsdGeom.Xformable(prim)
        transform.ClearXformOpOrder()
        transform.SetResetXformStack(True)
        replay_ops[path] = (transform.AddTranslateOp(opSuffix="replay"),
                            transform.AddOrientOp(opSuffix="replay"))

    def record(step):
        frame = step / 8
        for path, (translate, orient) in replay_ops.items():
            pose = physx.get_rigidbody_transformation(str(path))
            if not pose["ret_val"]:
                raise RuntimeError(f"Missing rigid body pose for {path}")
            translate.Set(Gf.Vec3d(*pose["position"]), frame)
            x, y, z, w = pose["rotation"]
            orient.Set(Gf.Quatf(w, x, y, z), frame)

    def show_scan_ray(name, origin, endpoint, step):
        curve = UsdGeom.BasisCurves.Define(replay, "/World/ScanResults/" + name)
        curve.CreateTypeAttr("linear")
        curve.CreateCurveVertexCountsAttr([2])
        curve.CreatePointsAttr([Gf.Vec3f(*origin), Gf.Vec3f(*endpoint)])
        curve.CreateWidthsAttr([0.012])
        curve.CreateDisplayColorAttr([Gf.Vec3f(0.03, 0.95, 0.49)])
        visibility = curve.CreateVisibilityAttr()
        visibility.Set("invisible", 0)
        visibility.Set("inherited", step / 8)
        visibility.Set("invisible", (step + 160) / 8)

    def detect(step):
        base = physx.get_rigidbody_transformation("/World/Carrier/base_link")
        bx, by, bz = base["position"]
        estimates = {}
        for longitudinal, end in ((1, "front"), (-1, "rear")):
            for lateral, side in ((1, "left"), (-1, "right")):
                origin = (bx + longitudinal*.76, by, bz+.105)
                points = []
                for angle in range(1, 70):
                    theta = radians(angle)
                    ray = (longitudinal*sin(theta), lateral*cos(theta), 0)
                    hit = scan.raycast_closest(origin, ray, 1.5)
                    if hit.get("hit") and lateral * hit["normal"][1] < -.95:
                        points.append(hit["position"])
                assert len(points) >= 5, (end, side, origin, points)
                x = (min(p[0] for p in points) + max(p[0] for p in points)) / 2 - bx
                y = median(p[1] for p in points) - by
                estimates[end, side] = x, y
                for index, point in enumerate(points[::5]):
                    show_scan_ray(f"{end}_{side}_{index}", origin, point, step)
        print("DETECTED", estimates, flush=True)
        return estimates

    stopped = None
    targets = {}
    for i in range(4400):
        simulation.simulate(1/120, i/120)
        simulation.fetch_results()
        if i % 8 == 0:
            record(i)
        base = physx.get_rigidbody_transformation("/World/Carrier/base_link")
        if stopped is None and base["position"][0] >= -.025:
            stopped = i
            for attr in traction:
                attr.Set(0)
            print("STOP", i, base, flush=True)
        if stopped is None:
            continue
        elapsed = i - stopped
        if elapsed == 90:
            estimates = detect(i)
            for end in ("front", "rear"):
                axle = median(abs(estimates[end, side][0]) for side in ("left", "right"))
                targets["extend_" + end] = min(1., max(0., axle-.56))
                for side in ("left", "right"):
                    targets[f"deploy_{end}_{side}"] = min(.46, max(0., abs(estimates[end,side][1])+.1025-.39))
            print("TARGETS", targets, flush=True)
        if 90 < elapsed <= 690:
            alpha_extend = min((elapsed-90)/330, 1)
            alpha_deploy = max(0, min((elapsed-420)/270, 1))
            for name, target in targets.items():
                drives[name].Set(target * (alpha_extend if name.startswith("extend_") else alpha_deploy))
        if 750 < elapsed <= 930:
            for name, attr in drives.items():
                if name.startswith("clamp_"):
                    attr.Set((elapsed-750)*.19/180)
        if elapsed == 1170:
            break
    vehicle = physx.get_rigidbody_transformation("/World/TestVehicle")
    print("PARKING_LIFT", i, vehicle, flush=True)
    z = vehicle["position"][2]
    assert .35 < z < .38, z
    record(i)
    simulation.detach_stage()
    replay.SetEndTimeCode(i / 8)
    cameras = {
        "Approach": ((-6.55, -5.65, 2.30), (-1.05, 0, 0.32)),
        "TireContact": ((-0.48, -5.85, 0.45), (-0.48, 0, 0.37)),
    }
    for name, (eye, target) in cameras.items():
        camera = UsdGeom.Camera.Define(replay, "/World/" + name)
        view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
        camera.AddTransformOp().Set(view.GetInverse())
        camera.CreateFocalLengthAttr(28)
    eye, target = cameras["Approach"]
    replay.GetRootLayer().customLayerData = {"cameraSettings": {
        "boundCamera": "/OmniverseKit_Persp",
        "Perspective": {"position": Gf.Vec3d(*eye), "target": Gf.Vec3d(*target)},
    }}
    # Replace the importer materials with self-contained USD Preview Surface colors.
    for material_prim in replay.GetPrimAtPath("/World/Carrier/Looks").GetChildren():
        material = UsdShade.Material(material_prim)
        shader_path = material_prim.GetPath().AppendChild("Shader")
        source = UsdShade.Shader.Get(replay, shader_path)
        color = source.GetInput("diffuse_color_constant").Get()
        material_prim.RemoveProperty("outputs:mdl:surface")
        replay.RemovePrim(shader_path)
        shader = UsdShade.Shader.Define(replay, shader_path)
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(color)
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.53)
        surface = shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
        material.CreateSurfaceOutput().ConnectToSource(surface)
    output = HERE / "parking_sequence.usd"
    if not replay.GetRootLayer().Export(str(output)):
        raise RuntimeError(f"Could not save {output}")

try:
    with TemporaryDirectory(prefix="parking-replay-") as work:
        build(work)
finally:
    omni.kit.app.get_app().post_quit()
