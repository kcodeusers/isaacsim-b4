"""Isaac Sim 5.1 standalone, PC A of the M0609 color sorting exercise."""

import argparse
import math
from pathlib import Path
import random
import traceback

from isaacsim import SimulationApp

ROBOT_PATH = "/World/m0609_rg2_d455"
ARM_JOINTS = [f"joint_{number}" for number in range(1, 7)]
# L7의 관절 자세를 사용하고 1번 관절로 집기·놓기 방향을 바꾼다.
HOME = (0, 0, 90, 0, 90, 0)
ABOVE = (0, 12, 83, 0, 85, 0)
PICK = (0, 18, 101, 0, 61, 0)
CUBE_SIZE = 0.0515
RADIUS = 0.45
# 손목 카메라가 정면을 보는 관측 자세에서 화면 중앙에 들어오는 집기 범위.
PICK_SWEEP_DEG = 6.0
COLORS = {1: (0.02, 0.10, 0.95), 2: (0.02, 0.85, 0.05)}
# 색상 ID → (구역 이름, 표시 이름, 로봇 정면 기준 각도)
PLACE_ZONES = {1: ("Blue", "파랑", -45), 2: ("Green", "초록", 45)}
ZONE_SIZE = 0.16


def xy(angle):
    radians = math.radians(angle)
    return RADIUS * math.cos(radians), RADIUS * math.sin(radians)


def rotate(pose, angle):
    return (angle, *pose[1:])


def main():
    project = Path(__file__).resolve().parents[1]
    default_scene = project / "M0609" / "scenes" / "pick_place_color.usda"

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=default_scene)
    parser.add_argument("--color-topic", default="/color_id")
    parser.add_argument("--color-type", default="Int32",
                        choices=("Int8", "UInt8", "Int16", "UInt16", "Int32", "UInt32"))
    parser.add_argument("--seed", type=int)
    parser.add_argument("--cycles", type=int, help="완료할 분류 횟수 (생략하면 계속 반복)")
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args()
    if args.cycles is not None and args.cycles < 1:
        parser.error("--cycles는 1 이상이어야 합니다.")
    if not args.scene.is_file():
        parser.error(f"USD 씬을 찾을 수 없습니다: {args.scene}")
    app = SimulationApp({"headless": args.headless, "disable_viewport_updates": False})
    try:
        run(app, args)
    except KeyboardInterrupt:
        pass
    except Exception:
        traceback.print_exc()
        return 1
    finally:
        app.close()


def run(app, args):
    import numpy as np
    import omni.kit.app
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.api.objects import DynamicCuboid, VisualCuboid
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.core.utils.viewports import set_active_viewport_camera, set_camera_view
    from isaacsim.robot.manipulators.grippers import ParallelGripper
    from isaacsim.robot.manipulators.manipulators import SingleManipulator

    extensions = omni.kit.app.get_app().get_extension_manager()
    bridge = "isaacsim.ros2.bridge"
    extensions.set_extension_enabled_immediate(bridge, True)
    app.update()
    if not extensions.is_extension_enabled(bridge):
        raise RuntimeError("ROS 2 Bridge 시작 실패. 같은 터미널에서 isaac_ros 후 실행하세요.")

    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs import msg as std_msgs

    usd = omni.usd.get_context()
    if not usd.open_stage(str(args.scene.resolve())):
        raise RuntimeError(f"씬을 열 수 없습니다: {args.scene}")
    while usd.get_stage_loading_status()[2] and app.is_running():
        app.update()
    stage = usd.get_stage()
    for path in (ROBOT_PATH, "/World/Graph/camera_graph/RGBPublish"):
        if not stage.GetPrimAtPath(path):
            raise RuntimeError(f"씬에 필요한 Prim이 없습니다: {path}")
    original_cube = stage.GetPrimAtPath("/World/red_block")
    if original_cube:
        original_cube.SetActive(False)

    world = World(stage_units_in_meters=1.0)
    gripper_path = f"{ROBOT_PATH}/gripper_body"
    gripper = ParallelGripper(
        end_effector_prim_path=gripper_path,
        joint_prim_names=["finger_joint"],
        joint_opened_positions=np.array([0.0]),
        joint_closed_positions=np.array([1.0]),
        use_mimic_joints=True,
    )
    robot = world.scene.add(SingleManipulator(
        prim_path=ROBOT_PATH, name="m0609",
        end_effector_prim_path=gripper_path, gripper=gripper,
    ))

    rng = random.Random(args.seed)
    zone_pads = []
    for color_id, (prim_name, _, angle) in PLACE_ZONES.items():
        zone_pads.append(world.scene.add(VisualCuboid(
            prim_path=f"/World/SortingZones/{prim_name}", name=f"{prim_name.lower()}_zone",
            position=np.array((*xy(angle), 0.001)),
            scale=np.array([ZONE_SIZE, ZONE_SIZE, 0.001]),
            size=1.0, color=np.array(COLORS[color_id]),
        )))

    # 각 색상에 두 개를 준비해, 같은 색이 연속으로 나와도 기존 상자를 재사용한다.
    available_cubes = {color_id: [] for color_id in COLORS}
    parking_poses = {}
    for color_id, color in COLORS.items():
        for index in range(2):
            name = f"mission_cube_{color_id}_{index}"
            parking_pose = np.array([3.0 + 0.2 * color_id, 3.0 + 0.2 * index, CUBE_SIZE / 2])
            cube = world.scene.add(DynamicCuboid(
                prim_path=f"/World/{name}", name=name,
                position=parking_pose, visible=False,
                size=CUBE_SIZE, color=np.array(color), mass=0.03,
            ))
            parking_poses[name] = parking_pose
            available_cubes[color_id].append(cube)

    if not args.headless:
        set_active_viewport_camera("/OmniverseKit_Persp")
        set_camera_view(eye=[1.55, -1.25, 1.35], target=[0.25, 0.0, 0.35])

    world.reset()
    arm = [robot.get_dof_index(name) for name in ARM_JOINTS]
    home = np.zeros(robot.num_dof)
    home[arm] = np.radians(HOME)
    robot.set_joint_positions(home)
    robot.set_joint_velocities(np.zeros(robot.num_dof))
    gripper.set_joint_positions(gripper.joint_opened_positions)

    context = Context()
    rclpy.init(context=context)
    try:
        node = rclpy.create_node("pick_place_color", context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        try:
            collecting_color = False
            recent_colors = []

            def receive_color(message):
                if not collecting_color:
                    return
                if message.data not in COLORS:
                    recent_colors.clear()
                    return
                recent_colors.append(message.data)
                del recent_colors[:-3]

            color_subscription = node.create_subscription(
                getattr(std_msgs, args.color_type), args.color_topic,
                receive_color, qos_profile_sensor_data,
            )
            print(f"색상 구독 시작: {args.color_topic} ({args.color_type})", flush=True)

            def step():
                if not app.is_running() or not context.ok():
                    raise KeyboardInterrupt
                world.step(render=True)
                executor.spin_once(timeout_sec=0)
                return world.is_playing()

            def advance(frames):
                while frames:
                    if step():
                        frames -= 1

            def move(label, pose):
                target = np.radians(pose)
                robot.apply_action(ArticulationAction(joint_positions=target, joint_indices=arm))
                settled = 0
                for _ in range(480):
                    advance(1)
                    current = robot.get_joint_positions()[arm]
                    settled = settled + 1 if np.max(np.abs(current - target)) < np.radians(1) else 0
                    if settled >= 5:
                        print(label, flush=True)
                        return
                raise RuntimeError(f"팔 관절 목표에 도달하지 못했습니다: {label}")

            world.play()
            completed = 0
            placed_cubes = {}
            while args.cycles is None or completed < args.cycles:
                cycle = completed + 1
                pick_angle = rng.uniform(-PICK_SWEEP_DEG, PICK_SWEEP_DEG)
                spawned_color = rng.choice(tuple(COLORS))
                half_yaw = math.radians(pick_angle) / 2
                cube = available_cubes[spawned_color].pop()
                cube.set_world_pose(
                    position=np.array((*xy(pick_angle), CUBE_SIZE / 2)),
                    orientation=np.array([math.cos(half_yaw), 0, 0, math.sin(half_yaw)]),
                )
                cube.set_linear_velocity(np.zeros(3))
                cube.set_angular_velocity(np.zeros(3))
                cube.set_visibility(True)
                advance(1)
                print(f"[{cycle}번째 상자] Pick 위치: {xy(pick_angle)}, 카메라: /rgb", flush=True)
                move("RealSense 관측 자세로 이동", ABOVE)
                if color_subscription.get_publisher_count() == 0:
                    print(f"색상 발행자 연결 대기: {args.color_topic}", flush=True)
                    while color_subscription.get_publisher_count() == 0:
                        step()

                # 손목 카메라의 관측 중에만 다른 색 표면을 가린다.
                background = [*zone_pads, *placed_cubes.values()]
                for item in background:
                    item.set_visibility(False)
                try:
                    advance(30)
                    print(
                        f"색상 감지 대기: {args.color_topic} | 연결된 발행자 {color_subscription.get_publisher_count()}개",
                        flush=True,
                    )
                    recent_colors.clear()
                    collecting_color = True
                    while len(recent_colors) != 3 or len(set(recent_colors)) != 1:
                        step()
                    detected_color = recent_colors[-1]
                finally:
                    collecting_color = False
                    for item in background:
                        item.set_visibility(True)
                if detected_color != spawned_color:
                    raise RuntimeError(f"색상 오분류: 감지 {detected_color}, 스폰 {spawned_color}")
                _, zone_name, place_angle = PLACE_ZONES[detected_color]
                zone_xy = np.array(xy(place_angle))
                print(f"감지 색상: {zone_name} ({detected_color}) → {zone_name} 구역", flush=True)

                move("큐브 위로 이동", rotate(ABOVE, pick_angle))
                move("집기 위치로 하강", rotate(PICK, pick_angle))
                robot.apply_action(gripper.forward("close"))
                advance(60)
                move("큐브 들어 올리기", rotate(ABOVE, pick_angle))
                if cube.get_world_pose()[0][2] < CUBE_SIZE / 2 + 0.03:
                    raise RuntimeError("큐브가 들어 올려지지 않았습니다.")
                move(f"{zone_name} 구역 위로 이동", rotate(ABOVE, place_angle))
                # 같은 색 상자가 있는 경우 내려놓는 자리를 비운다.
                previous = placed_cubes.pop(detected_color, None)
                if previous is not None:
                    # PhysX가 추적하는 물체는 삭제 대신 화면 밖으로 옮긴다.
                    previous.set_visibility(False)
                    previous.set_world_pose(position=parking_poses[previous.name])
                    previous.set_linear_velocity(np.zeros(3))
                    previous.set_angular_velocity(np.zeros(3))
                    available_cubes[detected_color].append(previous)
                    advance(1)
                move("놓기 위치로 하강", rotate(PICK, place_angle))
                robot.apply_action(gripper.forward("open"))
                advance(60)
                move(f"{zone_name} 구역에서 상승", rotate(ABOVE, place_angle))
                move("홈 자세 복귀", HOME)

                position, _ = cube.get_world_pose()
                # 바닥에서 회전한 큐브의 모서리까지 여유를 두고 안착을 확인한다.
                corner_radius = CUBE_SIZE / math.sqrt(2)
                inside = np.all(np.abs(position[:2] - zone_xy) + corner_radius <= ZONE_SIZE / 2)
                on_floor = abs(position[2] - CUBE_SIZE / 2) < 0.01
                if not inside or not on_floor:
                    raise RuntimeError(f"큐브가 {zone_name} 구역에 안착하지 않았습니다: {position}")
                placed_cubes[detected_color] = cube
                completed += 1
                print(f"색상 분류 완료 [{completed}]: {zone_name} 상자 → {zone_name} 구역 | {position}", flush=True)
            if not args.headless:
                while app.is_running():
                    step()
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
    finally:
        rclpy.try_shutdown(context=context)


if __name__ == "__main__":
    raise SystemExit(main())
