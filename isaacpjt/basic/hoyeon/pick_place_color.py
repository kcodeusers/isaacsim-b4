"""Isaac Sim에서 손목 카메라와 ROS 2를 사용하는 색상 분류 Pick & Place.

PC A에서 isaac_ros 환경을 설정한 후 실행합니다.
    isaac_python pick_place_color.py

PC B와 ROS_DOMAIN_ID를 맞춥니다. 미션 기준은 50입니다.
/rgb는 sensor_msgs/Image, /color_id는 std_msgs/Int32입니다.
색상 번호는 파랑 1, 초록 2, 미감지 0입니다.
"""

from pathlib import Path

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import numpy as np
import omni.kit.commands
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.api.controllers import BaseController
from isaacsim.core.api.objects import DynamicCuboid, VisualCuboid
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.robot.manipulators.grippers import ParallelGripper
from isaacsim.robot.manipulators.manipulators import SingleManipulator
from isaacsim.sensors.camera import Camera
from pxr import Usd, UsdGeom

enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

import rclpy
from sensor_msgs.msg import Image
from std_msgs.msg import Int32


ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"
ROBOT_PRIM = "/World/m0609_rg2_d455"
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]

HOME_DEG = [0, 0, 90, 0, 90, 0]
ABOVE_Z = 0.20
CUBE_SIZE = 0.0515
CUBE_Z = CUBE_SIZE / 2

PICK_X_RANGE = (0.38, 0.52)
PICK_Y_RANGE = (-0.12, 0.12)

BLUE, GREEN = 1, 2
COLOR_NAME = {BLUE: "파랑", GREEN: "초록"}
COLOR_RGB = {
    BLUE: np.array([0.0, 0.0, 1.0]),
    GREEN: np.array([0.0, 1.0, 0.0]),
}

MARKER_XY = {BLUE: (0.30, 0.40), GREEN: (0.30, -0.40)}
MARKER_SIZE = 0.08
PARK_POSITION = {
    BLUE: np.array([-3.0, 1.0, CUBE_Z]),
    GREEN: np.array([-3.0, -1.0, CUBE_Z]),
}

# 기존 M0609 기구학 모델의 길이 값입니다. 단위는 m입니다.
SHOULDER_Z = 0.1345
LINK_2 = 0.411
LINK_3 = 0.368
TOOL = 0.321

TOLERANCE_DEG = 1.0
ARM_TIMEOUT_FRAMES = 600
GRIPPER_FRAMES = 60
COLOR_SETTLE_FRAMES = 20
COLOR_WINDOW = 10
COLOR_CONFIRM = 7
COLOR_LOOK_FRAMES = 180
COLOR_WARN_FRAMES = 300
ROUNDS = 0  # 0이면 창을 닫을 때까지 반복합니다.

CAMERA_PRIM = (
    f"{ROBOT_PRIM}/angle_bracket/realsense_d455/RSD455/"
    "Camera_OmniVision_OV9782_Color"
)
CAMERA_RESOLUTION = (640, 480)
PUBLISH_EVERY = 6

STEPS = [
    ("색상 감지", "color", None),
    ("큐브 위로", "arm", "above_pick"),
    ("내려가기", "arm", "pick"),
    ("그리퍼 닫기", "gripper", "close"),
    ("들어 올리기", "arm", "above_pick"),
    ("마커 위로", "arm", "above_place"),
    ("내려놓기", "arm", "place"),
    ("그리퍼 열기", "gripper", "open"),
    ("올라가기", "arm", "above_place"),
    ("홈으로", "arm", "home"),
]


def arm_pose_for(x, y, z):
    """그리퍼가 아래를 향하도록 목표 위치에 대한 관절각을 도 단위로 계산합니다."""
    j1 = np.degrees(np.arctan2(y, x))
    r = np.hypot(x, y)
    dz = z + TOOL - SHOULDER_Z
    dist = np.hypot(r, dz)

    if not abs(LINK_2 - LINK_3) < dist < LINK_2 + LINK_3:
        raise ValueError(f"닿을 수 없는 위치: ({x:.2f}, {y:.2f}, {z:.2f})")

    toward = np.arctan2(r, dz)
    inner = np.arccos(
        (LINK_2**2 + dist**2 - LINK_3**2) / (2 * LINK_2 * dist)
    )
    t2 = toward - inner
    t23 = np.arctan2(
        r - LINK_2 * np.sin(t2),
        dz - LINK_2 * np.cos(t2),
    )

    j2 = np.degrees(t2)
    j3 = np.degrees(t23 - t2)
    j5 = 180.0 - j2 - j3
    return [j1, j2, j3, 0.0, j5, 0.0]


def yaw_quat(yaw_deg):
    """Z축 회전을 (w, x, y, z) 순서의 쿼터니언으로 반환합니다."""
    half = np.radians(yaw_deg) / 2
    return np.array([np.cos(half), 0.0, 0.0, np.sin(half)])


class ColorSortTask(BaseTask):
    def __init__(self, name):
        super().__init__(name)
        self._rng = np.random.default_rng()
        self._order = []
        self.true_color = None

    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        scene.add_default_ground_plane()
        add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path=ROBOT_PRIM)

        gripper = ParallelGripper(
            end_effector_prim_path=f"{ROBOT_PRIM}/gripper_body",
            joint_prim_names=["finger_joint"],
            joint_opened_positions=np.array([0.0]),
            joint_closed_positions=np.array([1.0]),
            use_mimic_joints=True,
        )
        self._robot = scene.add(
            SingleManipulator(
                prim_path=ROBOT_PRIM,
                name="m0609",
                end_effector_prim_path=f"{ROBOT_PRIM}/gripper_body",
                gripper=gripper,
            )
        )
        self._task_objects[self._robot.name] = self._robot

        self._cubes = {}
        for color, prim_name in [(BLUE, "BlueCube"), (GREEN, "GreenCube")]:
            cube = scene.add(
                DynamicCuboid(
                    prim_path=f"/World/{prim_name}",
                    name=prim_name.lower(),
                    position=PARK_POSITION[color],
                    scale=np.array([CUBE_SIZE] * 3),
                    size=1.0,
                    color=COLOR_RGB[color],
                )
            )
            self._cubes[color] = cube
            self._task_objects[cube.name] = cube

        # 마커는 시각 표시용입니다. 큐브는 바닥 위에 놓입니다.
        for color, prim_name in [(BLUE, "BlueMarker"), (GREEN, "GreenMarker")]:
            marker = scene.add(
                VisualCuboid(
                    prim_path=f"/World/{prim_name}",
                    name=prim_name.lower(),
                    position=np.array([*MARKER_XY[color], 0.001]),
                    scale=np.array([MARKER_SIZE, MARKER_SIZE, 0.002]),
                    size=1.0,
                    color=COLOR_RGB[color],
                )
            )
            self._task_objects[marker.name] = marker

    def post_reset(self):
        home = np.zeros(self._robot.num_dof)
        for name, angle in zip(ARM_JOINTS, np.radians(HOME_DEG)):
            home[self._robot.get_dof_index(name)] = angle

        self._robot.set_joint_positions(home)
        self._robot.gripper.set_joint_positions(
            self._robot.gripper.joint_opened_positions
        )

        for cube in self._cubes.values():
            cube.set_visibility(False)

        self.true_color = None
        self._order = []

    def spawn_random(self):
        """두 색을 한 번씩 사용한 뒤 순서를 다시 섞습니다."""
        if not self._order:
            self._order = [int(c) for c in self._rng.permutation([BLUE, GREEN])]

        color = self._order.pop(0)
        x = float(self._rng.uniform(*PICK_X_RANGE))
        y = float(self._rng.uniform(*PICK_Y_RANGE))
        cube = self._cubes[color]

        # 그리퍼의 회전 방향과 큐브의 방향을 맞춥니다.
        cube.set_world_pose(
            position=np.array([x, y, CUBE_Z]),
            orientation=yaw_quat(np.degrees(np.arctan2(y, x))),
        )
        cube.set_linear_velocity(np.zeros(3))
        cube.set_angular_velocity(np.zeros(3))
        cube.set_visibility(True)

        self.true_color = color
        return x, y

    def get_observations(self):
        obs = {
            self._robot.name: {
                "joint_positions": self._robot.get_joint_positions(),
            }
        }
        for cube in self._cubes.values():
            obs[cube.name] = {"position": cube.get_world_pose()[0]}
        return obs

    def get_params(self):
        return {
            "robot_name": {"value": self._robot.name},
            "cube_names": {
                "value": {color: cube.name for color, cube in self._cubes.items()}
            },
        }


class ColorListener:
    def __init__(self, node):
        self._history = []
        node.create_subscription(Int32, "/color_id", self._on_color, 10)

    def _on_color(self, msg):
        self._history.append(int(msg.data))
        self._history = self._history[-COLOR_WINDOW:]

    def clear(self):
        self._history.clear()

    def confirmed(self):
        for color in (BLUE, GREEN):
            if self._history.count(color) >= COLOR_CONFIRM:
                return color
        return None


class PickPlaceFSM(BaseController):
    def __init__(self, name, gripper, arm_indices, listener):
        super().__init__(name)
        self._gripper = gripper
        self._arm_indices = arm_indices
        self._listener = listener
        self.reset()

    def reset(self):
        self.step = len(STEPS)
        self._step_frames = 0
        self.pick_xy = (0.0, 0.0)
        self.color = None
        self._look_arrived_frame = None

    def start_round(self, pick_xy):
        self.step = 0
        self._step_frames = 0
        self.pick_xy = pick_xy
        self.color = None
        self._look_arrived_frame = None
        self._listener.clear()

    def is_done(self):
        return self.step >= len(STEPS)

    def _pose(self, pose_name):
        if pose_name == "home":
            return HOME_DEG

        x, y = self.pick_xy if pose_name.endswith("pick") else MARKER_XY[self.color]
        z = ABOVE_Z if pose_name.startswith("above") else CUBE_Z
        return arm_pose_for(x, y, z)

    def forward(self, current_arm):
        if self.is_done():
            return None

        name, kind, value = STEPS[self.step]
        self._step_frames += 1
        action = None

        if kind == "arm":
            goal = self._pose(value)
            action = ArticulationAction(
                joint_positions=np.radians(goal),
                joint_indices=self._arm_indices,
            )
            finished = (
                np.max(np.abs(np.degrees(current_arm) - goal)) < TOLERANCE_DEG
            )
            if not finished and self._step_frames >= ARM_TIMEOUT_FRAMES:
                raise RuntimeError(f"{name} 단계에서 관절 도착 시간이 초과됐습니다")

        elif kind == "gripper":
            action = self._gripper.forward(action=value)
            finished = self._step_frames >= GRIPPER_FRAMES

        else:
            finished = False
            settle_from = 0

            if self._step_frames == COLOR_LOOK_FRAMES:
                print("  ... 홈에서 색이 확정되지 않아 큐브 위로 가서 봅니다")

            if self._step_frames >= COLOR_LOOK_FRAMES:
                goal = self._pose("above_pick")
                action = ArticulationAction(
                    joint_positions=np.radians(goal),
                    joint_indices=self._arm_indices,
                )

                if self._look_arrived_frame is None:
                    error_deg = np.max(np.abs(np.degrees(current_arm) - goal))
                    if error_deg < TOLERANCE_DEG:
                        self._look_arrived_frame = self._step_frames
                    elif self._step_frames - COLOR_LOOK_FRAMES >= ARM_TIMEOUT_FRAMES:
                        raise RuntimeError(
                            "색상 확인 위치로 이동하는 중 관절 도착 시간이 초과됐습니다"
                        )
                    return action

                settle_from = self._look_arrived_frame

            # 홈에서 큐브가 나타난 직후와 근접 관측 위치에 도착한 직후에
            # 잠시 기다렸다가 누적된 색상 수신 기록을 비웁니다.
            frames_since_arrival = self._step_frames - settle_from
            if frames_since_arrival == COLOR_SETTLE_FRAMES:
                self._listener.clear()
            elif frames_since_arrival > COLOR_SETTLE_FRAMES:
                color = self._listener.confirmed()
                if color is not None:
                    self.color = color
                    finished = True

            if self._step_frames % COLOR_WARN_FRAMES == 0 and not finished:
                print(
                    "  ... /color_id를 기다리는 중 "
                    "(PC B 노드와 두 PC의 ROS_DOMAIN_ID를 확인하세요)"
                )

        if finished:
            self.step += 1
            self._step_frames = 0

        return action


def find_camera_prim():
    """로봇 USD에서 컬러 또는 RGB 이름이 붙은 카메라를 우선 선택합니다."""
    stage = omni.usd.get_context().get_stage()
    root = stage.GetPrimAtPath(ROBOT_PRIM)

    found = [
        str(prim.GetPath())
        for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies())
        if prim.IsA(UsdGeom.Camera)
    ]
    print("로봇 안의 카메라 prim:", found)

    if not found:
        raise RuntimeError("로봇 USD에서 카메라 prim을 찾지 못했습니다")

    preferred = [path for path in found if "color" in path.lower() or "rgb" in path.lower()]
    return (preferred or found)[0]


def make_image_msg(node, rgb):
    msg = Image()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = "wrist_camera"
    msg.height, msg.width = rgb.shape[:2]
    msg.encoding = "rgb8"
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    msg.data = rgb.tobytes()
    return msg


world = World(
    stage_units_in_meters=1.0,
    physics_dt=1.0 / 120.0,
    rendering_dt=1.0 / 60.0,
)
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

task = ColorSortTask(name="color_sort")
world.add_task(task)
world.reset()

params = task.get_params()
robot_name = params["robot_name"]["value"]
cube_names = params["cube_names"]["value"]
robot = world.scene.get_object(robot_name)
arm = [robot.get_dof_index(name) for name in ARM_JOINTS]
finger = robot.get_dof_index("finger_joint")

stage = omni.usd.get_context().get_stage()
camera_path = (
    CAMERA_PRIM
    if stage.GetPrimAtPath(CAMERA_PRIM).IsValid()
    else find_camera_prim()
)
print("손목 카메라:", camera_path)
camera = Camera(prim_path=camera_path, resolution=CAMERA_RESOLUTION)
camera.initialize()

rclpy.init()
node = rclpy.create_node("isaac_pick_place_color")
rgb_pub = node.create_publisher(Image, "/rgb", 10)
listener = ColorListener(node)

controller = PickPlaceFSM(
    "pick_place_fsm",
    gripper=robot.gripper,
    arm_indices=arm,
    listener=listener,
)

round_no = 0
correct = 0


def start_round():
    global round_no
    round_no += 1
    x, y = task.spawn_random()
    controller.start_round((x, y))
    print(
        f"\n=== 라운드 {round_no} | 큐브 등장 x {x:5.2f} y {y:5.2f} m"
        f" (실제 색: {COLOR_NAME[task.true_color]}) ==="
    )


start_round()
reset_needed = False
last_step = controller.step
frame = 0

try:
    while simulation_app.is_running():
        world.step(render=True)
        rclpy.spin_once(node, timeout_sec=0.0)

        if world.is_stopped():
            reset_needed = True
        if not world.is_playing():
            continue

        if reset_needed:
            world.reset()
            camera.initialize()
            controller.reset()
            listener.clear()
            round_no, correct = 0, 0
            reset_needed = False
            print("reset 완료: 처음부터 다시 시작")
            start_round()
            last_step = controller.step

        frame += 1
        if frame % PUBLISH_EVERY == 0:
            rgba = camera.get_rgba()
            if rgba is not None and rgba.ndim == 3 and rgba.size > 0:
                rgb = np.ascontiguousarray(rgba[:, :, :3], dtype=np.uint8)
                rgb_pub.publish(make_image_msg(node, rgb))

        observations = world.get_observations()
        joint_positions = observations[robot_name]["joint_positions"]
        action = controller.forward(joint_positions[arm])
        if action is not None:
            robot.apply_action(action)

        if controller.step == last_step:
            continue

        step_name, step_kind, _ = STEPS[last_step]
        grip = joint_positions[finger]
        x, y, z = observations[cube_names[task.true_color]]["position"]

        extra = ""
        if step_kind == "color":
            extra = f" -> {COLOR_NAME[controller.color]}(color_id={controller.color})"

        print(
            f"시각 {world.current_time:6.2f} s | {step_name} 끝{extra}"
            f" | 그리퍼 {grip:.2f} rad"
            f" | 큐브 x {x:5.2f} y {y:5.2f} z {z:.3f} m"
        )
        last_step = controller.step

        if controller.is_done():
            color_ok = controller.color == task.true_color
            correct += int(color_ok)
            marker_x, marker_y = MARKER_XY[controller.color]
            placed = (
                abs(x - marker_x) <= MARKER_SIZE / 2
                and abs(y - marker_y) <= MARKER_SIZE / 2
                and abs(z - CUBE_Z) <= 0.01
            )
            print(
                f"라운드 {round_no} 완료 | 색상 {'정답' if color_ok else '오답'}"
                f" (누적 {correct}/{round_no})"
                f" | {COLOR_NAME[controller.color]} 마커 배치 "
                f"{'성공' if placed else '실패'}"
            )

            if ROUNDS and round_no >= ROUNDS:
                print("모든 라운드 완료")
                break

            start_round()
            last_step = controller.step
finally:
    node.destroy_node()
    rclpy.shutdown()
    simulation_app.close()
