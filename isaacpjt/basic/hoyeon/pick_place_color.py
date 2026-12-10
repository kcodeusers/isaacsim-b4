"""[종합 미션] Pick & Place FSM + ROS 색상 감지 (PC A: Isaac Sim)
 
실행 (PC A):
    echo $ROS_DOMAIN_ID          # PC B 와 같은 번호인지 (미션 기준 50)
    isaac_ros                    # Isaac Sim ROS 브릿지 환경 설정
    cd ~/cobot3_ws/isaacpjt/M0609/color_sorting
    isaac_python pick_place_color.py
 
하는 일 (라운드마다 반복):
    1) 파랑/초록 큐브 중 하나가 pick 영역의 랜덤 위치(x, y)에 나타난다
    2) 홈 자세의 손목 카메라(D455) 영상을 /rgb (sensor_msgs/Image) 로 계속 발행한다
    3) PC B 가 보낸 /color_id (std_msgs/Int32, 파랑=1 초록=2, 0=미감지) 로 색을 확정한다
    4) 큐브 위치로 가서 집고, 같은 색 마커 위에 내려놓고, 홈으로 돌아온다
       (놓은 큐브는 마커 위에 그대로 남고, 다음 큐브가 나타난다)
"""
 
from pathlib import Path
 
# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저)
# ============================================================
from isaacsim import SimulationApp
 
simulation_app = SimulationApp({"headless": False})
 
# ============================================================
# 2. Isaac 모듈 import (앱을 켠 뒤에)
# ============================================================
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
 
# ROS2 브릿지를 켜야 Isaac Sim 안의 rclpy 를 쓸 수 있다 (isaac_ros 로 환경을 먼저 맞춰 둘 것)
enable_extension("isaacsim.ros2.bridge")
simulation_app.update()
 
import rclpy  # noqa: E402  (브릿지를 켠 뒤에 import)
from sensor_msgs.msg import Image  # noqa: E402
from std_msgs.msg import Int32  # noqa: E402
 
# ------------------------------------------------------------
# 설정값
# ------------------------------------------------------------
ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"  # isaacpjt/M0609/robot
ROBOT_PRIM = "/World/m0609_rg2_d455"
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
 
# 팔 자세: 홈 자세 + "그리퍼가 바로 아래를 보는" 자세를 (x, y, 높이) 로 계산한다 (아래 arm_pose_for)
HOME_DEG = [0, 0, 90, 0, 90, 0]   # 이 자세에서 손목 카메라로 pick 영역을 본다
ABOVE_Z = 0.20                    # 큐브 위 자세에서 그리퍼 끝 높이 (m)
 
CUBE_SIZE = 0.0515
CUBE_Z = CUBE_SIZE / 2            # 큐브를 집고/놓는 그리퍼 끝 높이 = 큐브 중심 높이
 
# pick 영역: 큐브가 나타나는 범위 (m). 홈 자세 손목 카메라에 보이는 로봇 앞쪽
PICK_X_RANGE = (0.38, 0.52)
PICK_Y_RANGE = (-0.12, 0.12)
 
# 색상 번호 (PC B 와 약속): 파랑=1, 초록=2 (0 = 미감지)
BLUE, GREEN = 1, 2
COLOR_NAME = {BLUE: "파랑", GREEN: "초록"}
COLOR_RGB = {BLUE: np.array([0.0, 0.0, 1.0]), GREEN: np.array([0.0, 1.0, 0.0])}
 
# 마커(놓을 자리) 위치 (x, y)
MARKER_XY = {BLUE: (0.30, 0.40), GREEN: (0.30, -0.40)}
MARKER_SIZE = 0.08
 
# 대기 자리: 아직 안 나온 큐브는 화면 밖 멀리 두고 숨긴다 (영상처럼 스폰될 때 처음 나타나게)
PARK_POSITION = {BLUE: np.array([-3.0, 1.0, CUBE_Z]), GREEN: np.array([-3.0, -1.0, CUBE_Z])}
 
# M0609 치수 (m, URDF 값). 그리퍼 길이는 L7 자세(ABOVE/PICK)가 0.45 m 에 닿도록 맞춘 값
SHOULDER_Z = 0.1345   # 바닥 ~ joint_2
LINK_2 = 0.411        # joint_2 ~ joint_3
LINK_3 = 0.368        # joint_3 ~ joint_5
TOOL = 0.321          # joint_5 ~ 그리퍼 끝 (그리퍼가 아래를 볼 때)
 
TOLERANCE_DEG = 1.0      # 팔 관절 6개가 모두 이만큼 안이면 "도착"
GRIPPER_FRAMES = 60      # 그리퍼 단계는 이만큼(1 초) 기다린 뒤 다음 단계
COLOR_SETTLE_FRAMES = 20 # 큐브가 나타나고 이만큼 기다린 뒤부터 받은 색만 믿는다 (이전 영상 무시)
COLOR_WINDOW = 10        # 최근 이만큼 받은 값 중에서
COLOR_CONFIRM = 7        # 같은 색이 이만큼 이상이면 확정 (마커 위 큐브가 같이 보여도 흔들리지 않게)
COLOR_LOOK_FRAMES = 180  # 홈에서 이만큼(3 초) 동안 색이 확정되지 않으면 큐브 위로 가서 가까이 본다
COLOR_WARN_FRAMES = 300  # 이만큼(5 초)마다 "기다리는 중" 안내 출력
ROUNDS = 6               # 몇 개 옮길지 (0 이면 창을 닫을 때까지 계속)
 
# 손목 카메라: 로봇 USD 안 RealSense D455 의 컬러 카메라 (m0609_rg2_d455.usd 에서 확인한 경로)
CAMERA_PRIM = f"{ROBOT_PRIM}/angle_bracket/realsense_d455/RSD455/Camera_OmniVision_OV9782_Color"
CAMERA_RESOLUTION = (640, 480)
PUBLISH_EVERY = 6               # 6 프레임마다 = 약 10 Hz 로 /rgb 발행
 
# 단계 목록: (이름, 종류, 값)
#   "arm"     : 값 = 자세 이름. 팔 6개가 도착하면 다음 단계
#   "color"   : 홈 자세에서 PC B 의 /color_id 를 기다린다. 색이 확정되면 놓을 마커를 정하고 다음 단계
#   "gripper" : 값 = "open" / "close". GRIPPER_FRAMES 가 지나면 다음 단계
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
    """그리퍼 끝을 (x, y, z) 에 두고 바로 아래를 보게 하는 팔 관절 6개 (deg)
    joint_1 로 방향을 맞추고, joint_2/3 은 두 링크 삼각형으로 풀고, joint_5 로 그리퍼를 수직으로 세운다
    (검산: (0.45, 0, 0.026) -> [0, 18, 101, 0, 61, 0], (0.45, 0, 0.183) -> [0, 12, 83, 0, 85, 0] = L7 자세)"""
    j1 = np.degrees(np.arctan2(y, x))
    r = np.hypot(x, y)
    dz = z + TOOL - SHOULDER_Z                 # joint_2 에서 본 손목(joint_5) 높이
    dist = np.hypot(r, dz)
    if not abs(LINK_2 - LINK_3) < dist < LINK_2 + LINK_3:
        raise ValueError(f"닿을 수 없는 위치: ({x:.2f}, {y:.2f}, {z:.2f})")
    toward = np.arctan2(r, dz)                 # 손목 방향 (수직에서 잰 각)
    inner = np.arccos((LINK_2**2 + dist**2 - LINK_3**2) / (2 * LINK_2 * dist))
    t2 = toward - inner                        # 팔꿈치가 위로 가는 해
    t23 = np.arctan2(r - LINK_2 * np.sin(t2), dz - LINK_2 * np.cos(t2))
    j2, j3 = np.degrees(t2), np.degrees(t23 - t2)
    j5 = 180.0 - j2 - j3                       # 그리퍼가 바로 아래를 보게
    return [j1, j2, j3, 0.0, j5, 0.0]
 
 
def yaw_quat(yaw_deg):
    """z 축으로 yaw_deg 돌린 방향 (w, x, y, z)"""
    half = np.radians(yaw_deg) / 2
    return np.array([np.cos(half), 0.0, 0.0, np.sin(half)])
 
 
# ------------------------------------------------------------
# (가) Task: 로봇 + 큐브 2개 + 마커 2개
# ------------------------------------------------------------
class ColorSortTask(BaseTask):
    def __init__(self, name):
        super().__init__(name)
        self._rng = np.random.default_rng()
        self._order = []        # 이번에 나올 큐브 색 순서 (파랑/초록을 섞어서 하나씩)
        self.true_color = None  # 이번 라운드에 실제로 나온 큐브 색 (검증 출력용. 로봇은 이 값을 쓰지 않는다)
 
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
 
        # 큐브 2개: 처음엔 둘 다 대기 자리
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
 
        # 마커 2개: 충돌 없는 얇은 판 (큐브가 그 위 바닥에 놓인다)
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
        self._robot.gripper.set_joint_positions(self._robot.gripper.joint_opened_positions)
        for cube in self._cubes.values():  # 큐브는 둘 다 숨긴 채 대기 자리 (스폰될 때 보인다)
            cube.set_visibility(False)
        self.true_color = None
        self._order = []
 
    def spawn_random(self):
        """다음 큐브를 pick 영역의 랜덤 위치에 나타나게 한다. 그 위치 (x, y) 를 돌려준다
        파랑/초록 순서는 랜덤. 둘 다 한 번씩 나오면 다시 섞는다 (마커에 놓인 큐브를 다시 가져온다)"""
        if not self._order:
            self._order = [int(c) for c in self._rng.permutation([BLUE, GREEN])]
        color = self._order.pop(0)
        x = float(self._rng.uniform(*PICK_X_RANGE))
        y = float(self._rng.uniform(*PICK_Y_RANGE))
        # 그리퍼는 joint_1 방향으로 돌아가 있으므로, 큐브도 로봇을 향하게 돌려 놓아야 반듯하게 잡힌다
        cube = self._cubes[color]
        cube.set_world_pose(position=np.array([x, y, CUBE_Z]), orientation=yaw_quat(np.degrees(np.arctan2(y, x))))
        cube.set_linear_velocity(np.zeros(3))
        cube.set_angular_velocity(np.zeros(3))
        cube.set_visibility(True)  # 스폰: 이때 처음 화면에 나타난다
        self.true_color = color
        return x, y
 
    def get_observations(self):
        obs = {self._robot.name: {"joint_positions": self._robot.get_joint_positions()}}
        for cube in self._cubes.values():
            obs[cube.name] = {"position": cube.get_world_pose()[0]}
        return obs
 
    def get_params(self):
        return {
            "robot_name": {"value": self._robot.name},
            "cube_names": {"value": {c: cube.name for c, cube in self._cubes.items()}},
        }
 
 
# ------------------------------------------------------------
# (나) ROS: /color_id 받기
# ------------------------------------------------------------
class ColorListener:
    """/color_id 로 받은 값을 모아 두고, 최근 COLOR_WINDOW 개 중 같은 색이 COLOR_CONFIRM 개 이상이면 확정한다"""
 
    def __init__(self, node):
        self._history = []
        node.create_subscription(Int32, "/color_id", self._on_color, 10)
 
    def _on_color(self, msg):
        self._history.append(int(msg.data))  # 0(미감지)도 넣는다: 안 보이면 확정되지 않게
        self._history = self._history[-COLOR_WINDOW:]
 
    def clear(self):
        self._history = []
 
    def confirmed(self):
        for color in (BLUE, GREEN):
            if self._history.count(color) >= COLOR_CONFIRM:
                return color
        return None
 
 
# ------------------------------------------------------------
# (다) Controller: 단계(STEPS) 상태 머신
# ------------------------------------------------------------
class PickPlaceFSM(BaseController):
    def __init__(self, name, gripper, arm_indices, listener):
        super().__init__(name)
        self._gripper = gripper
        self._arm_indices = arm_indices
        self._listener = listener
        self.reset()
 
    def reset(self):
        self.step = len(STEPS)  # 라운드를 시작하기 전에는 "끝난" 상태
        self._step_frames = 0
        self.pick_xy = (0.0, 0.0)
        self.color = None       # PC B 가 알려 준 색 (확정된 값)
 
    def start_round(self, pick_xy):
        self.step = 0
        self._step_frames = 0
        self.pick_xy = pick_xy
        self.color = None
 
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
            action = ArticulationAction(joint_positions=np.radians(goal), joint_indices=self._arm_indices)
            finished = np.max(np.abs(np.degrees(current_arm) - goal)) < TOLERANCE_DEG
        elif kind == "gripper":
            action = self._gripper.forward(action=value)
            finished = self._step_frames >= GRIPPER_FRAMES
        else:  # "color": 홈 자세에서 PC B 의 답을 기다린다
            finished = False
            if self._step_frames == COLOR_LOOK_FRAMES:
                print("  ... 홈에서 색이 확정되지 않아 큐브 위로 가서 봅니다")
            if self._step_frames >= COLOR_LOOK_FRAMES:  # 안 보이면 큐브 위로 가서 가까이 본다
                goal = self._pose("above_pick")
                action = ArticulationAction(joint_positions=np.radians(goal), joint_indices=self._arm_indices)
            if self._step_frames == COLOR_SETTLE_FRAMES:
                self._listener.clear()  # 여기부터 받은 색만 믿는다
            elif self._step_frames > COLOR_SETTLE_FRAMES:
                color = self._listener.confirmed()
                if color is not None:
                    self.color = color
                    finished = True
            if self._step_frames % COLOR_WARN_FRAMES == 0 and not finished:
                print("  ... /color_id 를 기다리는 중 (PC B 노드 실행, ROS_DOMAIN_ID 가 같은지 확인)")
 
        if finished:
            self.step += 1
            self._step_frames = 0
        return action
 
 
# ------------------------------------------------------------
# (라) 손목 카메라
# ------------------------------------------------------------
def find_camera_prim():
    """로봇 USD 안의 카메라 prim 을 찾는다. color/rgb 가 들어간 이름을 먼저 고른다"""
    stage = omni.usd.get_context().get_stage()
    root = stage.GetPrimAtPath(ROBOT_PRIM)
    found = [
        str(prim.GetPath())
        for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies())
        if prim.IsA(UsdGeom.Camera)
    ]
    print("로봇 안의 카메라 prim:", found)
    if not found:
        raise RuntimeError("로봇 USD 안에서 카메라를 못 찾았습니다. CAMERA_PRIM 에 경로를 직접 넣어 주세요")
    preferred = [p for p in found if "color" in p.lower() or "rgb" in p.lower()]
    return (preferred or found)[0]
 
 
def make_image_msg(node, rgb):
    msg = Image()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = "wrist_camera"
    msg.height, msg.width = rgb.shape[0], rgb.shape[1]
    msg.encoding = "rgb8"
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    msg.data = rgb.tobytes()
    return msg
 
 
# ------------------------------------------------------------
# (마) 등록과 준비
# ------------------------------------------------------------
world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 120.0, rendering_dt=1.0 / 60.0)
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
camera_path = CAMERA_PRIM if stage.GetPrimAtPath(CAMERA_PRIM).IsValid() else find_camera_prim()
print("손목 카메라:", camera_path)
camera = Camera(prim_path=camera_path, resolution=CAMERA_RESOLUTION)
camera.initialize()
 
rclpy.init()
node = rclpy.create_node("isaac_pick_place_color")
rgb_pub = node.create_publisher(Image, "/rgb", 10)
listener = ColorListener(node)
 
controller = PickPlaceFSM("pick_place_fsm", gripper=robot.gripper, arm_indices=arm, listener=listener)
 
round_no = 0
correct = 0
 
 
def start_round():
    global round_no
    round_no += 1
    x, y = task.spawn_random()
    controller.start_round((x, y))
    print(f"\n=== 라운드 {round_no} | 큐브 등장 x {x:5.2f} y {y:5.2f} m (실제 색: {COLOR_NAME[task.true_color]}) ===")
 
 
start_round()
 
# ============================================================
# 3. 메인 루프
# ============================================================
reset_needed = False
last_step = controller.step
frame = 0
while simulation_app.is_running():
    world.step(render=True)
    rclpy.spin_once(node, timeout_sec=0.0)  # /color_id 콜백 처리 (기다리지 않음)
 
    if world.is_stopped() and not reset_needed:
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
 
    # 1) 손목 카메라 영상 발행
    if frame % PUBLISH_EVERY == 0:
        rgba = camera.get_rgba()
        if rgba is not None and rgba.ndim == 3 and rgba.size > 0:
            rgb_pub.publish(make_image_msg(node, np.ascontiguousarray(rgba[:, :, :3], dtype=np.uint8)))
 
    # 2) 관측 -> 계산 -> 명령
    observations = world.get_observations()
    current_arm = observations[robot_name]["joint_positions"][arm]
    action = controller.forward(current_arm)
    if action is not None:
        robot.apply_action(action)
 
    # 3) 단계가 끝날 때마다 출력
    if controller.step != last_step:
        step_name = STEPS[last_step][0]
        grip = observations[robot_name]["joint_positions"][finger]
        x, y, z = observations[cube_names[task.true_color]]["position"]
        extra = f" -> {COLOR_NAME[controller.color]}(color_id={controller.color})" if STEPS[last_step][1] == "color" else ""
        print(
            f"시각 {world.current_time:6.2f} s | {step_name} 끝{extra} | 그리퍼 {grip:.2f} rad"
            f" | 큐브 x {x:5.2f} y {y:5.2f} z {z:.3f} m"
        )
        last_step = controller.step
 
        if controller.is_done():
            ok = controller.color == task.true_color
            correct += int(ok)
            print(f"라운드 {round_no} 완료: {COLOR_NAME[controller.color]} 마커에 놓음 ({'정답' if ok else '오답'}, 누적 {correct}/{round_no})")
            if ROUNDS and round_no >= ROUNDS:
                print("모든 라운드 완료")
            else:
                start_round()
                last_step = controller.step
 
# ============================================================
# 4. 종료
# ============================================================
node.destroy_node()
rclpy.shutdown()
simulation_app.close()
 
