"""[PC A · Isaac Sim] Pick & Place FSM + ROS 색상 감지 미션

    1) 파랑/초록 큐브 중 하나를 pick 영역 임의 위치에 스폰
    2) 관찰 자세로 이동 -> 손목 D455 컬러 카메라 영상을 /rgb 로 발행 (ROS2 Camera 그래프)
    3) PC B 의 m0609_color_detector 가 /color_id (std_msgs/Int32, 파랑 1 · 초록 2) 를 발행
    4) 같은 값을 연속 STABLE_N 번 받으면 색 확정 -> 큐브를 집어 같은 색 마커 위에 놓기 -> 1) 반복

    구조: Task(ColorSortTask: 장면·관찰값) / Controller(PickPlaceFSM: 상태 전이 -> 관절 명령) / 메인(연결)
          IK 는 URDF 정기구학(numpy)으로 수치 계산 (gripper_center = link_6 + 0.185 m)

실행 (Isaac 터미널)
    ros_isaac
    isaac_python pick_place_color.py               # 창 띄워서
    isaac_python pick_place_color.py --headless    # 창 없이 (조명 자동 추가)
    isaac_python pick_place_color.py --skip 5      # 영상 10Hz 로 발행 (와이파이가 느릴 때)
    isaac_python pick_place_color.py --seed 3      # 큐브 색·위치 순서 고정
    두 PC 의 ROS_DOMAIN_ID · RMW 가 같아야 하고, 와이파이에서는 FASTRTPS_DEFAULT_PROFILES_FILE 화이트리스트를 풀 것
"""
import sys
from pathlib import Path

from isaacsim import SimulationApp

HEADLESS = "--headless" in sys.argv
def _arg(name, default):
    return int(sys.argv[sys.argv.index(name) + 1]) if name in sys.argv else default
FRAME_SKIP = _arg("--skip", 0)      # 영상 발행 간격: 0 = 매 프레임(60Hz), 5 = 10Hz (와이파이·bag 녹화용)
SEED = _arg("--seed", -1)
simulation_app = SimulationApp({"headless": HEADLESS})

import numpy as np  # noqa: E402
import omni.graph.core as og  # noqa: E402
import omni.kit.commands  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.api.controllers import BaseController  # noqa: E402
from isaacsim.core.api.materials import PhysicsMaterial  # noqa: E402
from isaacsim.core.api.objects import DynamicCuboid, VisualCuboid  # noqa: E402
from isaacsim.core.api.tasks import BaseTask  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from isaacsim.robot.manipulators import SingleManipulator  # noqa: E402
from isaacsim.robot.manipulators.grippers import ParallelGripper  # noqa: E402

enable_extension("isaacsim.ros2.bridge")
simulation_app.update()
import rclpy  # noqa: E402  (Isaac 내장 rclpy — 시스템 ROS 와 섞지 않으려면 ros_isaac 터미널에서 실행)
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import Int32  # noqa: E402

ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"
ROBOT_PATH = "/World/m0609_rg2_d455"
CAMERA = f"{ROBOT_PATH}/angle_bracket/realsense_d455/RSD455/Camera_OmniVision_OV9782_Color"
IMAGE_TOPIC, RESULT_TOPIC = "rgb", "color_id"
IMG_W, IMG_H = 640, 480

CUBE_SIZE = 0.0515
PICK_X, PICK_Y = (0.40, 0.52), (-0.10, 0.10)        # 스폰 영역 (m)
OBSERVE_XYZ = (0.46, 0.0, 0.42)                      # 관찰 자세 (gripper_center)
COLORS = {1: ("blue", (0.0, 0.1, 1.0), (0.25, 0.40)),  # id: (이름, RGB, 마커 xy) — 디텍터가 채도 높은 색만 보므로 진하게
          2: ("green", (0.1, 0.8, 0.2), (0.25, -0.40))}
Z_SAFE, Z_PICK, Z_PLACE = 0.20, 0.05, 0.065
HOME_DEG = [0, 0, 90, 0, 90, 0]
STABLE_N = 5                                          # 같은 색 연속 수신 횟수
MIMIC = {"left_outer_knuckle_joint": -1, "left_inner_knuckle_joint": -1, "left_inner_finger_joint": -1,
         "right_inner_finger_joint": -1, "right_inner_knuckle_joint": 1}


# ============================================================
# IK: URDF(m0609_rg2.urdf) 관절 원점으로 정기구학 -> 감쇠 최소제곱
# ============================================================
def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


_JOINTS = [((0, 0, 0.1345), (0, 0, 0)), ((0, 0.0062, 0), (0, -1.571, -1.571)), ((0.411, 0, 0), (0, 0, 1.571)),
           ((0, -0.368, 0), (1.571, 0, 0)), ((0, 0, 0), (-1.571, 0, 0)), ((0, -0.121, 0), (1.571, 0, 0))]
_TCP = 0.185
_R_DOWN = np.array([[-1, 0, 0], [0, 1, 0], [0, 0, -1]], float)   # 그리퍼가 바닥을 보는 자세


def fk(q):
    T = np.eye(4)
    for ((x, y, z), r), a in zip(_JOINTS, q):
        A = np.eye(4)
        A[:3, :3], A[:3, 3] = _rpy(*r), (x, y, z)
        B = np.eye(4)
        B[:3, :3] = _rpy(0, 0, a)
        T = T @ A @ B
    return T[:3, :3], T[:3, :3] @ np.array([0, 0, _TCP]) + T[:3, 3]


def ik(xyz, seed, iters=200):
    q = np.array(seed, float)
    for _ in range(iters):
        R, p = fk(q)
        err = np.r_[np.asarray(xyz) - p, 0.5 * sum(np.cross(R[:, i], _R_DOWN[:, i]) for i in range(3))]
        if np.linalg.norm(err[:3]) < 1e-4 and np.linalg.norm(err[3:]) < 1e-3:
            return q
        J = np.zeros((6, 6))
        for k in range(6):
            dq = q.copy()
            dq[k] += 1e-5
            R2, p2 = fk(dq)
            e2 = np.r_[np.asarray(xyz) - p2, 0.5 * sum(np.cross(R2[:, i], _R_DOWN[:, i]) for i in range(3))]
            J[:, k] = (err - e2) / 1e-5
        q += J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), err)
    raise RuntimeError(f"IK 실패: {xyz}")


# ============================================================
# Task: 장면 (로봇 · 큐브 2개 · 색 마커 2개) + 관찰값
# ============================================================
class ColorSortTask(BaseTask):
    def __init__(self, name="color_sort_task", seed=None):
        super().__init__(name=name)
        self.rng = np.random.default_rng(seed)
        self._robot, self._cubes, self.color_id = None, {}, 0

    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        scene.add_default_ground_plane()
        add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path=ROBOT_PATH)
        gripper = ParallelGripper(end_effector_prim_path=f"{ROBOT_PATH}/link_6", joint_prim_names=["finger_joint"],
                                  joint_opened_positions=np.array([0.0]), joint_closed_positions=np.array([1.0]),
                                  use_mimic_joints=True)
        self._robot = scene.add(SingleManipulator(prim_path=ROBOT_PATH, end_effector_prim_path=f"{ROBOT_PATH}/link_6",
                                                  name="m0609", gripper=gripper))
        grip = PhysicsMaterial("/World/Materials/grip", static_friction=1.5, dynamic_friction=1.5)
        for cid, (name, rgb, (mx, my)) in COLORS.items():
            self._cubes[cid] = scene.add(DynamicCuboid(f"/World/cube_{name}", name=f"cube_{name}", size=CUBE_SIZE,
                                                       mass=0.05, color=np.array(rgb), physics_material=grip,
                                                       position=np.array([-1.0, cid * 0.2, CUBE_SIZE / 2])))
            scene.add(VisualCuboid(f"/World/marker_{name}", name=f"marker_{name}", color=np.array(rgb),
                                   position=np.array([mx, my, 0.0005]), scale=np.array([0.09, 0.09, 0.001])))

    def post_reset(self):
        r = self._robot
        self.arm = [r.get_dof_index(f"joint_{i}") for i in range(1, 7)]
        self.finger = r.get_dof_index("finger_joint")
        self.mimic = {r.get_dof_index(n): m for n, m in MIMIC.items()}
        q = np.zeros(r.num_dof)
        q[self.arm] = np.radians(HOME_DEG)
        r.set_joint_positions(q)
        ctrl = r.get_articulation_controller()
        kps, kds = ctrl.get_gains()
        for j in self.mimic:
            kps[j], kds[j] = kps[self.finger], kds[self.finger]
        ctrl.set_gains(kps, kds)
        self.spawn()

    def spawn(self):
        """둘 중 한 색을 골라 pick 영역에 놓고, 다른 하나는 작업대 밖으로 치움"""
        self.color_id = int(self.rng.integers(1, 3))
        xy = (self.rng.uniform(*PICK_X), self.rng.uniform(*PICK_Y))
        for cid, cube in self._cubes.items():
            pos = [*xy, CUBE_SIZE / 2 + 0.0005] if cid == self.color_id else [-1.0, cid * 0.2, CUBE_SIZE / 2]
            cube.set_world_pose(np.array(pos), np.array([1.0, 0, 0, 0]))
            cube.set_linear_velocity(np.zeros(3))
            cube.set_angular_velocity(np.zeros(3))
        return self.color_id, xy

    def get_observations(self):
        cube_pos, _ = self._cubes[self.color_id].get_world_pose()
        return {"joint_positions": self._robot.get_joint_positions(), "cube_position": cube_pos,
                "true_color": self.color_id}

    def get_params(self):
        return {"robot_name": self._robot.name, "arm": self.arm, "finger": self.finger, "mimic": self.mimic}


# ============================================================
# Controller: Pick & Place FSM
# ============================================================
class PickPlaceFSM(BaseController):
    """상태: OBSERVE -> WAIT_COLOR -> ABOVE_PICK -> PICK -> CLOSE -> LIFT -> ABOVE_PLACE -> PLACE -> OPEN -> RETREAT -> DONE"""
    TOL_DEG, MAX_SPEED_DEG = 0.6, 90.0       # 도착 판정, 관절 속도 제한 (deg/s)
    GRIP_FRAMES, SETTLE_FRAMES = 60, 30

    def __init__(self, arm, finger, mimic, dt, name="pick_place_fsm"):
        super().__init__(name=name)
        self.arm, self.finger, self.mimic, self.dt = arm, finger, mimic, dt
        self.observe_q = ik(OBSERVE_XYZ, np.radians(HOME_DEG))
        self.reset()

    def reset(self):
        self.state, self.frames, self.color, self.votes = "OBSERVE", 0, 0, []
        self.cmd = np.radians(HOME_DEG)
        self.goal, self.grip = self.observe_q, 0.0
        self.place_xy = None

    def on_color(self, cid):
        """ROS 콜백에서 호출: WAIT_COLOR 상태일 때만 표를 모음"""
        if self.state == "WAIT_COLOR" and cid in COLORS:
            self.votes = (self.votes + [cid])[-STABLE_N:]

    def _go(self, state, xyz=None):
        self.state, self.frames = state, 0
        if xyz is not None:
            self.goal = ik(xyz, self.goal)
        print(f"[FSM] -> {state}", flush=True)

    def forward(self, obs):
        q = obs["joint_positions"][self.arm]
        step = np.radians(self.MAX_SPEED_DEG) * self.dt
        self.cmd = self.cmd + np.clip(self.goal - self.cmd, -step, step)
        arrived = np.all(np.abs(self.goal - self.cmd) < 1e-6) and \
            np.all(np.abs(np.degrees(q - self.goal)) < self.TOL_DEG)
        self.frames += 1
        c = obs["cube_position"]
        s = self.state

        if s == "OBSERVE" and arrived and self.frames > self.SETTLE_FRAMES:
            self.votes = []
            self._go("WAIT_COLOR")
        elif s == "WAIT_COLOR":
            if len(self.votes) == STABLE_N and len(set(self.votes)) == 1:
                self.color = self.votes[0]
                self.place_xy = COLORS[self.color][2]
                ok = "정답" if self.color == obs["true_color"] else f"오답(실제 {COLORS[obs['true_color']][0]})"
                print(f"[FSM] 색 확정: {COLORS[self.color][0]} ({self.color}) — {ok}", flush=True)
                self._go("ABOVE_PICK", (c[0], c[1], Z_SAFE))
            elif self.frames % 300 == 0:
                print(f"[FSM] /{RESULT_TOPIC} 기다리는 중... (PC B 감지 노드 실행 확인)", flush=True)
        elif s == "ABOVE_PICK" and arrived:
            self._go("PICK", (c[0], c[1], Z_PICK))
        elif s == "PICK" and arrived:
            self.grip = 1.0
            self._go("CLOSE")
        elif s == "CLOSE" and self.frames > self.GRIP_FRAMES:
            self._go("LIFT", (self._tcp()[0], self._tcp()[1], Z_SAFE))
        elif s == "LIFT" and arrived:
            self._go("ABOVE_PLACE", (*self.place_xy, Z_SAFE))
        elif s == "ABOVE_PLACE" and arrived:
            self._go("PLACE", (*self.place_xy, Z_PLACE))
        elif s == "PLACE" and arrived:
            self.grip = 0.0
            self._go("OPEN")
        elif s == "OPEN" and self.frames > self.GRIP_FRAMES:
            self._go("RETREAT", (*self.place_xy, Z_SAFE))
        elif s == "RETREAT" and arrived:
            err = np.hypot(c[0] - self.place_xy[0], c[1] - self.place_xy[1]) * 1000
            print(f"[FSM] 놓기 완료: 마커 중심에서 {err:.1f} mm", flush=True)
            self._go("DONE")

        target = [None] * len(obs["joint_positions"])
        for k, j in enumerate(self.arm):
            target[j] = self.cmd[k]
        target[self.finger] = self.grip
        for j, m in self.mimic.items():
            target[j] = m * self.grip
        return ArticulationAction(joint_positions=target)

    def _tcp(self):
        return fk(self.goal)[1]

    def is_done(self):
        return self.state == "DONE"

    def next_round(self):
        self.state, self.frames, self.votes = "OBSERVE", 0, []
        self.goal = self.observe_q


# ============================================================
# ROS: 카메라 발행 그래프 + 결과 구독 노드
# ============================================================
def build_camera_graph():
    keys = og.Controller.Keys
    nodes = [("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
             ("RunOnce", "isaacsim.core.nodes.OgnIsaacRunOneSimulationFrame"),
             ("RenderProduct", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
             ("Context", "isaacsim.ros2.bridge.ROS2Context"),
             ("RGBPublish", "isaacsim.ros2.bridge.ROS2CameraHelper")]
    values = [("RenderProduct.inputs:cameraPrim", CAMERA), ("RenderProduct.inputs:width", IMG_W),
              ("RenderProduct.inputs:height", IMG_H), ("Context.inputs:useDomainIDEnvVar", True),
              ("RGBPublish.inputs:topicName", IMAGE_TOPIC), ("RGBPublish.inputs:type", "rgb"),
              ("RGBPublish.inputs:frameId", "Camera"), ("RGBPublish.inputs:frameSkipCount", FRAME_SKIP)]
    connect = [("OnPlaybackTick.outputs:tick", "RunOnce.inputs:execIn"),
               ("RunOnce.outputs:step", "RenderProduct.inputs:execIn"),
               ("RenderProduct.outputs:execOut", "RGBPublish.inputs:execIn"),
               ("RenderProduct.outputs:renderProductPath", "RGBPublish.inputs:renderProductPath"),
               ("Context.outputs:context", "RGBPublish.inputs:context")]
    og.Controller.edit({"graph_path": "/World/Graph/camera_graph", "evaluator_name": "execution"},
                       {keys.CREATE_NODES: nodes, keys.SET_VALUES: values, keys.CONNECT: connect})


class ColorResultNode(Node):
    def __init__(self, callback):
        super().__init__("isaac_color_sorter")
        self.create_subscription(Int32, RESULT_TOPIC, lambda m: callback(m.data), 10)


# ============================================================
# 메인
# ============================================================
world = World(stage_units_in_meters=1.0, physics_dt=1 / 60, rendering_dt=1 / 60)
task = ColorSortTask(seed=None if SEED < 0 else SEED)
world.add_task(task)
world.reset()
# 창 모드·창 없는 모드 모두 같은 돔 조명 (GUI 기본 조명은 색이 옅게 나와 디텍터가 못 찾음)
from pxr import UsdLux  # noqa: E402
UsdLux.DomeLight.Define(world.stage, "/World/DomeLight").CreateIntensityAttr(1000.0)
if not HEADLESS:
    omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Stage Lights")
    # 화면 2개: 기본 뷰포트 = 전체 시점, 새 뷰포트 = 손목 카메라 시점 (Window > Viewport > Viewport 2 와 같음)
    from isaacsim.core.utils.viewports import set_camera_view
    from omni.kit.viewport.utility import create_viewport_window
    set_camera_view(eye=[1.3, 0.9, 0.9], target=[0.35, 0.0, 0.1], camera_prim_path="/OmniverseKit_Persp")
    create_viewport_window("Wrist Camera", width=640, height=480, position_x=1000, position_y=80, camera_path=CAMERA)
build_camera_graph()

params = task.get_params()
robot = world.scene.get_object(params["robot_name"])
fsm = PickPlaceFSM(params["arm"], params["finger"], params["mimic"], dt=1 / 60)

rclpy.init()
ros_node = ColorResultNode(fsm.on_color)
print(f"[ROS] 발행 /{IMAGE_TOPIC} ({IMG_W}x{IMG_H} rgb8), 구독 /{RESULT_TOPIC} (Int32: 1 파랑, 2 초록)", flush=True)
print(f"[장면] 1회차 큐브: {COLORS[task.color_id][0]}", flush=True)

world.play()
rounds, reset_needed = 0, False
while simulation_app.is_running():
    world.step(render=True)
    rclpy.spin_once(ros_node, timeout_sec=0.0)
    if world.is_stopped():
        reset_needed = True
        continue
    if not world.is_playing():
        continue
    if reset_needed:                         # GUI 에서 Stop -> Play 하면 처음부터
        world.reset()
        fsm.reset()
        reset_needed = False
        continue
    robot.apply_action(fsm.forward(task.get_observations()))
    if fsm.is_done():
        rounds += 1
        cid, xy = task.spawn()
        print(f"[장면] {rounds + 1}회차 큐브: {COLORS[cid][0]} at ({xy[0]:.3f}, {xy[1]:.3f})", flush=True)
        fsm.next_round()

ros_node.destroy_node()
rclpy.shutdown()
simulation_app.close()
