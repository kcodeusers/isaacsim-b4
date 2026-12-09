"""[L6 연습] 큐브를 바라보는 로봇 (Task 와 Controller 만 바꾼다)

실행: isaac_python L6_task_controller_quiz.py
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
from isaacsim.core.api import World
from isaacsim.core.api.controllers import BaseController
from isaacsim.core.api.objects import DynamicCuboid
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
HOME_DEG = [0, 0, 90, 0, 90, 0]
CUBE_SIZE = 0.0515                                     # 한 변 (m)
CUBE_START = np.array([0.45, 0.2, CUBE_SIZE / 2])      # 바닥 위 (중심 높이 약 0.026 m)
PRINT_EVERY = 60                                       # 몇 프레임마다 출력할지


# ------------------------------------------------------------
# (가) Task: 장면(바닥 + M0609 + 파란 큐브) + 시작 자세 + 관측값
# ------------------------------------------------------------
class RobotEnvTask(BaseTask):
    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        scene.add_default_ground_plane()
        add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
        self._robot = scene.add(SingleArticulation(prim_path="/World/m0609_rg2_d455", name="m0609"))
        self._task_objects[self._robot.name] = self._robot
        # [추가] 파란 큐브: 물리가 있는 상자라 마우스로 옮기면 그 자리에 놓인다
        self._cube = scene.add(
            DynamicCuboid(
                prim_path="/World/cube",
                name="cube",
                position=CUBE_START,
                size=CUBE_SIZE,
                color=np.array([0.0, 0.0, 1.0]),
            )
        )
        self._task_objects[self._cube.name] = self._cube

    def post_reset(self):
        home = np.zeros(self._robot.num_dof)
        for name, angle in zip(ARM_JOINTS, np.radians(HOME_DEG)):
            home[self._robot.get_dof_index(name)] = angle
        self._robot.set_joint_positions(home)
        # 큐브는 scene.add 할 때 위치가 기본 상태로 저장돼서, reset 하면 자동으로 처음 자리로 간다

    def get_observations(self):
        cube_position, _ = self._cube.get_world_pose()  # (위치, 방향) 중 위치만
        return {
            self._robot.name: {"joint_positions": self._robot.get_joint_positions()},
            self._cube.name: {"position": cube_position},  # [추가] 큐브 위치
        }

    def get_params(self):
        return {
            "robot_name": {"value": self._robot.name},
            "cube_name": {"value": self._cube.name},  # [추가]
        }


# ------------------------------------------------------------
# (나) Controller: 큐브 위치 -> joint_1 각도
# ------------------------------------------------------------
class LookAtCubeController(BaseController):
    """로봇(원점)에서 본 큐브 방향 각도로 joint_1 만 돌린다. 나머지는 홈 자세"""

    def __init__(self, name, arm_indices):
        super().__init__(name)
        self._arm_indices = arm_indices
        self.reset()

    def reset(self):
        self.goal_deg = 0.0  # 기억하는 값은 마지막으로 계산한 목표 각도뿐

    def forward(self, cube_position):
        x, y = cube_position[0], cube_position[1]
        self.goal_deg = np.degrees(np.arctan2(y, x))  # 원점에서 (x, y) 를 보는 각도
        goal_arm = np.radians(HOME_DEG)
        goal_arm[0] = np.radians(self.goal_deg)
        return ArticulationAction(joint_positions=goal_arm, joint_indices=self._arm_indices)


# ------------------------------------------------------------
# (다) 등록과 준비
# ------------------------------------------------------------
world = World(stage_units_in_meters=1.0)
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")
task = RobotEnvTask(name="robot_env")
world.add_task(task)
world.reset()

params = task.get_params()
robot_name = params["robot_name"]["value"]
cube_name = params["cube_name"]["value"]
robot = world.scene.get_object(robot_name)
arm = [robot.get_dof_index(name) for name in ARM_JOINTS]
controller = LookAtCubeController("look_at_cube", arm_indices=arm)

# ============================================================
# 3. 메인 루프 (예제와 같은 구조)
# ============================================================
reset_needed = False
frame = 0
while simulation_app.is_running():
    world.step(render=True)

    # 1) Stop 감지
    if world.is_stopped() and not reset_needed:
        reset_needed = True
    if world.is_playing():
        # 2) Stop 다음 첫 Play: 장면, 컨트롤러, 프레임 수를 처음으로
        if reset_needed:
            world.reset()
            controller.reset()
            frame = 0
            reset_needed = False
            print("reset 완료: 처음부터 다시 시작")
        frame += 1
        # 3) 관측 (Task)
        observations = world.get_observations()
        cube_position = observations[cube_name]["position"]
        current_arm = observations[robot_name]["joint_positions"][arm]
        # 4) 계산 (Controller)
        action = controller.forward(cube_position)
        # 5) 명령
        robot.apply_action(action)

        if frame % PRINT_EVERY == 0:
            print(
                f"{frame} 프레임 | 큐브 x {cube_position[0]:5.2f} y {cube_position[1]:5.2f} m"
                f" | joint_1 {np.degrees(current_arm[0]):6.1f} deg"
            )

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()