"""[L4 연습문제] 고개 젓는 로봇

홈 자세 [0, 0, 90, 0, 90, 0] deg 에서 시작해 joint_1 을 -45 deg <-> +45 deg 로 왕복한다.
    -45 deg (왼쪽) 로 갈 때 그리퍼 닫기 (0.9 rad)
    +45 deg (오른쪽) 로 갈 때 그리퍼 열기 (0.0 rad)
한쪽에 도착해야 반대쪽으로 출발하고, 도착할 때마다 프레임 번호를 출력한다.

실행: isaac_python L4_exercise_head_shake.py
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
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

ROBOT_USD = Path(__file__).resolve().parents[2] / "M0609" / "robot" / "m0609_rg2_d455.usd"  # isaacpjt/M0609/robot

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
robot = world.scene.add(SingleArticulation(prim_path="/World/m0609_rg2_d455", name="m0609"))
world.reset()

arm = [robot.get_dof_index(f"joint_{i}") for i in range(1, 7)]
finger = robot.get_dof_index("finger_joint")

# 홈 자세로 순간이동 (그리퍼 열림)
HOME_DEG = [0, 0, 90, 0, 90, 0]
home = np.zeros(robot.num_dof)
home[arm] = np.radians(HOME_DEG)
home[finger] = 0.0
robot.set_joint_positions(home)

# 왕복할 두 목표: (joint_1 각도 deg, 그리퍼 rad)
SIDES = [(-45.0, 0.9),   # 왼쪽: 그리퍼 닫기
         (45.0, 0.0)]    # 오른쪽: 그리퍼 열기
TOL_DEG = 1.0            # 목표와의 차이가 이 값 안이면 '도착'


def send_target(side):
    """side 번째 목표를 모터 목표로 한 번 보낸다 (모터가 도착할 때까지 알아서 움직임)"""
    j1_deg, grip = SIDES[side]
    target = home.copy()
    target[arm[0]] = np.radians(j1_deg)
    target[finger] = grip
    robot.apply_action(ArticulationAction(joint_positions=target))


# ============================================================
# 3. 메인 루프
# ============================================================
START_FRAME = 100  # 홈 자세로 잠깐 서 있다가 이 프레임에 왼쪽(-45 deg)으로 출발
side = 0

frame = 0
while simulation_app.is_running():
    world.step(render=True)
    frame += 1
    if frame == START_FRAME:
        send_target(side)
    if frame < START_FRAME:
        continue

    q = robot.get_joint_positions()
    j1_deg = np.degrees(q[arm[0]])
    goal_deg = SIDES[side][0]
    if abs(j1_deg - goal_deg) < TOL_DEG:  # 도착 판정
        print(f"{frame} 프레임 | joint_1 {j1_deg:5.1f} deg, {goal_deg:.0f} deg 도착")
        side = 1 - side                     # 반대쪽으로
        send_target(side)

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
