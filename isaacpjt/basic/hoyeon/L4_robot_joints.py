"""[L4 예제] M0609 로봇 불러오기와 관절 제어

실행: isaac_python L4_robot_joints.py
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

ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"  # isaacpjt/M0609/robot

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
# 조명: 화면 위 Lighting 메뉴에서 "Default" 를 고른 것과 같다
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

# (가) 로봇 USD 참조: 파일의 기본 prim(로봇)을 /World/m0609_rg2_d455 에 넣는다
add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
robot = world.scene.add(SingleArticulation(prim_path="/World/m0609_rg2_d455", name="m0609"))
world.reset()  # reset 후에 관절 정보를 읽을 수 있다

# (나) 관절 정보
print("관절 개수:", robot.num_dof)
for index, name in enumerate(robot.dof_names):
    print(f"  {index:2d} {name}")
arm = [robot.get_dof_index(f"joint_{i}") for i in range(1, 7)]
finger = robot.get_dof_index("finger_joint")
print("arm (팔 관절 6개가 관절 배열의 몇 번째인지):", arm)
print("finger (그리퍼가 관절 배열의 몇 번째인지):", finger)

# (다) 순간이동: joint_1 45 deg, 그리퍼 열기
start = np.zeros(robot.num_dof)
start[arm] = np.radians([45, 0, 90, 0, 90, 0])  # 팔
start[finger] = 0.0                             # 그리퍼 열기 (0.0 rad)
print("순간이동 명령 start (관절 12개, rad):", np.round(start, 3).tolist())
robot.set_joint_positions(start)
q = robot.get_joint_positions()
print(f"순간이동 후 | joint_1 {np.degrees(q[arm[0]]):6.1f} deg | 그리퍼 {abs(q[finger]):.2f} rad")


# ============================================================
# 3. 메인 루프: 고개 젓기 (-45 <-> +45)
# ============================================================
TOL = np.radians(1.0)          # 1 deg 이내면 도착으로 판정
HOME = np.radians([0, 0, 90, 0, 90, 0])

def send_goal(deg):
    target = np.zeros(robot.num_dof)
    target[arm] = HOME
    target[arm[0]] = np.radians(deg)                 # joint_1만 좌우
    target[finger] = 0.9 if deg < 0 else 0.0         # 왼쪽: 닫기, 오른쪽: 열기
    robot.apply_action(ArticulationAction(joint_positions=target))

goal_deg = -45                 # 처음엔 왼쪽으로 출발
send_goal(goal_deg)

frame = 0
while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    q = robot.get_joint_positions()
    j1 = q[arm[0]]
    if abs(j1 - np.radians(goal_deg)) < TOL:          # 도착 확인
        print(f"{frame} 프레임 | joint_1 {np.degrees(j1):6.1f} deg, {goal_deg} deg 도착")
        goal_deg = -goal_deg                           # 반대쪽으로
        send_goal(goal_deg)

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()