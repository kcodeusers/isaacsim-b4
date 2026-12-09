"""[L5 연습문제] 고개 젓는 로봇 + Stop -> Play 처리

L4 연습문제(joint_1 -45 <-> +45 deg 왕복, 왼쪽 그리퍼 닫기 / 오른쪽 열기)에 표준 메인 루프를 넣어
Stop -> Play 하면 홈 자세에서 처음 실행과 같은 순서로 다시 시작한다.

    고치기 전 오류: Stop 후 Play 하면 robot.get_joint_positions() 가 None
                    -> np.degrees(None[...]) 에서 TypeError (물리 데이터가 Stop 때 지워짐)
    해결: reset_needed 패턴 + world.reset() + 내 변수(side) 와 홈 자세·첫 목표를 다시 설정

실행: isaac_python L5_main_loop_quiz.py
"""
from pathlib import Path

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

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

home = np.zeros(robot.num_dof)
home[arm] = np.radians([0, 0, 90, 0, 90, 0])
home[finger] = 0.0

SIDES = [(-45.0, 0.9),   # 왼쪽: 그리퍼 닫기
         (45.0, 0.0)]    # 오른쪽: 그리퍼 열기
TOL_DEG = 1.0


def send_target(side):
    j1_deg, grip = SIDES[side]
    target = home.copy()
    target[arm[0]] = np.radians(j1_deg)
    target[finger] = grip
    robot.apply_action(ArticulationAction(joint_positions=target))


def start_motion():
    """처음 실행과 Stop -> Play 후에 똑같이 부르는 시작 함수"""
    robot.set_joint_positions(home)  # 홈 자세로 순간이동 (모터 목표도 같이 홈)
    send_target(0)                   # 왼쪽(-45 deg)으로 출발
    return 0                         # side 초기값


side = start_motion()
reset_needed = False

while simulation_app.is_running():
    world.step(render=True)

    if world.is_stopped() and not reset_needed:
        reset_needed = True

    if world.is_playing():
        if reset_needed:
            world.reset()          # 장면(관절·시간)만 처음으로
            side = start_motion()  # 내 변수·모터 목표는 직접 처음으로
            reset_needed = False
            print("reset 완료: 홈 자세에서 처음부터 다시 시작", flush=True)

        q = robot.get_joint_positions()
        j1_deg = np.degrees(q[arm[0]])
        goal_deg = SIDES[side][0]
        if abs(j1_deg - goal_deg) < TOL_DEG:
            print(f"시각 {world.current_time:.2f} s | joint_1 {j1_deg:5.1f} deg, {goal_deg:.0f} deg 도착", flush=True)
            side = 1 - side
            send_target(side)

simulation_app.close()
