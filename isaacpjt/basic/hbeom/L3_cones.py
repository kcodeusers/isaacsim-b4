"""[L3 연습문제] 원뿔 두 개 — 추가, 위치·자세 복사, 각도 출력

1. red  : DynamicCone, (0.4, 0, 0.5), x축 60도 기울임, 반지름 0.05 m, 높이 0.15 m -> 떨어져서 넘어짐
   yellow: VisualCone,  (0.4, 0, 0.8), 같은 크기 -> 물리 없이 떠 있음
2. 매 프레임 yellow 가 red 보다 0.3 m 위에서 같은 자세로 따라감 (실행 중 red 를 잡아 던져도 따라감)
3. 60 프레임마다 red 위치와 각도(deg) 출력
   - 넘어진 뒤 x 각도 108.4 deg = 90 + 원뿔 반각 atan(0.05 / 0.15) = 90 + 18.4

실행: isaac_python L3_cones.py
"""
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import numpy as np
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCone, VisualCone
from isaacsim.core.utils.rotations import euler_angles_to_quat, quat_to_euler_angles

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

red = world.scene.add(
    DynamicCone(
        prim_path="/World/Red", name="red",
        position=np.array([0.4, 0.0, 0.5]),
        orientation=euler_angles_to_quat(np.array([60, 0, 0]), degrees=True),  # x축 60도
        radius=0.05, height=0.15, color=np.array([1.0, 0, 0]),
    )
)
yellow = world.scene.add(
    VisualCone(
        prim_path="/World/Yellow", name="yellow",
        position=np.array([0.4, 0.0, 0.8]),
        radius=0.05, height=0.15, color=np.array([1.0, 1.0, 0]),
    )
)
world.reset()

frame = 0
while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    # 2. 위치, 자세 복사: red 보다 0.3 m 위에서 같은 자세
    red_pos, red_ori = red.get_world_pose()
    yellow.set_world_pose(position=red_pos + np.array([0, 0, 0.3]), orientation=red_ori)

    # 3. 60 프레임마다 red 위치와 각도 출력
    if frame % 60 == 0:
        red_angles = quat_to_euler_angles(red_ori, degrees=True)
        print(f"{frame} 프레임 | red 위치 {np.round(red_pos, 3)} | 각도(deg) {np.round(red_angles, 1)}")

simulation_app.close()
