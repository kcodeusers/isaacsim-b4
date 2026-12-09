from isaacsim import SimulationApp
simulation_app = SimulationApp({'headless': False})

import numpy as np
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCone, VisualCone
from isaacsim.core.utils.rotations import euler_angles_to_quat, quat_to_euler_angles

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
omni.kit.commands.execute('SetLightingMenuModeCommand', lighting_mode='Default')

red = world.scene.add(
DynamicCone(
prim_path='/World/Red', name='red',
position=np.array([0.4, 0.0, 0.5]),
orientation=euler_angles_to_quat(np.array([60, 0, 0]), degrees=True), # x축 60도
radius=0.05, height=0.15, color=np.array([1.0, 0, 0]),
)
)
yellow = world.scene.add(
VisualCone(
prim_path='/World/Yellow', name='yellow',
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
