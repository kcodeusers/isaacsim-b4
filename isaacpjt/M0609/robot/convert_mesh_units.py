"""메시 단위를 mm → m 로 변환 (URDF 의 scale="0.001 ..." 을 없애기 위함).

- m0609/meshes/*/*.dae : positions 배열 값과 <matrix> 의 이동 성분(3, 7, 11번)에 0.001 곱함
- rg2/meshes/*/*.stl   : trimesh 로 읽어 0.001 배 한 뒤 다시 저장
한 번만 실행할 것 (두 번 돌리면 또 작아짐).
"""
import glob
import re

import trimesh

SCALE = 0.001


def fmt(v):
    return f"{v:.9g}"


def scale_dae(path):
    text = open(path, encoding="utf-8").read()

    def pos(m):
        nums = " ".join(fmt(float(x) * SCALE) for x in m.group(2).split())
        return m.group(1) + nums + m.group(3)

    text = re.sub(r'(<float_array id="[^"]*positions-array"[^>]*>)([^<]*)(</float_array>)', pos, text)

    def mat(m):
        v = [float(x) for x in m.group(2).split()]
        for i in (3, 7, 11):
            v[i] *= SCALE
        return m.group(1) + " ".join(fmt(x) for x in v) + m.group(3)

    text = re.sub(r'(<matrix[^>]*>)([^<]*)(</matrix>)', mat, text)
    open(path, "w", encoding="utf-8").write(text)
    print(f"{path}")


def scale_stl(path):
    mesh = trimesh.load(path, force="mesh")
    mesh.apply_scale(SCALE)
    mesh.export(path)
    print(f"{path} {mesh.extents.round(4)}")


for p in sorted(glob.glob("m0609/meshes/*/*.dae")):
    scale_dae(p)
for p in sorted(glob.glob("rg2/meshes/*/*.stl")):
    scale_stl(p)
