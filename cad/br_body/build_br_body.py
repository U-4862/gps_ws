#!/usr/bin/env python3
"""BR 概念车「车身」参数化重建（尺寸全部来自 BR概念车.STEP 实测）。

坐标（mm，沿用原文件）：X 横向 ±，Y 竖直向上，Z 纵向 +Z 朝前。
地面 y=-26，底盘板上表面 y=20。

    python3 build_br_body.py            # 生成 STEP / STL / 预览
    python3 build_br_body.py --check    # 只打印体积与包围盒
"""
from __future__ import annotations
import argparse
import cadquery as cq

# ------------------------------------------------------------------ 参数
FRAME_W, FRAME_L, FRAME_T = 575.0, 570.0, 20.0
FRAME_CORNER = 25.0                       # 四角 45° 切角
WELL_X = (102.5, 267.5)                   # |x| 范围（宽 165）
WELL_Z = [(-215.0, -72.0), (122.0, 265.0)]  # 两排（深 143）

WHEEL_R, WHEEL_W = 76.5, 35.0
WHEEL_Y, WHEEL_X, WHEEL_Z = 50.5, 210.0, 193.0
WHEEL_TILT = 49.1                          # 轮平面绕 Y 偏角（度）

BOX_W, BOX_T = 200.0, 20.0
BOX_Z0, BOX_Z1 = -235.0, 315.0
BOX_Y0, BOX_Y1 = 20.0, 720.0
TOP_Z0, TOP_Z1 = 85.0, 285.0

WING_Y = [278.59, 498.59]
WING_T, WING_X = 20.0, 405.0
WING_Z0, WING_Z1 = 285.0, 590.0

MAST_X, MAST_T = 305.0, 20.0
MAST_Z0, MAST_Z1 = 500.0, 745.0
MAST_Y0, MAST_Y1 = 467.0, 550.0


def box(x0, x1, y0, y1, z0, z1):
    return (cq.Workplane("XY", origin=(x0, y0, z0))
            .box(x1 - x0, y1 - y0, z1 - z0, centered=False))


def make_frame():
    f = box(-FRAME_W / 2, FRAME_W / 2, 0.0, FRAME_T, -FRAME_L / 2, FRAME_L / 2)
    # 四角切角（三角柱）
    c = FRAME_CORNER
    for sx in (-1, 1):
        for sz in (-1, 1):
            tri = (cq.Workplane("XY", origin=(sx * FRAME_W / 2, 0, -1))
                   .moveTo(0, sz * FRAME_L / 2)
                   .lineTo(-sx * (c + 1), sz * FRAME_L / 2)
                   .lineTo(0, sz * (FRAME_L / 2 - c - 1))
                   .close().extrude(FRAME_T + 2))
            f = f.cut(tri)
    # 四个轮舱口
    for z0, z1 in WELL_Z:
        for sx in (-1, 1):
            x0, x1 = sx * WELL_X[0], sx * WELL_X[1]
            f = f.cut(box(min(x0, x1), max(x0, x1), -1, FRAME_T + 1, z0, z1))
    return f


def make_wheel(sx, sz):
    w = (cq.Workplane("XZ").circle(WHEEL_R).extrude(WHEEL_W, both=True))
    hub = (cq.Workplane("XZ").circle(WHEEL_R * 0.42).extrude(WHEEL_W / 2 + 6, both=True))
    wheel = w.union(hub)
    wheel = wheel.rotate((0, 0, 0), (0, 1, 0), WHEEL_TILT)
    return wheel.translate((sx * WHEEL_X, WHEEL_Y, sz * WHEEL_Z))


def make_body():
    """中央箱：左右墙 + 前后墙 + 底板 + 顶部一块 200x200 板。"""
    walls = []
    hx = BOX_W / 2
    walls.append(box(-hx, -hx + BOX_T, BOX_Y0, BOX_Y1, BOX_Z0, BOX_Z1))   # 左墙
    walls.append(box(hx - BOX_T, hx, BOX_Y0, BOX_Y1, BOX_Z0, BOX_Z1))     # 右墙
    walls.append(box(-hx, hx, BOX_Y0, BOX_Y1, BOX_Z0, BOX_Z0 + BOX_T))    # 后墙
    walls.append(box(-hx, hx, BOX_Y0, BOX_Y1, BOX_Z1 - BOX_T, BOX_Z1))    # 前墙
    body = walls[0]
    for w in walls[1:]:
        body = body.union(w)
    body = body.union(box(-hx, hx, BOX_Y0, BOX_Y0 + BOX_T, BOX_Z0, BOX_Z1))  # 底板
    body = body.union(box(-hx, hx, BOX_Y1 - BOX_T, BOX_Y1, TOP_Z0, TOP_Z1))  # 顶板
    return body


def make_wing(y0):
    return box(-WING_X, WING_X, y0, y0 + WING_T, WING_Z0, WING_Z1)


def make_mast(sx):
    return box(sx * MAST_X - MAST_T / 2, sx * MAST_X + MAST_T / 2,
               MAST_Y0, MAST_Y1, MAST_Z0, MAST_Z1)


def build(export=True):
    parts = {
        "chassis_plate": make_frame(),
        "wheel_FL": make_wheel(-1, 1), "wheel_FR": make_wheel(1, 1),
        "wheel_RL": make_wheel(-1, -1), "wheel_RR": make_wheel(1, -1),
        "body": make_body(),
        "wing_low": make_wing(WING_Y[0]), "wing_high": make_wing(WING_Y[1]),
        "mast_L": make_mast(-1), "mast_R": make_mast(1),
    }
    if not export:
        return parts
    assy = cq.Assembly(name="BR_body_rebuild")
    for name, s in parts.items():
        col = cq.Color(0.22, 0.23, 0.26) if name.startswith("wheel") else cq.Color(0.70, 0.73, 0.78)
        assy.add(s, name=name, color=col)
    assy.save("BR_body_rebuild.step")
    cq.exporters.export(assy.toCompound(), "BR_body_rebuild.stl", tolerance=0.25)
    return parts


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    p = build(export=not a.check)
    vol = sum(s.val().Volume() for s in p.values()) / 1e6
    bb = cq.Compound.makeCompound([s.val() for s in p.values()]).BoundingBox()
    print(f"实体 {len(p)} 个 | 体积 {vol:.2f} L | 包围盒 "
          f"x[{bb.xmin:.0f},{bb.xmax:.0f}] y[{bb.zmin if False else bb.ymin:.0f},{bb.ymax:.0f}] "
          f"z[{bb.zmin:.0f},{bb.zmax:.0f}]")
