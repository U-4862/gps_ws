#!/usr/bin/env python3
"""把 BR概念车.STEP 重建成可用模型：几何 1:1 保留，补全对称轮子，定向、命名、出图。

为什么要补轮子：原文件只有 2 个轮子（+X 侧两个角），另两个角只有轮舱口。
为什么只做刚体变换不改几何：这是别人给的概念件，重画会丢掉设计师的意图；
要“能改尺寸”的版本用同目录的 build_br_body.py（简化参数化版）。

输出
    BR_body_remaster.step    装配体：chassis / body / wheel_1..4 / plate_1..2
    BR_body_remaster.stl     三角化（仿真/3D 打印用）
    chassis_plate.dxf        底盘板 1:1 平面图（激光切割/放样）
"""
from __future__ import annotations
import json
import numpy as np
import cadquery as cq
from OCP.STEPControl import STEPControl_Reader
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID, TopAbs_FACE
from OCP.TopoDS import TopoDS
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

SRC = "/home/w/Downloads/BR概念车.STEP"
GROUND_Y = -26.0          # 原文件里轮胎最低点，重定原点后落在 y=0


def load_solids(path):
    r = STEPControl_Reader(); r.ReadFile(path); r.TransferRoots()
    out = []
    ex = TopExp_Explorer(r.OneShape(), TopAbs_SOLID)
    while ex.More():
        out.append(cq.Shape.cast(TopoDS.Solid_s(ex.Current())))
        ex.Next()
    return out


def wheel_radius(shape):
    ex = TopExp_Explorer(shape.wrapped, TopAbs_FACE)
    while ex.More():
        f = TopoDS.Face_s(ex.Current())
        ad = BRepAdaptor_Surface(f)
        if ad.GetType() == GeomAbs_Cylinder:
            return ad.Cylinder().Radius()
        ex.Next()
    return None


def bbox(shape):
    b = shape.BoundingBox()
    return dict(x=(b.xmin, b.xmax), y=(b.ymin, b.ymax), z=(b.zmin, b.zmax),
                vol=shape.Volume() / 1e6)


def main():
    solids = load_solids(SRC)
    info = [(s, bbox(s), wheel_radius(s)) for s in solids]
    body = max(info, key=lambda t: t[1]["vol"])[0]
    wheels = [s for s, b, r in info if r and 60 < r < 90 and b["vol"] < 3.0]
    plates = [s for s, b, r in info if s not in wheels and s is not body]

    # 1) 补全：把已有轮子绕 X=0 镜像，凑齐 4 个
    extra = []
    for w in wheels:
        bb = w.BoundingBox()
        if bb.xmin > 1:                       # 只镜像 +X 侧
            extra.append(w.mirror("YZ"))
    all_wheels = wheels + extra

    # 2) 统一到“地面 y=0、X 居中、+Z 朝前”
    def place(s):
        return s.translate((0, -GROUND_Y, 0))

    assy = cq.Assembly(name="BR_body_remaster")
    parts = {}
    parts["chassis_body"] = place(body)
    for i, w in enumerate(sorted(all_wheels, key=lambda s: (s.Center().x, s.Center().z)), 1):
        parts[f"wheel_{i}"] = place(w)
    for i, p in enumerate(plates, 1):
        parts[f"plate_{i}"] = place(p)

    for name, s in parts.items():
        col = cq.Color(0.20, 0.21, 0.24) if name.startswith("wheel") else cq.Color(0.70, 0.73, 0.78)
        assy.add(s, name=name, color=col)

    assy.save("BR_body_remaster.step")
    comp = assy.toCompound()
    cq.exporters.export(comp, "BR_body_remaster.stl", tolerance=0.25)

    # 3) 底盘板平面图（取 y≈0..20 的那块）
    chassis = parts["chassis_body"]
    bb = chassis.BoundingBox()
    slab = cq.Workplane("XY", origin=(-600, 0, -600)).box(1200, 20, 1200, centered=False)
    plate = chassis.intersect(slab.val())                     # 只留 0..20 的底板
    try:
        cq.exporters.export(plate, "chassis_plate.dxf")
    except Exception as e:                      # DXF 导出非必需
        print("[warn] DXF 导出失败：", e)

    # 4) 报告
    rep = {k: dict(x=[round(v, 1) for v in b["x"]], y=[round(v, 1) for v in b["y"]],
                   z=[round(v, 1) for v in b["z"]], vol=round(b["vol"], 2))
           for k, b in [(n, bbox(s)) for n, s in parts.items()]}
    rep["_meta"] = dict(src=SRC, added_wheels=len(extra),
                        total_vol_L=round(sum(p["vol"] for p in rep.values()), 2))
    json.dump(rep, open("BR_body_remaster_report.json", "w"), indent=2, ensure_ascii=False)
    print(json.dumps(rep["_meta"], ensure_ascii=False))
    for k, v in rep.items():
        if k != "_meta":
            print(f"  {k:14s} x{v['x']} y{v['y']} z{v['z']}  {v['vol']:.2f} L")


if __name__ == "__main__":
    main()
