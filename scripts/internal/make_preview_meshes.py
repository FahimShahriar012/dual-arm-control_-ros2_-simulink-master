#!/usr/bin/env python3
"""Generate lightweight preview meshes for the transfer workbench.

The interactive preview cannot draw the full visual STL set every frame,
so each visual link is decimated with VTK and cached as a small binary STL.
Run only when the source meshes change.
"""
from pathlib import Path

import vtk

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "models" / "meshes" / "visual"
TARGET = ROOT / "models" / "meshes" / "preview"
TRIANGLES = {
    "base_link": 480,
    "arm": 220,
    "gripper_base": 200,
    "finger": 150,
}
LINKS = (
    ["base_link"]
    + [f"{side}_j{i}_link" for side in ("left", "right") for i in range(1, 7)]
    + [f"{side}_gripper_base" for side in ("left", "right")]
    + [f"{side}_finger_{i}" for side in ("left", "right") for i in (1, 2)]
)


def triangle_budget(name):
    if name == "base_link":
        return TRIANGLES["base_link"]
    if "gripper_base" in name:
        return TRIANGLES["gripper_base"]
    if "finger" in name:
        return TRIANGLES["finger"]
    return TRIANGLES["arm"]


def decimate(source, triangles):
    reader = vtk.vtkSTLReader()
    reader.SetFileName(str(source))
    reader.Update()
    mesh = reader.GetOutput()
    count = mesh.GetNumberOfCells()
    if count <= triangles:
        return mesh
    decimate = vtk.vtkQuadricDecimation()
    decimate.SetInputData(mesh)
    decimate.SetTargetReduction(max(0.0, 1.0 - triangles / count))
    decimate.Update()
    return decimate.GetOutput()


def main():
    TARGET.mkdir(parents=True, exist_ok=True)
    total = 0
    for name in LINKS:
        source = SOURCE / f"{name}.stl"
        if not source.exists():
            raise FileNotFoundError(source)
        mesh = decimate(source, triangle_budget(name))
        writer = vtk.vtkSTLWriter()
        writer.SetFileName(str(TARGET / f"{name}.stl"))
        writer.SetInputData(mesh)
        writer.SetFileTypeToBinary()
        writer.Write()
        total += mesh.GetNumberOfCells()
        print(f"{name:20s} {mesh.GetNumberOfCells():4d} triangles")
    print(f"total {total} triangles -> {TARGET}")


if __name__ == "__main__":
    main()
