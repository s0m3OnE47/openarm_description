"""Rebuild V1 secondary collision surfaces from the adjacent millimetre STL drawings.

Run with python3 and VTK. Preserve the primary collision meshes. The extra
surface follows small features that some simplified meshes omit.
"""
from pathlib import Path

from vtkmodules.vtkFiltersCore import vtkQuadricDecimation
from vtkmodules.vtkIOGeometry import vtkSTLReader, vtkSTLWriter


def build(source: Path, out: Path) -> None:
    for index in (2, 3, 4, 5):
        name = f"link{index}"
        reader = vtkSTLReader()
        reader.SetFileName(str(source / f"{name}.stl"))
        reader.Update()
        original = reader.GetOutput().GetNumberOfCells()
        if original < 12000:
            raise ValueError(
                f"Check the source coordinate system and detail of {name}")
        surface = vtkQuadricDecimation()
        surface.SetInputConnection(reader.GetOutputPort())
        surface.SetTargetReduction(1 - 12000 / original)
        surface.VolumePreservationOn()
        surface.Update()
        writer = vtkSTLWriter()
        writer.SetInputConnection(surface.GetOutputPort())
        writer.SetFileName(str(out / f"{name}_surface.stl"))
        writer.SetFileTypeToBinary()
        if not writer.Write():
            raise RuntimeError(f"Failed to create {name} surface")
        print(name, original, surface.GetOutput().GetNumberOfCells())


if __name__ == "__main__":
    folder = Path(__file__).resolve().parent
    build(folder.parent / "visual", folder)
