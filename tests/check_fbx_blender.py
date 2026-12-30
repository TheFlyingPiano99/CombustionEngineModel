"""Optional check that an independent FBX importer sees the stock simulation data."""

from pathlib import Path
import sys

import bpy


def check_model(path):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    result = bpy.ops.import_scene.fbx(filepath=str(path), colors_type="LINEAR", use_custom_props=True)
    if "FINISHED" not in result or not bpy.data.objects:
        raise ValueError(f"{path}: no objects imported")
    faces = 0
    for obj in bpy.data.objects:
        label = f"{path}/{obj.name}"
        if obj.type != "MESH" or obj.get("SimulationPart") != obj.name:
            raise ValueError(f"{label}: expected a mesh with a matching SimulationPart tag")
        if "Paint" not in obj.data.color_attributes or "ShaderAndBinding" not in obj.data.uv_layers:
            raise ValueError(f"{label}: missing paint or simulation bindings")
        if not obj.data.polygons:
            raise ValueError(f"{label}: empty mesh")
        if path.name == "launch.fbx" and obj.name == "Hull" and abs(obj.dimensions.x - 4.4) > 0.0001:
            raise ValueError(f"{label}: expected a 4.4 m hull, got {obj.dimensions.x} m")
        faces += len(obj.data.polygons)
    return len(bpy.data.objects), faces


if __name__ == "__main__":
    if not bpy.app.background:
        raise RuntimeError("Run this test in a separate Blender process with --background")
    directory = Path(__file__).resolve().parents[1] / "assets" / "models"
    if "--" in sys.argv:
        directory = Path(sys.argv[sys.argv.index("--") + 1]).resolve()
    files = sorted(directory.rglob("*.fbx"))
    if not files:
        raise ValueError(f"{directory}: no FBX files")
    meshes = polygons = 0
    for path in files:
        count, faces = check_model(path)
        meshes += count
        polygons += faces
    print(f"Verified {len(files)} FBX files, {meshes} meshes and {polygons} polygons in Blender")
