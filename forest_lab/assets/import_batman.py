"""Convert the attributed CVRxEarth Batman blend into the runtime OBJ + rig.

Run with Blender's bundled Python (or the bpy wheel):
  blender --background --factory-startup --python import_batman.py
The original file and palette are in source/. No downloaded code is executed.
"""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import sys

import bpy
from mathutils import Matrix, Vector

ROOT = Path(__file__).resolve().parent
PARTS = ("body", "head", "arm_l", "arm_r", "thigh_l", "thigh_r",
         "shin_l", "shin_r", "foot_l", "foot_r", "cape")
OBJECT_RATIOS = {"Armor": .82, "Armor.001": .20, "Armor.002": .20,
                 "Belt": .90, "Cape": .13, "Face": 1.0}


def runtime_part(name):
    if name.startswith("Cape"):
        return "cape"
    # Runtime left/right are the negative/positive X sides of the front view.
    for source, side in (("Right", "l"), ("Left", "r")):
        if source + "UpLeg" in name:
            return "thigh_" + side
        if source + "Leg" in name:
            return "shin_" + side
        if source + "Foot" in name or source + "Toe" in name:
            return "foot_" + side
        if any(source + p in name for p in ("Arm", "ForeArm", "Hand")):
            return "arm_" + side
    return "head" if "Head" in name or "Neck" in name else "body"


def srgb(value):
    return 12.92 * value if value <= .0031308 else 1.055 * value ** (1 / 2.4) - .055


def main():
    args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=ROOT / "source/Batman2022.blend")
    parser.add_argument("--output", type=Path, default=ROOT)
    opt = parser.parse_args(args)
    bpy.context.preferences.filepaths.use_scripts_auto_execute = False
    bpy.ops.wm.open_mainfile(filepath=str(opt.source), load_ui=False, use_scripts=False)
    armature = bpy.data.objects["Armature"]
    # Read the rest mesh rather than evaluating the downloaded scene's rig drivers.
    basis = Matrix(((1, 0, 0), (0, 0, 1), (0, -1, 0)))
    scale = 1.85 / 2.0117

    def converted(p):
        return (basis @ p) * scale

    def joint(name):
        return converted(armature.matrix_world @ armature.data.bones["mixamorig:" + name].head_local)

    source_pivots = {"body": Vector((0, 0, 0)), "head": joint("Neck")}
    pivots = dict(source_pivots)
    bind = {p: Matrix.Identity(4) for p in PARTS}
    for source, side in (("Right", "l"), ("Left", "r")):
        arm, hip, knee, ankle = (joint(source + name) for name in ("Arm", "UpLeg", "Leg", "Foot"))
        source_pivots.update({"arm_" + side: arm, "thigh_" + side: hip,
                              "shin_" + side: knee, "foot_" + side: ankle})
        pivots["arm_" + side] = arm.copy()
        pivots["thigh_" + side] = hip.copy()
        pivots["shin_" + side] = hip + Vector((0, -(knee - hip).length, 0))
        pivots["foot_" + side] = pivots["shin_" + side] + Vector((0, -(ankle - knee).length, 0))
        # Bring the A-pose arms down and straighten the slightly splayed legs.
        arm_tail = converted(armature.matrix_world @ armature.data.bones["mixamorig:" + source + "Arm"].tail_local)
        sign = -1 if side == "l" else 1
        directions = {"arm_" + side: ((arm_tail - arm), Vector((sign * .27, -.963, 0))),
                      "thigh_" + side: ((knee - hip), Vector((0, -1, 0))),
                      "shin_" + side: ((ankle - knee), Vector((0, -1, 0)))}
        for part, (old, new) in directions.items():
            rotation = old.normalized().rotation_difference(new.normalized()).to_matrix().to_4x4()
            bind[part] = Matrix.Translation(pivots[part]) @ rotation @ Matrix.Translation(-source_pivots[part])
        part = "foot_" + side
        bind[part] = Matrix.Translation(pivots[part] - source_pivots[part])
    cape_armature = bpy.data.objects["Armature.001"]
    pivots["cape"] = converted(cape_armature.matrix_world @ cape_armature.data.bones["Cape1"].head_local)

    image = bpy.data.images["the_batman.png"]
    image.filepath = str(opt.source.parent / "the_batman.png")
    if not image.has_data:
        image.reload()
    pixels, width, height = list(image.pixels), *image.size
    palette, positions, influences, triangles = {}, [], [], []
    source_counts, output_counts = {}, {}

    def face_color(obj, poly):
        material = obj.data.materials[poly.material_index]
        image_nodes = [n for n in material.node_tree.nodes if n.type == "TEX_IMAGE"] if material.node_tree else []
        if image_nodes and obj.data.uv_layers.active:
            uv = sum((obj.data.uv_layers.active.data[i].uv for i in poly.loop_indices), Vector((0, 0))) / len(poly.loop_indices)
            x, y = min(width - 1, int((uv.x % 1) * width)), min(height - 1, int((uv.y % 1) * height))
            rgb = pixels[(y * width + x) * 4:(y * width + x) * 4 + 3]
            # Image.pixels holds this palette's encoded PNG samples; Kd uses
            # those display colors directly, avoiding a second gamma lift.
            return tuple(max(0, min(255, round(v * 255))) for v in rgb)
        else:
            bsdf = next((n for n in material.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None) if material.node_tree else None
            rgb = bsdf.inputs["Base Color"].default_value[:3] if bsdf else material.diffuse_color[:3]
        return tuple(max(0, min(255, round(srgb(v) * 255))) for v in rgb)

    for name, ratio in OBJECT_RATIOS.items():
        obj = bpy.data.objects[name]
        obj.data = obj.data.copy()
        obj.data.calc_loop_triangles()
        source_counts[name] = len(obj.data.loop_triangles)
        colors = [face_color(obj, p) for p in obj.data.polygons]
        obj.data.materials.clear()
        local_colors = sorted(set(colors))
        for rgb in local_colors:
            material = bpy.data.materials.new("palette_" + "_".join(map(str, rgb)))
            material.diffuse_color = (*[v / 255 for v in rgb], 1)
            obj.data.materials.append(material)
            palette[rgb] = "color_" + "_".join(map(str, rgb))
        for poly, rgb in zip(obj.data.polygons, colors):
            poly.material_index = local_colors.index(rgb)
        obj.modifiers.clear()
        if ratio < 1:
            bpy.context.view_layer.objects.active = obj
            obj.select_set(True)
            modifier = obj.modifiers.new("Runtime triangle budget", "DECIMATE")
            modifier.ratio = ratio
            modifier.use_collapse_triangulate = True
            bpy.ops.object.modifier_apply(modifier=modifier.name)
            obj.select_set(False)
        obj.data.calc_loop_triangles()
        output_counts[name] = len(obj.data.loop_triangles)
        offset = len(positions)
        for vertex in obj.data.vertices:
            weights = defaultdict(float)
            if name == "Cape":
                weights["cape"] = 1
            else:
                for group in vertex.groups:
                    weights[runtime_part(obj.vertex_groups[group.group].name)] += group.weight
            if not weights:
                weights["body"] = 1
            top = sorted(((p, w) for p, w in weights.items() if w > 1e-5), key=lambda pair: (-pair[1], PARTS.index(pair[0])))[:4]
            total = sum(w for _, w in top)
            top = [(p, w / total) for p, w in top]
            point = converted(obj.matrix_world @ vertex.co)
            point = sum((bind[p] @ point * w for p, w in top), Vector((0, 0, 0)))
            if name == "Cape":
                # The downloaded cape extends below the soles; keep its collar
                # and pleats, but shorten the hem so it clears walking feet.
                point.y = .17 + (point.y + .072) * (pivots["cape"].y - .17) / (pivots["cape"].y + .072)
            positions.append(point)
            influences.append(top)
        for tri in obj.data.loop_triangles:
            ids = [offset + i for i in tri.vertices]
            a, b, c = [positions[i] for i in ids]
            if (b - a).cross(c - a).length_squared < 1e-13:
                continue
            group_weights = Counter()
            for i in ids:
                for part, weight in influences[i]:
                    group_weights[part] += weight
            part = max(group_weights, key=group_weights.get)
            rgb = local_colors[tri.material_index]
            triangles.append((part, palette[rgb], ids))

    floor = min(v.y for v in positions)
    center_x = joint("Hips").x
    center_z = joint("Hips").z
    shift = Vector((-center_x, -floor, -center_z))
    positions = [v + shift for v in positions]
    pivots = {p: v + shift for p, v in pivots.items()}
    pivots["body"] = Vector((0, 0, 0))
    counts = Counter(part for part, _, _ in triangles)
    if set(counts) != set(PARTS) or len(triangles) > 6000:
        raise ValueError(f"Bad runtime budget/groups: {len(triangles)}, {counts}")
    out = opt.output
    out.mkdir(parents=True, exist_ok=True)
    rows = ["# Low poly batman from THE BATMAN, CVRxEarth / Immfs.1998, CC BY 4.0",
            "# Converted from source/Batman2022.blend by import_batman.py; see batman-source.txt",
            "# forest-patrol: skinning-v1",
            "mtllib batman.mtl"]
    rows += ["v " + " ".join(f"{c:.7f}" for c in v) for v in positions]
    for part in PARTS:
        rows.append("g " + part)
        last_material = None
        for group, material, ids in triangles:
            if group != part:
                continue
            if material != last_material:
                rows.append("usemtl " + material)
                last_material = material
            rows.append("f " + " ".join(str(i + 1) for i in ids))
    (out / "batman.obj").write_text("\n".join(rows) + "\n", encoding="utf-8")
    (out / "batman.mtl").write_text("\n\n".join(
        "newmtl " + palette[rgb] + "\nKd " + " ".join(f"{c/255:.7f}" for c in rgb)
        for rgb in sorted(palette)) + "\n", encoding="utf-8")
    rig = ["version 1", "# Rest pivots and up to four normalized weights per OBJ position."]
    rig += ["pivot " + p + " " + " ".join(f"{c:.7f}" for c in pivots[p]) for p in PARTS]
    rig += ["weight " + str(i + 1) + " " + " ".join(f"{p} {w:.7f}" for p, w in weights)
            for i, weights in enumerate(influences)]
    (out / "batman.rig").write_text("\n".join(rig) + "\n", encoding="utf-8")
    report = {"source_sha256": hashlib.sha256(opt.source.read_bytes()).hexdigest(),
              "blender_version": bpy.app.version_string, "source_triangles": source_counts,
              "decimation_ratios": OBJECT_RATIOS, "output_triangles": len(triangles),
              "decimated_object_triangles": output_counts,
              "output_vertices": len(positions), "output_groups": dict(counts),
              "palette_colors": len(palette), "blended_vertices": sum(len(w) > 1 for w in influences),
              "bounds": [[min(v[i] for v in positions) for i in range(3)],
                         [max(v[i] for v in positions) for i in range(3)]]}
    (out / "batman-import.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
