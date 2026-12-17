"""Rebuild the V1 fixed electronics, in millimetres.

Run in a development environment with numpy and trimesh. No ROS dependency.
Dimensions, reference planes and assumptions are in docs/v1-head.md.
"""
from collections import defaultdict
from pathlib import Path

import numpy as np
import trimesh as tm

HERE = Path(__file__).resolve().parent
# Faceplate CAD coordinates, at the inner bore lips, not the raised outer trim.
SEATS = [(-113, 48, -130), (-113, 49.5, -50)]
COLOURS = {
    'barrel': '0.09 0.1 0.13', 'rim': '0.38 0.44 0.51',
    'iris': '0.035 0.22 0.29', 'glass': '0.065 0.40 0.57',
    'pcb': '0.065 0.34 0.24', 'chip': '0.11 0.14 0.17',
    'socket': '0.65 0.70 0.74', 'gold': '0.83 0.60 0.19',
    'cooler': '0.18 0.21 0.23', 'blade': '0.32 0.36 0.39',
    'plastic': '0.10 0.16 0.21', 'blue': '0.08 0.33 0.65',
}


def box(size, centre):
    return tm.creation.box(size).apply_translation(centre)


def lathe(profile, axis='y'):
    solid = tm.creation.revolve(np.array([*profile, profile[0]]), sections=96)
    solid.apply_transform(tm.transformations.rotation_matrix(
        -np.pi / 2, [1, 0, 0] if axis == 'y' else [0, 1, 0]))
    solid.fix_normals()
    assert solid.is_volume
    return solid


def camera():
    # +Y is forward. A 0.6 mm convex glass crown is the only projecting solid.
    glass = [(0, -1.54), (5.68, -1.54), (5.68, -0.13)]
    glass.extend((r, 0.60 - 0.73 * (r / 5.68)**2)
                 for r in np.linspace(5.4, 0, 13))
    return {
        'barrel': lathe([(0, -17.88), (8.65, -17.88), (8.95, -17.58),
                         (8.95, -0.35), (8.71, -0.11), (7.6, -0.11),
                         (7.6, -1.60), (0, -1.60)]),
        'rim': lathe([(6.75, -1.59), (7.58, -1.59), (7.58, -0.18),
                      (7.4, -0.09), (6.92, -0.09), (6.75, -0.26)]),
        'iris': lathe([(5.70, -1.56), (6.73, -1.56), (6.73, -0.19),
                       (6.23, -0.19), (5.70, -0.33)]),
        'glass': lathe(glass),
        'pcb': box([34, 1.6, 34], [0, -21.90, 0]),
        'chip': tm.util.concatenate([
            box([17, 3.19, 17], [0, -19.495, 0]),
            box([14, 1.4, 9], [0, -23.43, 0]),
            box([18, 2.1, 4], [0, -23.78, 12])]),
        'gold': tm.util.concatenate([
            tm.creation.cylinder(radius=1.4, height=0.2, sections=24)
            .apply_transform(tm.transformations.rotation_matrix(-np.pi/2, [1, 0, 0]))
            .apply_translation([u, -20.98, v]) for u in [-14, 14] for v in [-14, 14]]),
    }


def jetson():
    # Local origin is the support plane on the groove. -X is up, -Y is rear.
    parts = defaultdict(list)

    def add(name, centre, size):
        parts[name].append(box(size, centre))

    add('pcb', [-5.085, 0, 0], [1.57, 79, 100])
    for y in (-35, 35):
        for z in (-46, 46):
            foot = lathe([(0, 0), (2.4, 0), (2.4, 4.28), (0, 4.28)], 'x')
            parts['plastic'].append(foot.apply_translation([0, y, z]))
    add('chip', [-8.94, 10, 0], [6, 46, 68])
    add('cooler', [-13.98, 10, 0], [4, 45, 68])
    for z in [*range(-33, -20, 2), *range(21, 34, 2)]:
        add('cooler', [-25.4, 10, z], [18.74, 45, 1.26])
    ring = lathe([(18.3, 16.04), (20.10, 16.04),
                 (20.10, 34.7), (18.3, 34.7)], 'x')
    parts['plastic'].append(ring.apply_translation([0, 10, 0]))
    hub = lathe([(0, 16.04), (6.6, 16.04), (6.6, 34.6), (0, 34.6)], 'x')
    parts['chip'].append(hub.apply_translation([0, 10, 0]))
    for i in range(11):
        blade = box([6, 10.4, 2.2], [-30.8, 11.9, 0])
        blade.apply_transform(tm.transformations.rotation_matrix(
            0.36, [0, 1, 0], [-30.8, 0, 0]))
        blade.apply_transform(
            tm.transformations.rotation_matrix(i * 2*np.pi/11, [1, 0, 0]))
        parts['blade'].append(blade.apply_translation([0, 10, 0]))
    for z, w, h in [(-42, 10, 9), (-26, 16, 11), (-8, 14, 16),
                    (9, 14, 16), (27, 16, 14), (43, 10, 5)]:
        add('socket', [-5.94-h/2, -34, z], [h, 18, w])
        add('blue' if h == 16 else 'plastic',
            [-5.94-h/2, -43.30, z], [h-2, 0.4, w-2])
    add('chip', [-8.9, 8, 48.5], [6, 51, 6])
    for i in range(20):
        for z in (47.2, 49.8):
            add('gold', [-14.8, 8+(i-9.5)*2.54, z], [5.7, 0.68, 0.68])
    for y in (22, -4):
        add('socket', [-8.3, y, -48.5], [4.6, 19, 6])
    add('chip', [-8.9, 37, 0], [6, 5.7, 38])
    add('plastic', [-8.9, 43.5, 0], [4, 7, 16])
    return {name: tm.util.concatenate(group) for name, group in parts.items()}


def vector(values):
    return ' '.join(map(str, np.ravel(values)))


def collada(path, components):
    """One material per geometry. RViz otherwise applies one STL colour per link."""
    effects, materials, geometries, nodes = [], [], [], []
    for name, part in components.items():
        assert part.is_volume
        colour = COLOURS[name] + ' 1'
        effects.append(f'<effect id="{name}-fx"><profile_COMMON><technique sid="common">'
                       f'<phong><ambient><color>{colour}</color></ambient>'
                       f'<diffuse><color>{colour}</color></diffuse>'
                       '<specular><color>0.23 0.23 0.23 1</color></specular>'
                       '<shininess><float>48</float></shininess>'
                       '</phong></technique></profile_COMMON></effect>')
        materials.append(f'<material id="{name}-mat" name="{path.stem}_{name}">'
                         f'<instance_effect url="#{name}-fx"/></material>')
        sources = []
        for key, arr in [('position', part.vertices), ('normal', part.face_normals)]:
            label = f'{name}-{key}'
            sources.append(f'<source id="{label}"><float_array id="{label}-a" count="{arr.size}">'
                           f'{vector(arr.astype("f"))}</float_array><technique_common>'
                           f'<accessor source="#{label}-a" count="{len(arr)}" stride="3">'
                           '<param name="X" type="float"/><param name="Y" type="float"/>'
                           '<param name="Z" type="float"/></accessor></technique_common></source>')
        ids = vector(np.column_stack(
            [part.faces.ravel(), np.arange(len(part.faces)).repeat(3)]))
        geometries.append(f'<geometry id="{name}" name="{name}"><mesh>{"".join(sources)}'
                          f'<vertices id="{name}-v"><input semantic="POSITION" '
                          f'source="#{name}-position"/></vertices>'
                          f'<triangles material="{name}-ref" count="{len(part.faces)}">'
                          f'<input semantic="VERTEX" source="#{name}-v" offset="0"/>'
                          f'<input semantic="NORMAL" source="#{name}-normal" offset="1"/>'
                          f'<p>{ids}</p></triangles></mesh></geometry>')
        nodes.append(f'<node name="{name}" id="{name}-node"><instance_geometry url="#{name}">'
                     '<bind_material><technique_common>'
                     f'<instance_material symbol="{name}-ref" target="#{name}-mat"/>'
                     '</technique_common></bind_material></instance_geometry></node>')
    path.write_text(f'''<?xml version="1.0" encoding="UTF-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
<asset><created>2026-12-17T00:00:00Z</created><modified>2026-12-17T00:00:00Z</modified>
<unit name="meter" meter="1"/><up_axis>Y_UP</up_axis></asset>
<library_effects>{''.join(effects)}</library_effects>
<library_materials>{''.join(materials)}</library_materials>
<library_geometries>{''.join(geometries)}</library_geometries>
<library_visual_scenes><visual_scene id="assembly">{''.join(nodes)}</visual_scene></library_visual_scenes>
<scene><instance_visual_scene url="#assembly"/></scene></COLLADA>
''')


def main():
    eye, kit = camera(), jetson()
    collada(HERE / 'stereo_lens.dae', eye)
    collada(HERE / 'Jetson_Orin_Nano_Super.dae', kit)
    for key, mesh in eye.items():
        mesh.export(HERE / f'Lens_{key if key != "rim" else "ring"}.stl')
    board = tm.util.concatenate(list(kit.values()))
    assert np.allclose(board.extents, [34.77, 90.50, 103])
    board.export(HERE / 'Jetson_Orin_Nano_Super.stl')
    face = tm.load_mesh(HERE / 'Faceplate-BodyHole001.stl')
    camera_solid = tm.util.concatenate(list(eye.values()))
    solids = [camera_solid.copy().apply_translation(centre)
              for centre in SEATS]
    tm.util.concatenate([face, *solids]).export(HERE /
                                                'Faceplate_with_lenses.stl')


if __name__ == '__main__':
    main()
