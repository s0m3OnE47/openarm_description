"""Regression checks for the fixed camera on the calibrated OpenArm V1."""

from collections import Counter
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import pytest
from support import expand, multiply, poses, ROOT, transform


CAMERA = ROOT / 'assets/robot/openarm_v1.0/mesh/camera'
CAMERA_DAE_SOURCES = {
    'eye_shroud': CAMERA / 'Faceplate-BodyHole001.stl',
    'barrel': CAMERA / 'Lens_barrel.stl',
    'rim': CAMERA / 'Lens_ring.stl',
    'iris': CAMERA / 'Lens_iris.stl',
    'glass': CAMERA / 'Lens_glass.stl',
    **{k: CAMERA / f'Lens_{k}.stl' for k in ('chip', 'pcb', 'gold')},
}


def model(**kwargs):
    """Load the same camera configuration as the bimanual preview."""
    return expand(version='v1.0', bimanual=True, ros2_control=False, **kwargs)


def centre(matrix, mm):
    """Transform a CAD point in millimetres to the robot frame in metres."""
    return [row[3] + sum(x * y * 0.001 for x, y in zip(row, mm)) for row in matrix[:3]]


def camera_path(mesh):
    """Resolve an installed mesh URI inside the package under test."""
    assert mesh.get('scale') == '0.001 0.001 0.001'
    return ROOT / mesh.get('filename').removeprefix('package://openarm_description/')


def triangles(path):
    """Read a binary STL without relying on a mesh loader to close holes."""
    data = Path(path).read_bytes()
    count = struct.unpack_from('<I', data, 80)[0]
    assert len(data) == 84 + 50 * count and count > 0
    for row in struct.iter_unpack('<12x9f2x', data[84:]):
        yield row[:3], row[3:6], row[6:]


def test_mesh_integrity():
    """Require closed surfaces, outward winding, and no duplicate triangles."""
    files = {camera_path(el) for el in model().findall('.//mesh')
             if '/mesh/camera/' in el.get('filename')}
    files = {file for file in files if file.suffix == '.stl'}
    files.update(CAMERA_DAE_SOURCES.values())
    assert len(files) == 20
    for path in files:
        directed = Counter()
        seen = set()
        volume = 0
        for a, b, c in triangles(path):
            key = tuple(sorted((a, b, c)))
            assert key not in seen and len(set(key)) == 3, path
            seen.add(key)
            directed.update([(a, b), (b, c), (c, a)])
            volume += sum(a[i] * (b[i-2] * c[i-1] - b[i-1] * c[i-2])
                          for i in range(3))
        assert volume > 0 and math.isfinite(volume), path
        assert all(n == directed[b, a] == 1 for (
            a, b), n in directed.items()), path


def test_neck_seats():
    """Mate the fixed pivots, central key and mirror planes in body coordinates."""
    robot = model()
    tf = poses(robot)
    lower = (-45, 25, -90)
    upper = (-71.84858, -48.76587, -90)
    stand = robot.find("link[@name='camera_mount_stand']")
    visuals = {v.get('name'): v for v in stand.findall('visual')}
    assert len(visuals) == len(stand.findall('collision')) == 7
    for part in ('sleeve', 'slider', 'bearing'):
        left, right = [visuals[f'neck_{part}_{side}_visual']
                       for side in ('left', 'right')]
        assert left.find('origin').attrib == right.find('origin').attrib
        links = [camera_path(v.find('geometry/mesh')) for v in (left, right)]
        for ltri, rtri in zip(*map(triangles, links), strict=True):
            for a, b in zip(ltri, reversed(rtri)):
                assert abs(a[0] - b[0]) < 1e-4
                assert abs(a[1] - b[1]) < 1e-4
                assert abs(a[2] + b[2] + 180) < 1e-4

    def point(name, xyz):
        t = transform(visuals[f'neck_{name}_visual'].find('origin'))
        return centre(multiply(tf['camera_mount_stand'], t), xyz)

    base = point('sleeve_left', lower)
    top = point('slider_left', upper)
    assert base[:2] == pytest.approx([0, 0], abs=1e-7)
    assert math.dist(base, top) == pytest.approx(0.0785, abs=1e-7)
    assert math.degrees(math.atan2(
        top[0] - base[0], top[2] - base[2])) == pytest.approx(4)
    head = tf['camera_head']
    assert math.degrees(math.atan2(
        head[2][1], head[0][1])) == pytest.approx(-34)
    for side in ('left', 'right'):
        axle = centre(tf['neck_axel_' + side[0]], lower)
        assert point('sleeve_' + side, lower) == pytest.approx(axle, abs=1e-7)
        assert point('bearing_' + side, upper) == pytest.approx(top, abs=1e-7)


def test_camera_eyes_and_casing():
    """Keep the mechanical apertures separate from the calibrated stereo pair."""
    robot = model()
    tf = poses(robot)
    for v in robot.findall('link/visual'):
        mesh = v.find('geometry/mesh')
        if mesh is not None and '/mesh/camera/' in mesh.get('filename'):
            if camera_path(mesh).suffix == '.dae':
                assert v.find('material') is None
                continue
            rgba = list(
                map(float, v.find('material/color').get('rgba').split()))
            assert len(rgba) == 4 and rgba[-1] == 1 and min(rgba[:3]) > 0
    face = robot.find("link[@name='camera_faceplate']")
    for side, y, z in [('left', 0.048, -0.130), ('right', 0.0495, -0.050)]:
        lens = face.find(f"visual[@name='{side}_lens_visual']")
        assert camera_path(lens.find('geometry/mesh')
                           ) == CAMERA / 'stereo_lens.dae'
        assert list(map(float, lens.find('origin').get(
            'xyz').split())) == [-0.113, y, z]
    left, right = [centre(tf[k + '_camera'], (0, 0, 0))
                   for k in ('left', 'right')]
    assert math.dist(left, right) == pytest.approx(0.07916065, abs=1e-7)
    assert left == pytest.approx([0.1215737, 0.04, 0.7583208], abs=1e-6)
    path = "link[@name='openarm_body_link0']/visual/geometry/mesh"
    assert robot.find(path).get('filename').endswith('body_link0_camera.dae')
    bare = model(camera_head=False)
    assert bare.find(path).get('filename').endswith('body_link0.dae')
    assert bare.find("link[@name='camera_head']") is None


def test_embedded_camera_materials_and_surfaces():
    """Cross-check the RViz visual surfaces against the closed source solids."""
    seen = set()
    for file in ('Faceplate.dae', 'stereo_lens.dae'):
        doc = ET.parse(CAMERA / file)
        for node in doc.iter():
            node.tag = node.tag.split('}')[-1]
        assert doc.find('asset/up_axis').text == 'Y_UP'
        assert float(doc.find('asset/unit').get('meter')) == 1
        for geo in doc.findall('library_geometries/geometry'):
            name = geo.get('id')
            seen.add(name)
            item = doc.find(f".//effect[@id='{name}-fx']//diffuse/color")
            assert len(item.text.split()) == 4
            assert all(0 < float(channel) <=
                       1 for channel in item.text.split())
            array = geo.find(f"mesh/source[@id='{name}-position']/float_array")
            xyz = list(map(float, array.text.split()))
            indices = list(
                map(int, geo.find('mesh/triangles/p').text.split()))[::2]
            # COLLADA pairs the position and face normal at every vertex.
            points = [tuple(xyz[3*i:3*i+3]) for i in indices]
            actual = zip(*[iter(points)] * 3, strict=True)
            source = triangles(CAMERA_DAE_SOURCES[name])
            for a, b in zip(actual, source, strict=True):
                assert all(abs(x-y) < 1e-5 for p, q in zip(a, b)
                           for x, y in zip(p, q))
    assert seen == set(CAMERA_DAE_SOURCES)


def test_jetson_and_lens_envelopes():
    """The groove contains the developer kit. Only the curved glass is proud."""
    head = model().find("link[@name='camera_head']")
    visual = head.find("visual[@name='jetson_orin_nano_super_visual']")
    col = head.find("collision[@name='jetson_orin_nano_super_collision']")
    assert visual.find('origin').attrib == col.find('origin').attrib
    assert list(map(float, col.find('origin').get('xyz').split())) == pytest.approx(
        [-0.11845, -0.08734, -0.09001])
    t = transform(col.find('origin'))
    kit = camera_path(col.find('geometry/mesh'))
    points = [centre(t, pt) for tri in triangles(kit) for pt in tri]
    extents = [(max(a) - min(a)) * 1000 for a in zip(*points)]
    assert extents == pytest.approx([34.77, 90.5, 103])
    assert all(-0.158 < x < -0.1184 and -0.14634 < y < -0.02833 and
               -0.1418 < z < -0.03821 for x, y, z in points)
    for part, file in CAMERA_DAE_SOURCES.items():
        if part == 'eye_shroud':
            continue
        front = max(p[1] for tri in triangles(file) for p in tri)
        if part == 'glass':
            assert front == pytest.approx(0.60)
        else:
            assert front < 0, part


def test_jetson_visual_matches_its_collision_vertices():
    """The GPU colour groups and collision export use a common CAD frame."""
    doc = ET.parse(CAMERA / 'Jetson_Orin_Nano_Super.dae')
    for node in doc.iter():
        node.tag = node.tag.split('}')[-1]
    vertices = []
    for geo in doc.findall('library_geometries/geometry'):
        name = geo.get('id')
        data = geo.find(f"mesh/source[@id='{name}-position']/float_array")
        numbers = list(map(float, data.text.split()))
        indices = list(
            map(int, geo.find('mesh/triangles/p').text.split()))[::2]
        vertices.extend(tuple(numbers[i*3:i*3+3]) for i in indices)
    collision = triangles(CAMERA / 'Jetson_Orin_Nano_Super.stl')
    assert len(vertices) > 0
    for v, p in zip(vertices, (point for tri in collision for point in tri), strict=True):
        assert math.dist(v, p) < 1e-5
