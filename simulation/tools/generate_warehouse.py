"""Generate the offline warehouse and batched visual meshes (Python 3.8)."""

from collections import defaultdict
from math import cos, pi, sin

import cairo
from pathlib import Path
from xml.dom.minidom import parseString
from xml.etree import ElementTree as ET

OUT = Path(__file__).resolve().parents[1] / 'worlds'
BLUE, ORANGE, YELLOW, NAVY = '24527A', 'E87924', 'F5C518', '17324D'
WHITE, FLOOR, WALL, DARK = 'F7FAFC', 'B8BEC4', 'E2E5E7', '202B34'
WOOD, CARD, STEEL, TEAL = '96704A', 'B88A58', '637789', '128C91'
ROWS = [-9 + 3.6*i for i in range(6)]
AISLES = [-7.2 + 3.6*i for i in range(5)]


def nums(*values):
    return ' '.join(str(round(v, 5)) for v in values)


def rgb(color):
    return nums(*(c/255 for c in bytes.fromhex(color)), 1)


class Mesh:
    """Batch boxes by material so individual packages do not become Gazebo entities."""

    def __init__(self):
        self.points = []
        self.normals = []
        self.faces = defaultdict(list)

    def box(self, color, x, y, z, w, d, h, yaw=0, pitch=0, roll=0):
        start = len(self.points)
        for i in range(8):
            a, b, c = (size * (.5 if i & (1 << j) else -.5)
                       for j, size in enumerate((w, d, h)))
            b, c = b*cos(roll)-c*sin(roll), b*sin(roll)+c*cos(roll)
            a, c = a*cos(pitch)+c*sin(pitch), c*cos(pitch)-a*sin(pitch)
            self.points.append(nums(x+a*cos(yaw)-b*sin(yaw), y+a*sin(yaw)+b*cos(yaw), z+c))
        for index, (a, b, c, e) in enumerate([(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4),
                           (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]):
            # Rotate each face normal with the box, retaining sharp corners.
            u, v, t = ((0, 0, -1), (0, 0, 1), (0, -1, 0), (0, 1, 0),
                       (-1, 0, 0), (1, 0, 0))[index]
            v, t = v*cos(roll)-t*sin(roll), v*sin(roll)+t*cos(roll)
            u, t = u*cos(pitch)+t*sin(pitch), t*cos(pitch)-u*sin(pitch)
            normal = len(self.normals)
            self.normals.append(nums(u*cos(yaw)-v*sin(yaw), u*sin(yaw)+v*cos(yaw), t))
            self.faces[color].extend(f'{start+i} {normal}' for i in (a, b, c, a, c, e))

    def save(self, name):
        effects, materials, bindings, triangles = [], [], [], []
        for color, indices in self.faces.items():
            key = 'm' + color
            effects.append(f'<effect id="{key}fx"><profile_COMMON><technique sid="common">'
                           f'<lambert><ambient><color>{rgb(color)}</color></ambient>'
                           f'<diffuse><color>{rgb(color)}</color></diffuse></lambert>'
                           '</technique></profile_COMMON></effect>')
            materials.append(f'<material id="{key}" name="{key}"><instance_effect '
                             f'url="#{key}fx"/></material>')
            bindings.append(f'<instance_material symbol="{key}" target="#{key}"/>')
            triangles.append(f'<triangles material="{key}" count="{len(indices)//3}">'
                             '<input semantic="VERTEX" source="#v" offset="0"/>'
                             '<input semantic="NORMAL" source="#normals" offset="1"/>'
                             f'<p>{" ".join(indices)}</p></triangles>')
        n = len(self.points)
        (OUT / name).write_text(f'''<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
<asset><created>2026-12-13T00:00:00Z</created><modified>2026-12-13T00:00:00Z</modified>
<unit meter="1" name="meter"/><up_axis>Z_UP</up_axis></asset>
<library_effects>{''.join(effects)}</library_effects>
<library_materials>{''.join(materials)}</library_materials>
<library_geometries><geometry id="batch"><mesh>
<source id="positions"><float_array id="xyz" count="{3*n}">{' '.join(self.points)}</float_array>
<technique_common><accessor source="#xyz" count="{n}" stride="3">
<param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
</accessor></technique_common></source>
<source id="normals"><float_array id="vectors" count="{3*len(self.normals)}">{' '.join(self.normals)}</float_array>
<technique_common><accessor source="#vectors" count="{len(self.normals)}" stride="3">
<param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
</accessor></technique_common></source>
<vertices id="v"><input semantic="POSITION" source="#positions"/></vertices>
{''.join(triangles)}</mesh></geometry></library_geometries>
<library_visual_scenes><visual_scene id="scene"><node id="node">
<instance_geometry url="#batch"><bind_material><technique_common>{''.join(bindings)}</technique_common>
</bind_material></instance_geometry></node></visual_scene></library_visual_scenes>
<scene><instance_visual_scene url="#scene"/></scene></COLLADA>
''')


def rack():
    mesh = Mesh()
    box = mesh.box
    box(BLUE, 0, 0, .12, 22, 1.2, .24)
    for side in (-1, 1):
        box(YELLOW, 0, side*.599, .17, 22, .003, .045)
        for i in range(11):
            x = -10.95 + i*2.19
            box(BLUE, x, side*.55, 1.32, .1, .1, 2.16)
            box(ORANGE, x, side*.55, .39, .1, .1, .3)
            for j in range(3):
                box(STEEL, x, 0, .56+j*.72, .045, 1.23, .04,
                    roll=(-1)**j*.54*side)
    for j in range(3):
        z = .285 + .72*j
        box(STEEL, 0, 0, z, 21.8, 1, .07)
        for side in (-1, 1):
            box(ORANGE, 0, side*.548, z, 21.9, .09, .1)
        for i in range(10):
            x = (i-4.5)*2.19
            if (i+4*j) % 11 == 7:
                continue
            for dx in (-.84, 0, .84):
                box(WOOD, x+dx, 0, z+.09, .14, .99, .09)
            box('C19767', x, 0, z+.15, 1.98, 1, .04)
            for k in range(2):
                cx = x + (k-.5)*.98
                h = (.34, .46, .39, .49)[(i+2*j+k) % 4]
                color = (CARD, 'D1A573', 'AD7749', 'DFC092')[(i+j+2*k) % 4]
                box(color, cx, 0, z+.17+h/2, .94, .95, h)
                box('E6CDA4', cx, 0, z+.171+h/2, .055, .954, h+.002)
                for side in (-1, 1):
                    box(WHITE, cx+.29, side*.477, z+.31, .16, .004, .1)
                    box(DARK, cx+.29, side*.48, z+.31, .1, .002, .03)
    mesh.save('rack.dae')


def glyphs(text):
    """Tessellate flattened glyph contours in horizontal strips, preserving holes."""
    ctx = cairo.Context(cairo.RecordingSurface(cairo.CONTENT_COLOR_ALPHA, None))
    ctx.select_font_face('DejaVu Sans', cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD)
    ctx.set_font_size(100)
    ctx.set_tolerance(.45)
    width = ctx.text_extents(text)[4]
    for glyph, x, y in ctx.get_scaled_font().text_to_glyphs(-width/2, 36, text, False):
        if not glyph:
            raise ValueError('Missing glyph in ' + text)
        ctx.new_path()
        ctx.glyph_path([(glyph, x, y)])
        edges = []
        for op, point in ctx.copy_path_flat():
            if op == cairo.PATH_MOVE_TO:
                first = previous = point
                continue
            end = first if op == cairo.PATH_CLOSE_PATH else point
            if previous[1] != end[1]:
                edges.append(sorted((previous, end), key=lambda p: p[1]))
            previous = end
        levels = sorted({v for edge in edges for u, v in edge})
        for top, bottom in zip(levels, levels[1:]):
            spans = []
            for (u, v), (a, b) in edges:
                if v <= top and b >= bottom:
                    k = (a-u)/(b-v)
                    spans.append((u+k*(top-v), u+k*(bottom-v)))
            spans.sort(key=sum)
            assert len(spans) % 2 == 0
            for (l, m), (r, n) in zip(spans[::2], spans[1::2]):
                if r > l:
                    yield (l, -top), (m, -bottom), (r, -top)
                if n > m:
                    yield (m, -bottom), (n, -bottom), (r, -top)


def label(mesh, text, x, y, z, width, height, face=-1, color=NAVY):
    """A visual-only sign facing ±X or upwards (face=0)."""
    if face:
        mesh.box(color, x, y, z, .07, width, height)
        mesh.box(YELLOW, x+face*.037, y, z-.46*height, .012, width, .07*height)
    else:
        mesh.box(color, x, y, z, height, width, .005)
    triangles = list(glyphs(text))
    scale = min(.68*height/100, .92*width/(2*max(abs(u) for t in triangles for u,v in t)))
    normal = len(mesh.normals)
    mesh.normals.append(nums(face, 0, int(not face)))
    for tri in triangles:
        for u, v in tri:
            point = ((x+face*.045, y+face*u*scale, z+v*scale) if face
                     else (x+v*scale, y-u*scale, z+.005))
            mesh.faces[WHITE].append(f'{len(mesh.points)} {normal}')
            mesh.points.append(nums(*point))


def build():
    rack()
    tree = ET.parse(OUT / 'validation.world')
    world = tree.find('world')
    world.remove(world.find('model'))
    world.find('scene/ambient').text = '.65 .65 .65 1'
    ET.SubElement(world.find('scene'), 'origin_visual').text = 'false'
    ET.SubElement(world.find('scene'), 'background').text = '.15 .19 .24 1'
    world.append(ET.fromstring('''<gui><camera name="overview">
        <pose>-34 -11 45 0 0.9 0.313</pose><view_controller>orbit</view_controller>
        </camera></gui>'''))
    world.append(ET.fromstring('''<light name="skylight" type="directional">
        <cast_shadows>false</cast_shadows><diffuse>.38 .38 .38 1</diffuse>
        <specular>.1 .1 .1 1</specular><direction>.42 .42 -1</direction></light>'''))

    def link(name, mesh, y=0, yaw=0):
        model = ET.SubElement(world, 'model', name=name)
        ET.SubElement(model, 'static').text = 'true'
        ET.SubElement(model, 'pose').text = nums(0, y, 0, 0, 0, yaw)
        body = ET.SubElement(model, 'link', name='structure')
        visual = ET.SubElement(body, 'visual', name='finish')
        uri = ET.SubElement(ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh'), 'uri')
        uri.text = mesh
        return body

    def collision(body, name, x, y, z, w, d, h):
        obj = ET.SubElement(body, 'collision', name=name)
        ET.SubElement(obj, 'pose').text = nums(x, y, z, 0, 0, 0)
        ET.SubElement(ET.SubElement(ET.SubElement(obj, 'geometry'), 'box'), 'size').text = nums(w, d, h)

    for i, y in enumerate(ROWS):
        body = link('rack_%02d' % (i+1), 'rack.dae', y, pi*(i % 2))
        collision(body, 'rack_envelope', 0, 0, 1.2, 22, 1.2, 2.4)

    hall = link('industrial_logistics_warehouse', 'hall.dae')
    mesh = Mesh()
    box = mesh.box

    def solid(name, color, *args):
        collision(hall, name, *args)
        box(color, *args)

    solid('slab', FLOOR, 0, 0, -.1, 32, 24, .2)
    for i in range(-7, 8):
        box('9DA6AC', 2*i, 0, .0005, .012, 24, .001)
    for i in range(-5, 6):
        box('9DA6AC', 0, 2*i, .0006, 32, .012, .001)
    for side in (-1, 1):
        height = 4.6 if side > 0 else .72
        for x, y, w, d in [(16.1*side, 0, .2, 24), (0, 12.1*side, 32.4, .2)]:
            solid(f'wall_{x}_{y}', WALL, x, y, height/2, w, d, height)
            box(NAVY, x, y, .23, w+.02, d+.02, .46)
            box(TEAL, x, y, .54, w+.02, d+.02, .08)
        box(YELLOW, side*11.48, 0, .004, .085, 20, .004)
        box(YELLOW, 0, side*10.04, .004, 23, .085, .004)
        for x in (-8, 0, 8):
            solid(f'column_{side}_{x}', STEEL, x, side*11.7, 2.25, .42, .5, 4.5)
            box(YELLOW, x, side*11.7, .45, .43, .51, .9)
            for h in (.25, .65):
                box(DARK, x, side*11.7, h, .44, .52, .16)
    for x in range(-14, 15, 4):
        box(STEEL, x, 11.96, 2.55, .09, .08, 3.9)
        box('86B7CA', x+1, 11.94, 3.55, 1.82, .09, 1)
        box('86B7CA', x-1, 11.94, 3.55, 1.82, .09, 1)
    label(mesh, 'ENDÜSTRİYEL LOJİSTİK DEPOSU', 15.93, 0, 3.78, 14, 1.16)
    label(mesh, 'ROBOT İSTASYONU', -14.16, 0, .008, 3.2, .49, face=0, color=TEAL)
    label(mesh, 'DEPOLAMA ALANI', 15.93, 3.55, 2.5, 4.1, .63)
    label(mesh, 'GÜVENLİK ALANI', 15.93, -3.55, 2.5, 4.1, .63)
    box(NAVY, 15.967, 0, 1.1, .06, 1.65, 2.2)
    box(TEAL, 15.922, 0, 1.05, .045, 1.43, 2.1)
    box(WHITE, 15.879, 0, 1, .046, 1.37, .075)
    label(mesh, 'ACİL ÇIKIŞ', 15.91, 0, 2.5, 2.46, .56, color='007451')
    for i, y in enumerate(AISLES):
        for side in (-1, 1):
            box(YELLOW, 0, y+side*.99, .004, 22, .07, .004)
            box(BLUE, 10.94*side, y, 2.35, .09, 2.54, .09)
            label(mesh, f'KORİDOR {i+1:02d}', 11.025*side, y, 2.36, 2.18, .51, side)
        direction = (-1)**i
        for x in (-9, -3, 3, 9):
            box(WHITE, x, y, .005, 1.06, .12, .005)
            for s in (-1, 1):
                box(WHITE, x+direction*.35, y+s*.16, .005, .53, .12, .005,
                    yaw=-s*direction*.72)
        for x in (-7, 7):
            box(STEEL, x, y, 4.18, 3.2, .19, .1)
            box(WHITE, x, y, 4.24, 3.12, .15, .025)
            box(WHITE, x, y, 4.12, 3.12, .17, .03)
    for x in (-8, 8):
        box(STEEL, x, 0, 4.32, .07, 23.6, .14)
        for i in (-1, 1):
            box(STEEL, x, i*11.15, 4.03, .07, 1.05, .075, roll=-i*.52)
    # Recessed dock shutters, pallet staging and service cabinets.
    for side in (-1, 1):
        y = 8*side
        label(mesh, 'YÜKLEME ALANI' if side == 1 else 'BAKIM ALANI', 15.87, y, 2.65, 3.52, .59)
        box(NAVY, 15.975, y, 1.55, .05, 4, 3.1)
        for i in range(15):
            box(STEEL, 15.94, y, .1+.195*i, .04, 3.65, .18)
        for k in range(9):
            box(YELLOW, 13.95, y+(k-4)*.43, .005, .65, .12, .006, yaw=.72)
        for j in range(2):
            cy = y+(j-.5)*1.65
            x = 15.2 if side == 1 else 15.48
            if side == 1:
                solid(f'pallet_{j}', WOOD, x, cy, .09, 1.14, 1.48, .18)
                for k in range(3):
                    solid(f'crate_{j}_{k}', CARD, x, cy, .43+.51*k, 1.1, 1.44, .5)
                for offset in (-.47, .47):
                    box(DARK, x, cy+offset, .95, 1.11, .045, 1.56)
            else:
                solid(f'cabinet_{j}', TEAL, x, cy, .8, .72, 1.57, 1.6)
                for k in range(5):
                    box(NAVY, 15.11, cy, .3+k*.26, .04, 1.43, .215)
                    box(WHITE, 15.08, cy, .36+k*.26, .03, .55, .025)
        for j in (-1, 1):
            cy = y+j*2.12
            solid(f'guard_{side}_{j}', YELLOW, 15, cy, .42, 1.65, .16, .84)
            for k in range(5):
                box(DARK, 14.36+.32*k, cy, .42, .145, .165, .84)
    for s in (-1, 1):
        box(TEAL, -13+s*.76, 0, .006, .09, 1.6, .005)
        box(TEAL, -13, s*.76, .006, 1.6, .09, .005)
        box(WHITE, -12.52, s*.12, .006, .36, .085, .005, yaw=-s*.78)
    for i, y in enumerate(AISLES):
        for side in (-1, 1):
            box(WHITE, -11.92, y+side*.16, .006, .53, .11, .005, yaw=-side*.72*(-1)**i)
    mesh.save('hall.dae')
    xml = parseString(ET.tostring(tree.getroot())).toprettyxml(indent='  ')
    (OUT / 'industrial_warehouse.world').write_text(
        '\n'.join(line for line in xml.splitlines() if line.strip())+'\n')


if __name__ == '__main__':
    build()
