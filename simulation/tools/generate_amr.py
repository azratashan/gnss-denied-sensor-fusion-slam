"""Build the visual meshes only. Coordinates are in the original SDF links."""

from math import cos, sin, pi, hypot
from pathlib import Path

from generate_warehouse import Mesh, glyphs, nums

OUT = Path(__file__).resolve().parents[1] / 'models/waffle_pi'
BODY, TRIM, RUBBER = '252B33', '008C95', '101419'
BLACK, STEEL, LIGHT = '070A0D', '485461', 'E8F3F6'


def rounded(mesh, color, x, y, bottom, top, w, d, radius, bevel=0):
    """Extrude a rounded rectangle with optional shoulder bevel."""
    layers = [(bottom, 0), (top, 0)]
    if bevel:
        layers = [(bottom, bevel), (bottom+bevel, 0), (top-bevel, 0), (top, bevel)]
    rings = []
    for z, inset in layers:
        ring = []
        for corner, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
            for step in range(13):
                angle = (corner+step/12)*pi/2
                ring.append((x+sx*(w/2-radius)+(radius-inset)*cos(angle),
                             y+sy*(d/2-radius)+(radius-inset)*sin(angle), z))
        rings.append(ring)

    def triangle(a, b, c):
        u, v, t = (i-j for i, j in zip(b, a))
        p, q, r = (i-j for i, j in zip(c, a))
        normal = (v*r-t*q, t*p-u*r, u*q-v*p)
        length = hypot(*normal)
        if length < 1e-12:
            return
        index = len(mesh.normals)
        mesh.normals.append(nums(*(i/length for i in normal)))
        for point in (a, b, c):
            mesh.faces[color].append(f'{len(mesh.points)} {index}')
            mesh.points.append(nums(*point))

    for i in range(len(rings[0])):
        triangle((x, y, top), rings[-1][i-1], rings[-1][i])
        triangle((x, y, bottom), rings[0][i], rings[0][i-1])
        for lower, upper in zip(rings, rings[1:]):
            triangle(lower[i-1], lower[i], upper[i])
            triangle(lower[i-1], upper[i], upper[i-1])


def lettering(mesh, roof):
    n = len(mesh.normals)
    mesh.normals.append('0 0 1' if roof else '0 -1 0')
    for triangle in glyphs('AMR-01'):
        for u, v in triangle:
            point = ((-.066+u*.00022, -.084+v*.00022, .0916) if roof
                     else (-.103+u*.00017, -.1305, .067+v*.00017))
            mesh.faces[LIGHT].append(f'{len(mesh.points)} {n}')
            mesh.points.append(nums(*point))


def chassis():
    m = Mesh()
    for color, low, high, size, bevel in [
        (RUBBER, .004, .025, .25, .004), (BODY, .025, .042, .262, .003),
        (TRIM, .042, .048, .261, .001), (BODY, .048, .088, .26, .006),
        (STEEL, .088, .089, .24, 0), (BODY, .089, .091, .238, 0)]:
        rounded(m, color, -.064, 0, low, high, size, size, .044, bevel)
    for side in (-1, 1):
        # Recessed light clusters, rear reflectors and front direction chevrons.
        m.box(BLACK, .0663, side*.059, .067, .001, .053, .014)
        m.box(LIGHT, .067, side*.059, .067, .0008, .046, .006)
        m.box('FA5149', -.1945, side*.06, .065, .001, .043, .007)
        m.box(TRIM, .013, side*.011, .0914, .031, .006, .0006, yaw=-side*.68)
        m.box(LIGHT, .001, side*.011, .0914, .031, .004, .0006, yaw=-side*.68)
        for x in (-.148, .02):
            rounded(m, STEEL, x, side*.09, .091, .092, .006, .006, .003)
    for i in range(7):
        m.box(RUBBER, -.16+i*.006, 0, .0914, .003, .064, .0007)
    for x in (-.176, -.17):
        m.box('FA5149', x, 0, .0915, .003, .041, .0006)
    rounded(m, BLACK, -.064, .079, .091, .0916, .08, .015, .007)
    rounded(m, '43FF88', -.064, .079, .0916, .0924, .07, .007, .0035)
    lettering(m, True)
    lettering(m, False)
    m.save(OUT / 'chassis.dae')


def scanner():
    m = Mesh()
    # Leave an open optical band around the 121 mm scan plane.
    for color, low, high, r in [
        (BLACK, .091, .104, .038), (TRIM, .104, .106, .037),
        (RUBBER, .106, .114, .037), (BLACK, .128, .136, .037),
        (STEEL, .136, .1365, .033), (BLACK, .1365, .138, .032)]:
        rounded(m, color, -.064, 0, low, high, 2*r, 2*r, r)
    m.box(TRIM, -.064, 0, .1382, .023, .004, .0004)
    m.save(OUT / 'scanner.dae')


def wheel():
    m = Mesh()
    rounded(m, RUBBER, 0, 0, -.007, .007, .066, .066, .033, .0015)
    for radius, depth, color in [(.022, .0075, BODY), (.018, .008, TRIM),
                                 (.016, .0084, BLACK), (.006, .0088, STEEL)]:
        rounded(m, color, 0, 0, -depth, depth, 2*radius, 2*radius, radius)
    for sign in (-1, 1):
        for i in range(5):
            angle = 2*pi*i/5
            m.box(STEEL, .011*cos(angle), .011*sin(angle), sign*.0086,
                  .003, .002, .0005, yaw=angle)
    m.save(OUT / 'wheel.dae')


if __name__ == '__main__':
    chassis()
    scanner()
    wheel()
