"""Check 2D clearances against generated Gazebo collision boxes, without ROS."""

from math import hypot, isclose, pi
from pathlib import Path
from xml.etree import ElementTree as ET

world = ET.parse(Path(__file__).resolve().parents[1] / 'worlds/industrial_warehouse.world')
obstacles = []
racks = []
for model in world.findall('.//model'):
    x, y, _, _, _, yaw = map(float, model.findtext('pose').split())
    assert abs(yaw) < 1e-5 or abs(yaw - pi) < 1e-5
    for item in model.findall('link/collision'):
        dx, dy, z, roll, pitch, angle = map(float, item.findtext('pose').split())
        w, d, h = map(float, item.findtext('geometry/box/size').split())
        assert not (roll or pitch or angle)
        if z+h/2 <= 0:
            continue
        if item.get('name') == 'rack_envelope':
            assert (w, d, h) == (22, 1.2, 2.4) and z-h/2 <= .12 < z+h/2
            racks.append(y)
        assert not yaw or dx == dy == 0
        obstacles.append((x+dx, y+dy, w/2, d/2))

racks.sort()
assert len(racks) == 6
lanes = []
for left, right in zip(racks, racks[1:]):
    assert isclose(right-left-1.2, 2.4)
    lanes.append((left+right)/2)


def clearance(x, y):
    return min(hypot(max(abs(x-a)-w, 0), max(abs(y-b)-d, 0))
               for a, b, w, d in obstacles)


print('Spawn clearance (m)', clearance(-13, 0))
for a, b in zip(lanes, lanes[1:]):
    route = [(-13, a), (13, a), (13, b), (-13, b), (-13, a)]
    minimum = min(clearance(x+(u-x)*i/520, y+(v-y)*i/520)
                  for (x, y), (u, v) in zip(route, route[1:]) for i in range(521))
    print('Loop', round(a, 1), round(b, 1), 'minimum clearance (m)', round(minimum, 3))
    assert minimum > .35
