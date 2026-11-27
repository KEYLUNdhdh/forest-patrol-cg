"""Author the lightweight Batman fan model used by Forest Patrol.

Run with Python 3, without Blender or third-party packages. Geometry is authored
here, not downloaded/ripped from a game. OBJ groups use robot.cpp's rigid joints;
all faces are triangles so the runtime does no mesh simplification or skinning.
"""
from collections import Counter
from math import cos, pi, sin
from pathlib import Path
import json

ROOT = Path(__file__).resolve().parent
PALETTE = {
    "suit": (.28, .32, .38), "armor": (.34, .39, .46),
    "cowl": (.055, .075, .11), "boots": (.075, .095, .13),
    "cape": (.065, .085, .125), "cape_fold": (.085, .11, .155),
    "gold": (.88, .60, .16), "gold_light": (1.0, .77, .28),
    "skin": (.78, .53, .36), "eyes": (.93, .97, 1.0),
    "mouth": (.23, .13, .10),
}
PIVOTS = {"body": (0, 0, 0), "head": (0, 1.525, 0), "cape": (0, 1.45, -.20)}
for side, sign in (("l", -1), ("r", 1)):
    PIVOTS["arm_" + side] = (sign * .392, 1.39, 0)
    for part, height in (("thigh", .95), ("shin", .555), ("foot", .14)):
        PIVOTS[part + "_" + side] = (sign * .143, height, 0)

vertices, faces = [], []
part, material = "body", "suit"


def vertex(p):
    pivot = PIVOTS[part]
    vertices.append(tuple(round(p[i] + pivot[i], 6) for i in range(3)))
    return len(vertices)


def tri(a, b, c):
    faces.append((part, material, (a, b, c)))


def quad(a, b, c, d):
    tri(a, b, c)
    tri(a, c, d)


def loft(levels, color, slices=12):
    """Closed elliptical rings (y, x radius, z radius, z offset), +Y axis."""
    global material
    material = color
    rings = [[vertex((rx*cos(2*pi*i/slices), y, cz+rz*sin(2*pi*i/slices)))
              for i in range(slices)] for y, rx, rz, cz in levels]
    for low, high in zip(rings, rings[1:]):
        for i in range(slices):
            j = (i+1) % slices
            quad(low[i], high[i], high[j], low[j])
    bottom = vertex((0, levels[0][0], levels[0][3]))
    top = vertex((0, levels[-1][0], levels[-1][3]))
    for i in range(slices):
        j = (i+1) % slices
        tri(bottom, rings[0][i], rings[0][j])
        tri(top, rings[-1][j], rings[-1][i])


def polygon_triangles(points):
    """Ear clipping for the concave chest symbol and gauntlet fins."""
    def cross(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    ids = list(range(len(points)))
    if sum(points[i][0]*points[(i+1) % len(points)][1] -
           points[(i+1) % len(points)][0]*points[i][1] for i in ids) < 0:
        ids.reverse()
    result = []
    while len(ids) > 3:
        for k, b in enumerate(ids):
            a, c = ids[k-1], ids[(k+1) % len(ids)]
            if cross(points[a], points[b], points[c]) <= 1e-10:
                continue
            if any(all(cross(points[u], points[v], points[p]) >= -1e-10
                       for u, v in ((a, b), (b, c), (c, a)))
                   for p in ids if p not in (a, b, c)):
                continue
            result.append((a, b, c))
            ids.pop(k)
            break
        else:
            raise ValueError("Self-intersecting or degenerate polygon")
    result.append(tuple(ids))
    return result


def plate(points, back, front, color):
    global material
    material = color
    if sum(points[i][0]*points[(i+1) % len(points)][1] -
           points[(i+1) % len(points)][0]*points[i][1] for i in range(len(points))) < 0:
        points = list(reversed(points))
    rings = [[vertex((x, y, z)) for x, y in points] for z in (back, front)]
    for a, b, c in polygon_triangles(points):
        tri(rings[0][c], rings[0][b], rings[0][a])
        tri(rings[1][a], rings[1][b], rings[1][c])
    for i in range(len(points)):
        j = (i+1) % len(points)
        quad(rings[0][i], rings[0][j], rings[1][j], rings[1][i])


def chamfer_box(center, size, color, bevel=.015):
    x, y, z = (s*.5 for s in size)
    cx, cy, cz = center
    b = min(bevel, x*.4, y*.4)
    points = [(x-b, y), (-x+b, y), (-x, y-b), (-x, -y+b),
              (-x+b, -y), (x-b, -y), (x, -y+b), (x, y-b)]
    plate([(cx+px, cy+py) for px, py in points], cz-z, cz+z, color)


# Torso and utility belt. Joint sizes match the two existing robots.
loft([(.91, .205, .135, 0), (1.03, .218, .145, 0),
      (1.18, .255, .177, 0), (1.36, .316, .194, 0),
      (1.44, .29, .16, 0), (1.49, .135, .10, 0)], "suit")
loft([(.87, .205, .132, 0), (.96, .23, .15, 0), (1.01, .22, .145, 0)], "cowl")
loft([(1.47, .088, .085, 0), (1.57, .088, .085, 0)], "cowl", 10)
for sign in (-1, 1):
    plate([(sign*x, y) for x, y in ((.026, 1.40), (.21, 1.43),
          (.288, 1.37), (.25, 1.24), (.027, 1.25))], .13, .19, "armor")
    for i in range(2):
        y = 1.12 + .062*i
        chamfer_box((sign*.078, y, .175), (.135, .048, .026), "armor", .009)
loft([(.97, .233, .16, 0), (1.035, .233, .16, 0)], "gold", 16)
for x in (-.182, -.10, .10, .182):
    chamfer_box((x, 1.005, .159), (.061, .091, .058), "gold", .009)
    chamfer_box((x, 1.031, .191), (.043, .014, .007), "gold_light", .003)
chamfer_box((0, 1.005, .184), (.092, .076, .038), "gold_light")
chamfer_box((0, 1.005, .206), (.048, .038, .007), "cowl", .006)

# Yellow chest oval and an actual concave bat silhouette, rather than a texture.
plate([(.211*cos(i*2*pi/24), 1.326+.094*sin(i*2*pi/24)) for i in range(24)],
      .192, .208, "gold_light")
bat = [(0, .028), (-.023, .05), (-.023, .014), (-.055, .015),
       (-.12, .055), (-.195, .07), (-.17, .005), (-.115, .016),
       (-.137, -.035), (-.077, -.014), (-.065, -.052), (-.021, -.031),
       (0, -.072), (.021, -.031), (.065, -.052), (.077, -.014),
       (.137, -.035), (.115, .016), (.17, .005), (.195, .07),
       (.12, .055), (.055, .015), (.023, .014), (.023, .05)]
plate([(x*.9, 1.326+y*.9) for x, y in bat], .209, .215, "cowl")

part = "head"
loft([(.006, .105, .101, 0), (.07, .145, .128, .008),
      (.18, .158, .141, 0), (.275, .133, .119, -.008),
      (.305, .078, .074, -.008)], "cowl", 12)
# Exposed jaw; brow, triangular eyes, nose ridge and short mouth.
plate([(-.091, .118), (-.097, .057), (-.054, .018),
       (.054, .018), (.097, .057), (.091, .118)], .102, .146, "skin")
for sign in (-1, 1):
    plate([(sign*x, y) for x, y in ((.025, .180), (.124, .207),
          (.105, .168), (.043, .163))], .126, .146, "eyes")
    plate([(sign*x, y) for x, y in ((.023, .184), (.129, .212),
          (.13, .226), (.019, .198))], .122, .153, "cowl")
    plate([(sign*.083, .266), (sign*.160, .449),
           (sign*.158, .258)], -.054, .008, "cowl")
material = "cowl"
base = [vertex(p) for p in ((-.023, .184, .139), (.023, .184, .139),
        (.026, .117, .143), (-.026, .117, .143))]
tip = vertex((0, .132, .195))
for i in range(4):
    tri(base[i], base[(i+1) % 4], tip)
chamfer_box((0, .058, .149), (.068, .009, .007), "mouth", .002)

for side, sign in (("l", -1), ("r", 1)):
    part = "arm_" + side
    loft([(-.31, .074, .079, 0), (-.23, .095, .097, 0),
          (-.04, .114, .112, 0), (.025, .078, .084, 0)], "suit", 10)
    loft([(-.35, .073, .075, 0), (-.285, .08, .082, 0)], "cowl", 10)
    loft([(-.535, .079, .085, .008), (-.43, .105, .106, .005),
          (-.34, .085, .088, 0)], "boots", 10)
    chamfer_box((0, -.587, .016), (.168, .131, .172), "cowl", .025)
    for y in (-.375, -.432, -.489):
        plate([(sign*.078, y+.032), (sign*.185, y+.051),
               (sign*.100, y-.024)], -.053, -.013, "cowl")

    part = "thigh_" + side
    loft([(-.376, .088, .093, 0), (-.285, .103, .105, 0),
          (-.08, .124, .124, 0), (.007, .108, .108, 0)], "suit", 10)
    part = "shin_" + side
    loft([(-.19, .081, .082, 0), (-.085, .096, .096, 0),
          (.015, .097, .102, .009)], "suit", 10)
    chamfer_box((0, -.012, .092), (.153, .133, .044), "armor", .026)
    loft([(-.411, .073, .078, -.007), (-.305, .086, .09, -.005),
          (-.14, .098, .105, .006)], "boots", 10)
    part = "foot_" + side
    chamfer_box((0, -.068, .058), (.204, .128, .308), "boots", .027)
    chamfer_box((0, -.127, .058), (.210, .021, .315), "cowl", .004)

# A closed, thin, folded cape with scalloped hem; kept behind the leg swing.
part = "cape"
cols, steps = 16, 4
grids = []
for back in (False, True):
    grid = []
    for j in range(steps+1):
        t = j/steps
        row = []
        for i in range(cols+1):
            u = 2*i/cols-1
            bottom = -1.12 + (.125 if i % 4 in (1, 3) else .19 if i % 4 == 2 else 0)
            row.append(vertex((u*(.305+.265*t), t*bottom,
                       -.01-.34*t + .024*cos(i*pi/2)*sin(pi*t) - (.012 if back else 0))))
        grid.append(row)
    grids.append(grid)
for side, grid in enumerate(grids):
    for j in range(steps):
        for i in range(cols):
            material = "cape_fold" if i % 4 in (0, 3) else "cape"
            q = (grid[j][i], grid[j+1][i], grid[j+1][i+1], grid[j][i+1])
            quad(*(reversed(q) if side else q))
material = "cape"
border = ([(0, i) for i in range(cols)] + [(j, cols) for j in range(steps)] +
          [(steps, i) for i in range(cols, 0, -1)] + [(j, 0) for j in range(steps, 0, -1)])
for k, (j, i) in enumerate(border):
    y, x = border[(k+1) % len(border)]
    quad(grids[0][j][i], grids[0][y][x], grids[1][y][x], grids[1][j][i])


def write():
    counts = Counter(p for p, _, _ in faces)
    assert all(counts[name] > 0 for name in PIVOTS)
    assert len(faces) <= 3000, len(faces)
    rows = ["# Batman: locally authored low-poly fan mesh for Forest Patrol",
            "# Rebuild with create_batman.py; assembled rest pose, +Y up, +Z forward",
            "mtllib batman.mtl"]
    rows += ["v %.6f %.6f %.6f" % v for v in vertices]
    previous = None
    for p, m, ids in faces:
        if previous is None or p != previous[0]:
            rows.append("g " + p)
        if previous is None or (p, m) != previous:
            rows.append("usemtl " + m)
        rows.append("f " + " ".join(map(str, ids)))
        previous = p, m
    (ROOT/"batman.obj").write_text("\n".join(rows)+"\n", encoding="utf-8")
    (ROOT/"batman.mtl").write_text("\n".join(
        f"newmtl {name}\nKd {r:.3f} {g:.3f} {b:.3f}\n"
        for name, (r, g, b) in PALETTE.items()), encoding="utf-8")
    print(json.dumps({"vertices": len(vertices), "triangles": len(faces),
                      "groups": dict(counts)}, indent=2))


if __name__ == "__main__":
    write()
