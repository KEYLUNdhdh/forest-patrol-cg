# Original rigid meshes for the Moss Ranger. Run alongside this file to regenerate the OBJ.
# Shapes are authored around each joint and placed in an assembled rest pose
# so an ordinary OBJ viewer can open the asset. Match the contact-plane,
# neck, shoulder, hip, knee and ankle positions in robot.cpp.
from math import cos, pi, sin
from pathlib import Path

PAL = {
    'shell': (0.96, 0.57, 0.19), 'edge': (0.72, 0.29, 0.09),
    'dark': (0.09, 0.13, 0.15), 'joint': (0.26, 0.33, 0.35),
    'light': (0.62, 0.91, 0.74), 'cream': (0.97, 0.87, 0.66),
    'accent': (0.31, 0.55, 0.38),
}
ROOT = Path(__file__).resolve().parent
rows = ['# Moss Ranger: original model made for the forest experiment',
        '# Each group is a rigid mesh in the assembled neutral pose', 'mtllib robot.mtl']
count = 0
pivots = {'body': (0, 0, 0), 'head': (0, 1.525, 0)}
for side, sign in [('l', -1), ('r', 1)]:
    pivots['arm_' + side] = (sign * .392, 1.39, 0)
    for part, height in [('thigh', .95), ('shin', .555), ('foot', .14)]:
        pivots[part + '_' + side] = (sign * .143, height, 0)
pivot = (0, 0, 0)

def vertex(x, y, z):
    global count
    count += 1
    rows.append(f'v {x+pivot[0]:.5f} {y+pivot[1]:.5f} {z+pivot[2]:.5f}')
    return count

def face(*ids):
    rows.append('f ' + ' '.join(map(str, ids)))

def group(name):
    global pivot
    pivot = pivots[name]
    rows.append(f'\ng {name}')

def prism(center, size, color, bevel=0.025):
    """Octagonal chamfered box with additional beveled end rings, +Z forward."""
    cx, cy, cz = center
    x, y, z = (d / 2 for d in size)
    b = min(bevel, x * 0.40, y * 0.40, z * 0.45)
    rows.append(f'usemtl {color}')
    rings = []
    for depth, inset in [(-z, b), (-z+b, 0), (z-b, 0), (z, b)]:
        u, v = x-inset, y-inset
        cut = min(b, u*0.5, v*0.5)
        contour = [(u, v-cut), (u-cut, v), (-u+cut, v), (-u, v-cut),
                   (-u, -v+cut), (-u+cut, -v), (u-cut, -v), (u, -v+cut)]
        rings.append([vertex(cx+px, cy+py, cz+depth) for px, py in contour])
    face(*reversed(rings[0]))
    for back, front in zip(rings, rings[1:]):
        for i in range(8):
            j = (i+1) % 8
            face(back[i], back[j], front[j], front[i])
    face(*rings[-1])

def round_pin(center, radius, width, color):
    """Cylinder with its axis along X."""
    cx, cy, cz = center
    rows.append(f'usemtl {color}')
    ids = [
        [vertex(cx + side * width / 2, cy + radius*cos(i*pi/6), cz + radius*sin(i*pi/6))
         for i in range(12)]
        for side in [-1, 1]
    ]
    face(*reversed(ids[0]))
    for i in range(12):
        j = (i+1) % 12
        face(ids[0][i], ids[0][j], ids[1][j], ids[1][i])
    face(*ids[1])

group('body')
prism((0, 1.24, 0), (.59, .50, .37), 'shell', .058)
prism((0, 1.26, .189), (.41, .30, .045), 'edge', .028)
prism((0, 1.27, .219), (.29, .17, .055), 'accent', .026)
for x in (-.079, 0, .079):
    prism((x, 1.27, .249), (.038, .082, .019), 'light', .008)
prism((0, .995, 0), (.46, .15, .30), 'dark', .032)
prism((0, 1.26, -.219), (.45, .38, .16), 'joint', .042)
prism((0, 1.26, -.295), (.31, .22, .07), 'accent', .028)
prism((0, 1.515, 0), (.22, .095, .22), 'joint', .020)

group('head')
prism((0, .159, 0), (.49, .28, .34), 'shell', .044)
prism((0, .154, .167), (.414, .169, .075), 'dark', .034)
for x in (-.108, .108):
    prism((x, .177, .206), (.107, .053, .025), 'light', .012)
prism((0, .106, .208), (.094, .020, .020), 'joint', .008)
for x in (-.243, .243):
    round_pin((x, .16, -.013), .093, .089, 'joint')
prism((.136, .321, -.037), (.044, .137, .044), 'joint', .009)
prism((.136, .401, -.037), (.064, .056, .064), 'light', .012)
prism((-.102, .293, -.008), (.11, .039, .133), 'cream', .013)

for side, sign in [('l', -1), ('r', 1)]:
    group('arm_' + side)
    round_pin((-sign*.020, 0, 0), .112, .186, 'joint')
    prism((sign*.009, -.139, 0), (.205, .279, .217), 'shell', .037)
    prism((sign*.018, -.318, 0), (.14, .120, .155), 'dark', .023)
    prism((sign*.018, -.425, .018), (.180, .163, .195), 'cream', .031)
    prism((sign*.018, -.530, .036), (.152, .089, .165), 'joint', .020)

    group('thigh_' + side)
    round_pin((0, -.016, 0), .101, .189, 'joint')
    prism((0, -.198, -.002), (.209, .353, .244), 'shell', .035)
    prism((0, -.197, .119), (.109, .155, .035), 'edge', .017)

    group('shin_' + side)
    round_pin((0, 0, 0), .092, .200, 'joint')
    prism((0, -.180, .025), (.179, .321, .206), 'cream', .032)
    prism((0, -.162, .129), (.089, .180, .035), 'accent', .015)
    prism((0, -.323, -.022), (.106, .083, .13), 'joint', .015)

    group('foot_' + side)
    prism((0, -.052, .066), (.220, .117, .337), 'dark', .025)
    prism((0, -.112, .067), (.220, .056, .340), 'joint', .018)
    prism((0, -.041, .215), (.164, .079, .086), 'edge', .017)

(ROOT / 'robot.obj').write_text('\n'.join(rows)+'\n', encoding='utf-8', newline='\n')
(ROOT / 'robot.mtl').write_text('# Diffuse colors for the Moss Ranger shell and joints\n' +
    '\n\n'.join(f'newmtl {name}\nKd {r:.2f} {g:.2f} {b:.2f}' for name, (r, g, b) in PAL.items())+'\n',
    encoding='utf-8', newline='\n')

