#!/usr/bin/env python3
"""
Generate worlds/robocon2027.sdf from the ABU Robocon 2027 dimensions.

All lengths are metres. Origin: field centre at ground level. +x points to the
Blue side, +y to the Storage Area / Mustika Pillar side (top of Figure 3.1).
"Fig" refers to the Appendix V1.1, "RB" to the Rulebook V1.1.

Usage: generate_world.py [output.sdf]
"""

import math
from pathlib import Path
import sys

# --- Field (Fig 3.1, 3.6) ---
FIELD = 11.0
HALF = FIELD / 2
L1_SIZE, L1_H = 6.0, 0.6
L2_SIZE, L2_H = 3.0, 0.3
L1, L2 = L1_SIZE / 2, L2_SIZE / 2
L2_TOP = L1_H + L2_H

# --- Ground Area (Fig 3.2) ---
START, START_GAP = 0.7, 0.1
STORAGE_X, STORAGE_Y = 2.0, 1.0
SKY_AREA, SKY_AREA_OFF, SKY_CELL = 1.2, 0.65, 0.2
MUSTIKA_AREA, MUSTIKA_AREA_OFF = 1.0, 0.75
SKY_Y = -HALF + SKY_AREA_OFF + SKY_AREA / 2
MUSTIKA_Y = HALF - MUSTIKA_AREA_OFF - MUSTIKA_AREA / 2

# --- Level 1 (Fig 3.3, 3.7, 3.8) ---
SPOT = 0.5
L1_SHARED_X, L1_SHARED_Y = 1.0, 0.75
L1_RETRY, L1_RETRY_X = 0.7, 1.5
SIDE_W = 1.0                    # width of ramp, Transfer Area and stairs
SIDE_MARGIN = 0.3               # L1 edge to ramp foot / to first step
RAMP_L, TRANSFER_L = 3.5, 1.0
STEP_L, STEP_H, STEPS = 0.3, 0.15, 3
RAMP_FOOT_Y = L1 - SIDE_MARGIN
TRANSFER_TOP_Y = RAMP_FOOT_Y - RAMP_L
TRANSFER_BOT_Y = TRANSFER_TOP_Y - TRANSFER_L

# --- Pillars (Fig 3.5) ---
PILLAR_R, CUP_R, CUP_DEPTH = 0.135, 0.09, 0.1
MUSTIKA_PILLAR_H, CENTRAL_PILLAR_H = 0.5, 0.8

# --- Fences (Fig 3.9, 3.10) ---
BOUND_T, BOUND_H = 0.05, 0.1
BAR_T, BAR_H = 0.03, 0.05       # L1 Perimeter Barrier and Center Dividers
L1_DIVIDER = 0.72

# --- Game objects (Fig 2.1 and the table in Appendix section 2) ---
EARTH, EARTH_MASS = 0.35, 0.6
SKY, SKY_MASS = 0.2, 0.22
BALL_R, BALL_MASS = 0.105, 0.27  # mass: middle of 260-280 g (RB section 2)

# --- Modelling choices, NOT from the documents (see README) ---
SLAB = 0.1                      # ground thickness, below z = 0
PAINT = 0.002                   # painted areas: visual only, per layer
RAMP_T, RAMP_FILL = 0.05, 12    # ramp slab thickness, filler boxes below it
RIM_BOXES = 24                  # boxes forming the ring round a receptacle

# --- Colours: RB section 14 unless noted ---
C = {
    'ground_red': (240, 210, 210), 'ground_blue': (170, 210, 230),
    'shared': (245, 240, 200),
    'zone_red': (223, 34, 34), 'zone_blue': (50, 0, 255),
    'storage_red': (240, 210, 210), 'storage_blue': (170, 210, 230),
    'stairs_red': (235, 180, 160), 'stairs_blue': (150, 215, 220),
    'ramp_red': (200, 150, 140), 'ramp_blue': (130, 180, 200),
    'l1_red': (235, 180, 160), 'l1_blue': (150, 215, 220),
    'transfer_red': (245, 170, 60), 'transfer_blue': (60, 170, 245),
    'spot': (40, 100, 50), 'grey': (190, 190, 185), 'brown': (100, 62, 0),
    # Not in section 14: sampled from the photos on Appendix page 10.
    'earth_red': (227, 50, 53), 'earth_blue': (83, 115, 194),
    'sky_red': (235, 67, 59), 'sky_blue': (48, 60, 111),
    # Approximate sRGB of Pantone 1235C (main ball colour, RB section 14).
    'ball': (255, 184, 28),
}

# RB Figure 4, rows from +y to -y: direction in which the red half points.
SKY_LAYOUT = [
    ['+y', None, '-x', None, '-y'],
    [None, '+x', None, '+x', None],
    ['-y', None, None, None, '+y'],
    [None, '-x', None, '-x', None],
    ['+y', None, '+x', None, '-y'],
]
# Roll/pitch that turns the red (local +z) half to that direction.
SKY_RPY = {
    '+x': (0, math.pi / 2), '-x': (0, -math.pi / 2),
    '+y': (-math.pi / 2, 0), '-y': (math.pi / 2, 0),
}


def nums(*values):
    """Format numbers for SDF."""
    return ' '.join(f'{round(v, 6) + 0.0:g}' for v in values)


def linear(c):
    """Convert an 8-bit sRGB channel to the linear value gz sim renders."""
    c /= 255
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def material(color):
    """Return an SDF material for a named colour."""
    rgba = ' '.join(f'{linear(c):.4f}' for c in C[color]) + ' 1'
    return (f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse>'
            '<specular>0.05 0.05 0.05 1</specular></material>')


def box_geom(size):
    """Return an SDF box geometry."""
    return f'<geometry><box><size>{nums(*size)}</size></box></geometry>'


class Static:
    """A static single-link model built from primitives in world coordinates."""

    def __init__(self, name):
        """Create an empty model."""
        self.name = name
        self.parts = []

    def shape(self, name, geom, pose, color, collide=True):
        """Add one visual and, unless it is only paint, its collision."""
        pose = f'<pose>{nums(*pose)}</pose>'
        if collide:
            self.parts.append(
                f'<collision name="{name}_collision">{pose}{geom}</collision>')
        self.parts.append(
            f'<visual name="{name}_visual">{pose}{geom}{material(color)}</visual>')

    def box(self, name, x, y, z, color, collide=True):
        """Add an axis-aligned box given its (min, max) on every axis."""
        spans = [sorted(s) for s in (x, y, z)]
        centre = [(a + b) / 2 for a, b in spans]
        size = [b - a for a, b in spans]
        self.shape(name, box_geom(size), (*centre, 0, 0, 0), color, collide)

    def paint(self, name, x, y, z, color, layer=1):
        """Add a painted area: visual only, so the floor stays flat."""
        self.box(name, x, y, (z, z + layer * PAINT), color, collide=False)

    def sdf(self):
        """Return the model as SDF."""
        body = '\n        '.join(self.parts)
        return (f'    <model name="{self.name}">\n      <static>true</static>\n'
                f'      <link name="link">\n        {body}\n'
                '      </link>\n    </model>')


def sides():
    """Yield (team, x sign): Red on the left, Blue on the right."""
    return (('red', -1), ('blue', 1))


def ground():
    """Ground Areas with their zones."""
    m = Static('ground_area')
    for team, s in sides():
        m.box(f'ground_{team}', (0, s * HALF), (-HALF, HALF), (-SLAB, 0),
              f'ground_{team}')
        for i in (0, 1):
            outer = HALF - i * (START + START_GAP)
            m.paint(f'start_retry_{team}_{i + 1}',
                    (s * outer, s * (outer - START)), (-HALF, -HALF + START),
                    0, f'zone_{team}')
        m.paint(f'storage_{team}', (s * HALF, s * (HALF - STORAGE_X)),
                (HALF - STORAGE_Y, HALF), 0, f'storage_{team}')
    for name, y, size in (('shared_sky', SKY_Y, SKY_AREA),
                          ('shared_mustika', MUSTIKA_Y, MUSTIKA_AREA)):
        m.paint(name, (-size / 2, size / 2), (y - size / 2, y + size / 2),
                0, 'shared')
    return m


def boundary():
    """Game Field Boundary; its inner face encloses exactly 11 x 11 m."""
    m = Static('game_field_boundary')
    out = HALF + BOUND_T
    z = (0, BOUND_H)
    for name, s in (('pos', 1), ('neg', -1)):
        m.box(f'y_{name}', (-out, out), (s * HALF, s * out), z, 'brown')
        m.box(f'x_{name}', (s * HALF, s * out), (-HALF, HALF), z, 'brown')
    return m


def dividers():
    """Center Dividers on the ground and on Level 1 (Fig 3.9)."""
    m = Static('center_divider')
    x = (-BAR_T / 2, BAR_T / 2)
    z = (0, BAR_H)
    half_m, half_s = MUSTIKA_AREA / 2, SKY_AREA / 2
    for i, y in enumerate((
            (HALF, MUSTIKA_Y + half_m), (MUSTIKA_Y - half_m, L1),
            (-L1, SKY_Y + half_s), (SKY_Y - half_s, -HALF))):
        m.box(f'ground_{i + 1}', x, y, z, 'brown')
    z = (L1_H, L1_H + BAR_H)
    for i, s in enumerate((1, -1)):
        m.box(f'l1_{i + 1}', x, (s * L2, s * (L2 + L1_DIVIDER)), z, 'brown')
    return m


def level_1():
    """Level 1 platform, its painted areas and the perimeter barrier."""
    m = Static('level_1')
    m.box('platform', (-L1, L1), (-L1, L1), (0, L1_H), 'grey')
    inner = L1 - BAR_T
    z = (L1_H, L1_H + BAR_H)
    for team, s in sides():
        m.paint(f'floor_{team}', (0, s * L1), (-L1, L1), L1_H, f'l1_{team}')
        m.paint(f'retry_{team}', (s * L1_RETRY_X, s * (L1_RETRY_X + L1_RETRY)),
                (inner - L1_RETRY, inner), L1_H, f'zone_{team}', 2)
        for end, t in (('top', 1), ('bottom', -1)):
            m.paint(f'spot_{team}_{end}', (s * (inner - SPOT), s * inner),
                    (t * (inner - SPOT), t * inner), L1_H, 'spot', 2)
        x = (s * inner, s * L1)
        m.box(f'barrier_{team}_ramp', x, (TRANSFER_TOP_Y, L1), z, 'grey')
        m.box(f'barrier_{team}_stairs', x, (-L1, TRANSFER_BOT_Y), z, 'grey')
    for end, t in (('top', 1), ('bottom', -1)):
        m.paint(f'shared_{end}', (-L1_SHARED_X / 2, L1_SHARED_X / 2),
                (t * (inner - L1_SHARED_Y), t * inner), L1_H, 'shared', 2)
        m.paint(f'spot_shared_{end}', (-SPOT / 2, SPOT / 2),
                (t * (inner - SPOT), t * inner), L1_H, 'spot', 3)
        m.box(f'barrier_{end}', (-inner, inner), (t * inner, t * L1), z,
              'grey')
    return m


def access(team, s):
    """Ramp, Transfer Area and stairs of one team (Fig 3.3, 3.7, 3.8)."""
    m = Static(f'access_{team}')
    x = (s * L1, s * (L1 + SIDE_W))
    ramp = f'ramp_{team}'
    # Tilted slab whose top face runs from the foot (z = 0) to Level 1.
    angle = math.atan2(L1_H, RAMP_L)
    cy = RAMP_FOOT_Y - RAMP_L / 2 - math.sin(angle) * RAMP_T / 2
    cz = L1_H / 2 - math.cos(angle) * RAMP_T / 2
    size = (SIDE_W, math.hypot(RAMP_L, L1_H), RAMP_T)
    m.shape('ramp', box_geom(size),
            (s * (L1 + SIDE_W / 2), cy, cz, -angle, 0, 0), ramp)
    # Boxes filling the space below the slab; they stay under its top face.
    for i in range(1, RAMP_FILL):
        y = [RAMP_FOOT_Y - RAMP_L * k / RAMP_FILL for k in (i, i + 1)]
        m.box(f'ramp_fill_{i}', x, y,
              (0, L1_H * i / RAMP_FILL - 0.002), ramp)
    y = (TRANSFER_BOT_Y, TRANSFER_TOP_Y)
    m.box('transfer_body', x, y, (0, L1_H), ramp)
    m.paint('transfer_area', x, y, L1_H, f'transfer_{team}')
    for i in range(STEPS):
        top = TRANSFER_BOT_Y - i * STEP_L
        m.box(f'step_{STEPS - i}', x, (top - STEP_L, top),
              (0, (STEPS - i) * STEP_H), f'stairs_{team}')
    return m


def level_2():
    """Level 2 platform with its four corner Building Spots (Fig 3.4)."""
    m = Static('level_2')
    m.box('platform', (-L2, L2), (-L2, L2), (L1_H, L2_TOP), 'grey')
    for team, s in sides():
        for end, t in (('top', 1), ('bottom', -1)):
            m.paint(f'spot_{team}_{end}', (s * (L2 - SPOT), s * L2),
                    (t * (L2 - SPOT), t * L2), L2_TOP, 'spot')
    return m


def pillar(name, y, base, height):
    """Pillar (Fig 3.5): a solid cylinder plus a ring of boxes as receptacle."""
    m = Static(name)
    solid = height - CUP_DEPTH
    m.shape('body', '<geometry><cylinder>'
            f'<radius>{PILLAR_R}</radius><length>{nums(solid)}</length>'
            '</cylinder></geometry>', (0, y, base + solid / 2, 0, 0, 0),
            'brown')
    half = math.pi / RIM_BOXES
    outer = PILLAR_R * math.cos(half)  # box corners end on the Ø270 circle
    size = (outer - CUP_R, 2 * PILLAR_R * math.sin(half), CUP_DEPTH)
    r = (outer + CUP_R) / 2
    for i in range(RIM_BOXES):
        a = 2 * half * i
        m.shape(f'rim_{i + 1}', box_geom(size),
                (r * math.cos(a), y + r * math.sin(a),
                 base + height - CUP_DEPTH / 2, 0, 0, a), 'brown')
    return m


def dynamic(name, pose, mass, inertia, body):
    """Return a movable single-link model."""
    i = f'{inertia:.6g}'
    return f"""    <model name="{name}">
      <pose>{nums(*pose)}</pose>
      <link name="link">
        <inertial><mass>{mass}</mass><inertia>
          <ixx>{i}</ixx><iyy>{i}</iyy><izz>{i}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia></inertial>
        {body}
      </link>
    </model>"""


def block(name, pose, size, mass, visuals):
    """Return a cardboard cube; inertia of a thin-walled hollow cube."""
    body = (f'<collision name="collision">{box_geom([size] * 3)}</collision>'
            + visuals)
    return dynamic(name, pose, mass, 5 / 18 * mass * size ** 2, body)


def earth_blocks():
    """
    Place 20 Earth Blocks per team: 5 x 2 columns, two blocks high.

    The documents do NOT give block positions (RB 4.1.3: the team chooses).
    This grid is the only axis-aligned one that fits the Storage Area with the
    maximum stack height of two; the equal gaps are a placeholder.
    """
    cols, rows = 5, 2
    gap_x = (STORAGE_X - cols * EARTH) / (cols + 1)
    gap_y = (STORAGE_Y - rows * EARTH) / (rows + 1)
    out = []
    for team, s in sides():
        n = 0
        for layer in range(2):
            for row in range(rows):
                for col in range(cols):
                    n += 1
                    x = HALF - gap_x - EARTH / 2 - col * (EARTH + gap_x)
                    y = HALF - gap_y - EARTH / 2 - row * (EARTH + gap_y)
                    z = EARTH * (layer + 0.5)
                    visual = (f'<visual name="visual">{box_geom([EARTH] * 3)}'
                              f'{material("earth_" + team)}</visual>')
                    out.append(block(
                        f'earth_block_{team}_{n:02d}', (s * x, y, z, 0, 0, 0),
                        EARTH, EARTH_MASS, visual))
    return out


def sky_blocks():
    """Place 12 Sky Blocks (Fig 3.2c), colours oriented as in RB Figure 4."""
    half = (SKY, SKY, SKY / 2)
    visuals = ''.join(
        f'<visual name="{c}_half"><pose>0 0 {s * SKY / 4:g} 0 0 0</pose>'
        f'{box_geom(half)}{material("sky_" + c)}</visual>'
        for c, s in (('red', 1), ('blue', -1)))
    out = []
    for r, row in enumerate(SKY_LAYOUT):
        for c, red_dir in enumerate(row):
            if red_dir:
                pose = ((c - 2) * SKY_CELL, SKY_Y + (2 - r) * SKY_CELL,
                        SKY / 2, *SKY_RPY[red_dir], 0)
                out.append(block(f'sky_block_{len(out) + 1:02d}', pose, SKY,
                                 SKY_MASS, visuals))
    return out


def mustika():
    """Place the Mustika on the receptacle rim of the Mustika Pillar."""
    geom = f'<geometry><sphere><radius>{BALL_R}</radius></sphere></geometry>'
    z = MUSTIKA_PILLAR_H + math.sqrt(BALL_R ** 2 - CUP_R ** 2)
    body = (f'<collision name="collision">{geom}</collision>'
            f'<visual name="visual">{geom}{material("ball")}</visual>')
    return dynamic('mustika', (0, MUSTIKA_Y, z, 0, 0, 0), BALL_MASS,
                   2 / 3 * BALL_MASS * BALL_R ** 2, body)


def world():
    """Return the complete SDF document."""
    statics = [ground(), boundary(), dividers(), level_1(), level_2(),
               pillar('mustika_pillar', MUSTIKA_Y, 0, MUSTIKA_PILLAR_H),
               pillar('central_pillar', 0, L2_TOP, CENTRAL_PILLAR_H)]
    statics += [access(team, s) for team, s in sides()]
    models = [m.sdf() for m in statics]
    models += earth_blocks() + sky_blocks() + [mustika()]
    body = '\n'.join(models)
    return f"""<?xml version="1.0"?>
<!-- GENERATED by scripts/generate_world.py. Edit that file, not this one. -->
<sdf version="1.10">
  <world name="robocon2027">
    <physics name="default" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system"
            name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system"
            name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-cpu-lidar-system"
            name="gz::sim::systems::CpuLidar"/>
    <plugin filename="gz-sim-imu-system"
            name="gz::sim::systems::Imu"/>
    <scene>
      <ambient>0.77 0.77 0.77 1</ambient>
      <background>0.8 0.8 0.8 1</background>
      <shadows>true</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <intensity>1.29</intensity>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>-0.3 0.3 -0.9</direction>
    </light>
{body}
  </world>
</sdf>
"""


if __name__ == '__main__':
    default = Path(__file__).resolve().parent.parent / 'worlds/robocon2027.sdf'
    target = Path(sys.argv[1]) if len(sys.argv) > 1 else default
    target.write_text(world())
    print(f'Wrote {target}')
