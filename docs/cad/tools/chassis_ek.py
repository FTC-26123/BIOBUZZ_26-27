"""Chassis features needed by phases E-H (decisions #29, #30), consumed by halves.deck_half / brace_half through the
optional hooks deck_extra(um) / brace_extra(um). Load BEFORE calling halves.rebuild (same globals).

Deck (right half; the left half is the same file mirrored in X):
  - 8 turret outer-race holes: 3208-0004-0001 pattern (+/-68, +/-24), (+/-24, +/-68) turned TURRET_ANG (45 deg)
  - servo body cutout SERVO_CUT_L x SERVO_CUT_W, long axis radial, centre on radius TURRET_GEAR_R + SERVO_OFF
    (left half: the same cutout sits under the 03_Sheet/50-EncoderPlate)
  - 2 encoder-plate holes at turret-local (ENC_HOLE_R, +/-ENC_HOLE_DY) turned TURRET_ANG
  - switch pocket holes + lead grommet (H3)
Front brace: 1 hole per half for the transfer-wall bracket foot (X WALL_BRKT_X, mid height).
"""
import math

VARS = [
    ('FB_Z0', '100 mm', '#29 front brace bottom (was 85: a POLLEN on the incline tops out at 93.9 under it)'),
    ('FB_Z1', '135 mm', '#29 front brace top'),
    ('FB_RELIEF_Z', 'FB_Z0 + 6 mm', '#32 front brace web: ball relief top (POLLEN envelope on the incline reaches Z 101.7 at the web)'),
    ('FB_RELIEF_HW', '26 mm', '#32 front brace web: ball relief half width'),
    ('FSPL_Z0', 'FB_Z0 + 8 mm', '#32 front brace splice bottom (ball envelope 103.8 at its rear face)'),
    ('FSPL_HOLE_ZA', 'FB_Z1 - 20 mm', '#32 front brace splice lower bolts'),
    ('FSPL_HOLE_ZB', 'FB_Z1 - 5 mm', '#32 front brace splice upper bolts'),
    ('TURRET_ANG', '45 deg', '#30 turret servo pinion angle from +X about the turret axis (encoder at 180 deg - this)'),
    ('TURRET_GEAR_R', '96 mm', '#30 64T pinion centre radius (3208 STEP: 176T + 64T, MOD 0.8)'),
    ('TURRET_RACE_A', '68 mm', '#30 outer-race hole pattern (STEP)'),
    ('TURRET_RACE_B', '24 mm', '#30 outer-race hole pattern (STEP)'),
    ('TURRET_ORIGIN_Z', 'DECK_Z + 20 mm', '#33 top of the 2325 ring gear (STEP planar faces: race bottom 0, gear top 20.0)'),
    ('SERVO_OFF', '10 mm', '#30 servo body centre outboard of its spline (2000-0025-0003 STEP)'),
    ('SERVO_CUT_L', '41 mm', '#30 deck cutout for the servo body, radial'),
    ('SERVO_CUT_W', '21 mm', '#30 deck cutout for the servo body, tangential'),
    ('ENC_HOLE_R', '112 mm', '#30 encoder plate bolts, radius'),
    ('ENC_HOLE_DY', '20 mm', '#30 encoder plate bolts, half spacing'),
    ('WALL_BRKT_X', 'CH_INNER / 2 + PLATE_T + 19.875 mm', '#29 transfer-wall bracket foot hole = turret race hole X (65.05)'),
    ('SW_HOLE_Y', '-170 mm', '#31 switch pocket bolts Y'),
    ('SW_HOLE_X1', '154 mm', '#31 switch pocket bolt X'),
    ('SW_HOLE_X2', '170 mm', '#31 switch pocket bolt X'),
    ('GROMMET_X', '90 mm', '#31 lead grommet X'),
    ('GROMMET_Y', '-180 mm', '#31 lead grommet Y'),
    ('GROMMET_D', '12 mm', '#31 lead grommet hole'),
]


def _rot(x, y, a):
    return x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)


def turret_xy(um, lx, ly, mirror=False):
    """Turret-local (x, y) of the vendor assembly -> world (X, Y) with the assembly turned TURRET_ANG."""
    E = lambda e: um.evaluateExpression(e, 'mm') * 10
    a = um.evaluateExpression('TURRET_ANG', 'rad')
    x, y = _rot(lx, ly, a)
    return (-x if mirror else x), y + E('TURRET_Y')


def deck_extra(um):
    E = lambda e: um.evaluateExpression(e, 'mm') * 10
    A, B = E('TURRET_RACE_A'), E('TURRET_RACE_B')
    race = [turret_xy(um, sx * a, sy * b) for a, b in ((A, B), (B, A)) for sx in (1, -1) for sy in (1, -1)]
    race = [p for p in race if p[0] > 1]
    enc = [turret_xy(um, E('ENC_HOLE_R'), s * E('ENC_HOLE_DY')) for s in (1, -1)]
    sw = [(E('SW_HOLE_X1'), E('SW_HOLE_Y')), (E('SW_HOLE_X2'), E('SW_HOLE_Y'))]
    sw += [(E('POST_X'), E('POST_Y') + s * E('POST_BOLT_DY')) for s in (1, -1)]      # #33 stop post foot (turret.VARS)
    a = um.evaluateExpression('TURRET_ANG', 'rad')
    c = turret_xy(um, E('TURRET_GEAR_R') + E('SERVO_OFF'), 0)
    return {'holes': race + enc + sw, 'big': [(E('GROMMET_X'), E('GROMMET_Y'), E('GROMMET_D'))],
            'cut': (c[0], c[1], E('SERVO_CUT_L'), E('SERVO_CUT_W'), a)}


def brace_extra(um):
    E = lambda e: um.evaluateExpression(e, 'mm') * 10
    return [(E('WALL_BRKT_X'), (E('FB_Z0') + E('FB_Z1')) / 2)]
