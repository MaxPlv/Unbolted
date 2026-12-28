"""Porsche 911 SC (1983, USA): what is inside the doors and on their faces: lock with its rods (804-05/16-32), power window lifter (804-10/10-19),
mounts of the window frame (804-15/4-15), door arrester and plugs (804-00/12-15, 31), door contact (903-05/41-44).

Shapes by the diagrams 804-05, 804-10 and 804-15 (sizes +-25 %) [S]; places by photos 156 (BaT-165) and 164 (BaT-162) and by the room in the door [F, E].
Everything is laid out on the right door and mirrored; h is the distance from the stamped inner panel, minus = towards the outer skin.
"""
import math
import numpy as np
from carkit import lib
from carkit.lib import Asm
from . import door_trims as D
from . import fit
from . import kit as T
from . import skins as K
from .body import DOOR_BOLTS, FRAME_FOOT, INNER, LOCK_SCREWS, PLUGS, PLUGS_F, _REAR, _pt, inner_panel, lock_axis, rear_wall, screw

SIDES = D.SIDES
PIVOT, SLIDE = (1.1950, .6360), (1.5000, .6360)                                                                     # feet of the two arms
PINION = (1.0950, .6360)
H0 = -.0122                                                                                                         # cabin side of the carrier plate
BASE_BOLTS, GUIDE_BOLTS = DOOR_BOLTS[4:8], DOOR_BOLTS[8:]
RAIL_X = (1.1950, 1.5000)
on, frame = D.on, D.frame


def P(x, z, h, s):
    return frame(x, z, h, s)[0]


def arm(name, a, b, w0, w1, t, s, asm, mat="zinc"):
    """Pressed arm from a to b (points of the right door), rounded ends of radius w0 and w1, thickness t towards the cabin."""
    a, b = np.array(a, float), np.array(b, float)
    L = np.linalg.norm(b - a)
    ex = (b - a) / L
    n = np.array([0, -1.0, 0]) - ex * -ex[1]
    n /= np.linalg.norm(n)
    ey = np.cross(n, ex)
    k = np.array([1, s, 1.0])
    pts = [(w0 * math.cos(q), w0 * math.sin(q)) for q in np.radians(np.linspace(90, 270, 13))] + [(L + w1 * math.cos(q), w1 * math.sin(q)) for q in np.radians(np.linspace(-90, 90, 13))]
    ob = T.pl(name, pts, tuple(a * k), tuple(ex * k), tuple(ey * k), 0, t, n=tuple(n * k), mat=mat, asm=asm, bevel=.0005)
    for e in (-1, 1):                                                                                               # stiffening ribs along the edges
        q = [(.030, e * (w0 * .62 - .0012)), (L - .030, e * (w1 * .55 - .0012)), (L - .030, e * (w1 * .55 + .0012)), (.030, e * (w0 * .62 + .0012))]
        T.pl(f"{name}_rib{e:+d}", q, tuple(a * k), tuple(ex * k), tuple(ey * k), t - .0002, t + .0010, n=tuple(n * k), mat=mat, asm=asm, bevel=.0004)
    return ob


def lifter(sd, s, R):
    """804-10/11A, 13-15, 17-19: carrier plate, arm with toothed sector, cross arm, guide bar, stop wedge; the rollers run in the rail of the glass."""
    a = Asm(f"window_lifter_{sd}", "Window lifter", "body", parent=D.door(sd), info={"Type": "Two crossed arms", "Fixed with": "6 bolts M6"}, out=(0, -s, -.2))
    top = []
    for x in RAIL_X:
        p, n = _pt(R, x, .852)
        top.append(p + np.array([0, 0, -.0165]) - n * .0095)                                                        # middle of the channel, see body.RAIL
    y0 = float(D.place(*PIVOT, 0)[1])
    A0, A1 = np.array([PIVOT[0], y0 + .0062, PIVOT[1]]), top[1] + [0, -.0085, 0]
    B0, B1 = np.array([SLIDE[0], y0 + .0140, SLIDE[1]]), top[0] + [0, -.0060, 0]
    arm(f"wl_arm_{sd}", A0, A1, .0200, .0115, .0022, s, a)
    arm(f"wl_cross_{sd}", B0, B1, .0115, .0115, .0022, s, a)
    k = np.array([1, s, 1.0])
    for nm, c in zip("AB", top):                                                                                    # rollers in the rail
        lib.cyl(f"wl_roller_{sd}{nm}", tuple((c + [0, .0028, 0]) * k), tuple((c + [0, -.0028, 0]) * k), .0092, 28, .0010, mat="plastic_white", asm=a)
        lib.cyl(f"wl_pin_{sd}{nm}", tuple((c + [0, .0034, 0]) * k), tuple((c + [0, -.0118, 0]) * k), .0036, 16, .0004, mat="zinc", asm=a)
    m = (A0 + A1 + B0 + B1) / 4
    lib.cyl(f"wl_joint_{sd}", tuple((m + [0, .0075, 0]) * k), tuple((m + [0, -.0060, 0]) * k), .0070, 24, .0008, mat="zinc", asm=a)
    # toothed sector, one piece with the arm, its teeth in front
    w = np.radians(np.linspace(118, 240, 243))
    r = [.0922 if i % 4 in (1, 2) else .0876 for i in range(len(w))]
    pts = [(q * math.cos(t), q * math.sin(t)) for q, t in zip(r, w)] + [(.0170 * math.cos(t), .0170 * math.sin(t)) for t in np.radians(np.linspace(268, 92, 14))]
    slot = [(.064 * math.cos(t), .064 * math.sin(t)) for t in np.radians(np.linspace(136, 222, 18))] + [(.038 * math.cos(t), .038 * math.sin(t)) for t in np.radians(np.linspace(222, 136, 18))]
    T.pl(f"wl_sector_{sd}", pts, tuple(A0 * k), (1, 0, 0), (0, 0, 1), 0, .0022, n=(0, -s, 0), holes=[slot], mat="zinc", asm=a, bevel=0)
    # carrier plate with weld nuts on spacers
    ox, oz = 1.1150, .6450
    plate = [(-.0980, -.0330), (-.0600, -.0540), (.0900, -.0540), (.1010, -.0400), (.1010, .0440), (.0850, .0540), (-.0600, .0540), (-.0980, .0380)]
    screws = motor_screws()
    holes = [(PINION[0] - ox, PINION[1] - oz, .0130)] + [(x - ox, z - oz, .0034) for x, z in BASE_BOLTS] + [(x - ox, z - oz, .0033) for x, z in screws] + [(-.0800, .0040, .0090)]
    on(f"wl_plate_{sd}", plate, ox, oz, H0 - .0018, H0, s, r=.010, holes=holes, mat="zinc", asm=a, bevel=.0005)
    for j, (u0, u1, v) in enumerate(((-.0560, .0640, .0470), (-.0560, .0640, -.0470))):                               # stiffening beads
        on(f"wl_bead_{sd}{j}", [(u0, v - .0024), (u1, v - .0024), (u1, v + .0024), (u0, v + .0024)], ox, oz, H0 - .0002, H0 + .0016, s, r=.0022, mat="zinc", asm=a, bevel=.0008)
    for j, (x, z) in enumerate(BASE_BOLTS):
        lib.ring(f"wl_spacer_{sd}{j}", tuple(P(x, z, -.0011, s)), tuple(P(x, z, H0, s)), .0072, .0032, seg=20, mat="zinc", asm=a)
    for j, (x, z) in enumerate(BASE_BOLTS + GUIDE_BOLTS):                                                           # 13 with lock ring 14 and washer 15, from the cabin side
        p, n, _, _ = frame(x, z, 0, s)
        T.bolt(f"wl_bolt_{sd}{j}", tuple(p), tuple(n), .010, a, mat="zinc", h=.0034, washer=.0060, shank=.0030, L=.0132, wt=.0010)
    lib.cyl(f"wl_pivot_{sd}", tuple(P(*PIVOT, H0 - .0034, s)), tuple(P(*PIVOT, -.0030, s)), .0080, 24, .0008, mat="zinc", asm=a)
    # guide bar of the cross arm: channel open to the outside
    ux, uz = 1.4600, .6360
    on(f"wl_bar_{sd}", lib.rect2d(-.0950, .1000, -.0130, .0130, .0030, 3), ux, uz, -.0026, -.0012, s, holes=[(x - ux, z - uz, .0032) for x, z in GUIDE_BOLTS], mat="zinc", asm=a, bevel=0)
    for g in (-1, 1):
        on(f"wl_bar_lip_{sd}{g:+d}", [(-.0950, g * .0130), (.1000, g * .0130), (.1000, g * .0116), (-.0950, g * .0116)], ux, uz, -.0105, -.0025, s, mat="zinc", asm=a, bevel=0)
    for j, (x, z) in enumerate(GUIDE_BOLTS):
        T.nut(f"wl_bar_nut_{sd}{j}", tuple(P(x, z, -.0026, s)), tuple(-frame(x, z, 0, s)[1]), .0100, a, h=.0045, bore=.0030)
    lib.cyl(f"wl_slider_{sd}", tuple(P(*SLIDE, -.0112, s)), tuple(P(*SLIDE, -.0034, s)), .0100, 24, .0010, mat="plastic_white", asm=a)
    lib.cyl(f"wl_slider_pin_{sd}", tuple(P(*SLIDE, -.0162, s)), tuple(P(*SLIDE, -.0040, s)), .0035, 14, .0004, mat="zinc", asm=a)
    # 17 stop wedge, 18 and 19: 2 screws
    on(f"wl_wedge_{sd}", [(-.0255, -.0145), (.0255, -.0145), (.0255, .0060), (-.0255, .0145)], 1.2900, .5850, -.0130, -.0011, s, r=.003, mat="rubber", asm=a, bevel=.0010)
    for j, u in enumerate((-.0130, .0130)):
        p, n, _, _ = frame(1.2900 + u, .5830, -.0130, s)
        T.allen(f"wl_wedge_screw_{sd}{j}", tuple(p), tuple(-n), .0045, a, mat="zinc", h=.0035, washer=.0060)
    return a


def motor_screws():
    return [(PINION[0] + .0300 * math.cos(t), PINION[1] + .0300 * math.sin(t)) for t in np.radians((35, 155, 275))]


def motor(sd, s, parent):
    """804-10/16 with its 3 screws 12: worm gear housing with spokes, flat motor in front of it hanging down, two leads with plugs; L180 W110 [S]."""
    a = Asm(f"window_motor_{sd}", "Window motor", "electrics", parent=parent, info={"Fixed with": "3 screws M6"}, out=(0, s, -.3))
    x, z = PINION
    p, n, ex, ey = frame(x, z, H0 - .0019, s)
    lib.lathe(f"wm_gear_{sd}", [(0, 0), (.0390, 0), (.0400, -.0010), (.0400, -.0170), (.0385, -.0200), (.0300, -.0215), (.0130, -.0215), (.0120, -.0290), (0, -.0290)], origin=tuple(p), axis=tuple(n), seg=56, mat="alu_cast", asm=a)
    for i in range(10):
        t = math.radians(36 * i)
        u = ex * math.cos(t) + ey * math.sin(t)
        T.pl(f"wm_rib_{sd}{i}", [(.0110, -.0210), (.0375, -.0190), (.0365, -.0232), (.0300, -.0262), (.0110, -.0276)], tuple(p), tuple(u), tuple(n), -.0010, .0010, n=tuple(np.cross(n, u)), mat="alu_cast", asm=a, bevel=0)
    tooth = [((.0104 if i % 4 in (1, 2) else .0080) * math.cos(t), (.0104 if i % 4 in (1, 2) else .0080) * math.sin(t)) for i, t in enumerate(np.linspace(0, 2 * math.pi, 48, endpoint=False))]
    T.pl(f"wm_pinion_{sd}", tooth, tuple(p), tuple(ex), tuple(ey), -.0010, .0102, n=tuple(n), mat="steel", asm=a, bevel=0)
    for i, (u, w) in enumerate(motor_screws()):
        q, m, _, _ = frame(u, w, H0, s)
        lib.cyl(f"wm_boss_{sd}{i}", tuple(q - m * .0240), tuple(q - m * .0019), .0066, 18, .0006, mat="alu_cast", asm=a)
        T.bolt(f"wm_screw_{sd}{i}", tuple(q), tuple(m), .0095, a, mat="zinc", h=.0040, washer=.0062, shank=.0030, L=.012, wt=.0010)
    # flat motor: oval sections along its axis, the worm housing on top
    c = p - ex * .0330 - n * .0180 + ey * .0080

    def oval(d, w, t, m=28):
        q = c - ey * d
        return [tuple(q + ex * w * math.copysign(abs(math.cos(f)) ** .55, math.cos(f)) + n * t * math.copysign(abs(math.sin(f)) ** .55, math.sin(f))) for f in np.linspace(0, 2 * math.pi, m, endpoint=False)]
    lib.loft(f"wm_worm_{sd}", [oval(d, w, t) for d, w, t in ((-.0300, .0060, .0060), (-.0290, .0085, .0085), (.0060, .0110, .0105), (.0200, .0230, .0140), (.0290, .0385, .0162), (.0330, .0400, .0164))], mat="alu_cast", asm=a, smooth=40)
    lib.loft(f"wm_body_{sd}", [oval(d, w, t) for d, w, t in ((.0331, .0395, .0160), (.0345, .0400, .0164), (.1180, .0400, .0164), (.1240, .0385, .0154), (.1265, .0350, .0130))], mat="enamel_black", asm=a, smooth=40)
    lib.loft(f"wm_band_{sd}", [oval(d, w, t) for d, w, t in ((.0420, .0398, .0162), (.0421, .0408, .0170), (.0479, .0408, .0170), (.0480, .0398, .0162))], mat="zinc", asm=a, smooth=30)
    lib.cyl(f"wm_bearing_{sd}", tuple(c - ey * .1255), tuple(c - ey * .1320), .0095, 24, .0010, mat="enamel_black", asm=a)
    for i, g in enumerate((-1, 1)):
        q0 = c - ey * .1250 + ex * g * .0200
        lead = [q0, q0 - ey * .0240 + ex * g * .003, q0 - ey * .0330 - ex * .0200, q0 - ey * (.0300 + .0070 * i) - ex * .0520]
        lib.tube(f"wm_lead_{sd}{i}", [tuple(q) for q in T.smooth_path([tuple(q) for q in lead], 6)], .0016, seg=8, mat="plastic_black", asm=a)
        lib.cyl(f"wm_grommet_{sd}{i}", tuple(q0 + ey * .0020), tuple(q0 - ey * .0060), .0036, 14, .0008, mat="rubber", asm=a)
        lib.cyl(f"wm_plug_{sd}{i}", tuple(lead[-1]), tuple(lead[-1] - ex * .0220), .0042, 14, .0005, mat="plastic_black", asm=a)
    return a


def door_x(y, z):
    """Rear face of the door at (|y|, z)."""
    return float(rear_wall()[1](y, z))


def lock(sd, s):
    """804-05/23-25A: the lock is bolted from behind to the rear face of the door; outside there is only its cam in a round hole and the heads of three
    cross-slot screws [F BaT-162 no. 162-164, BaT-165 no. 219]. Drawn latched: the notch of the cam holds the pin of the claw."""
    a = Asm(f"door_lock_{sd}", "Door lock", "body", parent=D.door(sd), info={"Fixed with": "3 screws M6"}, out=(-1, 0, 0))
    c, ex, ey, ez = lock_axis(s)                                                                                     # ex inboard, ey up along the edge, ez forward
    rear_wall()
    gap = float(_REAR["gap"])                                                                                         # wall of the opening to the face of the door
    q = c + ez * gap
    # cam: lobe, notch and hook as photographed on the open door, turned to the latched position
    A = lambda r, a0, a1, n, cx=0.0, cy=0.0: [(cx + r * math.cos(math.radians(t)), cy + r * math.sin(math.radians(t))) for t in np.linspace(a0, a1, n)]      # noqa: E731
    cam = A(.0145, 215, 52, 20) + [(.0122, .0071), (.0160, .0048), (.0208, .0042), (.0240, .0024), (.0255, -.0012), (.0252, -.0050), (.0236, -.0077), (.0216, -.0085)]
    cam += A(.0038, 40, 255, 14, .0172, -.0102) + [(.0170, -.0172), (.0169, -.0212), (.0158, -.0240), (.0140, -.0246), (.0085, -.0218), (-.0020, -.0170)]
    boss = [(-.0050, .0092), (-.0039, .0098), (.0000, .0074), (.0022, .0054), (.0066, .0040), (.0077, .0025), (.0074, -.0030), (.0050, -.0085), (.0033, -.0098), (.0010, -.0090), (-.0020, -.0070), (-.0072, -.0052), (-.0085, -.0034), (-.0080, .0030)]
    w = math.radians(-68)
    turn = lambda P: [(u * math.cos(w) - v * math.sin(w), u * math.sin(w) + v * math.cos(w)) for u, v in P]          # noqa: E731
    at = lambda u, v, h: q + ex * u + ey * v + ez * h                                                                  # noqa: E731
    T.pl(f"lk_cam_{sd}", turn(cam), tuple(c), tuple(ex), tuple(ey), .0051, .0085, n=tuple(ez), mat="lock_brass", asm=a, bevel=.0005)
    T.pl(f"lk_boss_{sd}", turn(boss), tuple(c), tuple(ex), tuple(ey), .0042, .0052, n=tuple(ez), holes=[(0, 0, .0040)], r=.0010, nseg=3, mat="lock_brass", asm=a, bevel=.0003)
    lib.lathe(f"lk_rivet_end_{sd}", [(0, .0050), (.0018, .0048), (.0034, .0043), (.0040, .0042), (.0042, .0052), (0, .0052)], origin=tuple(c), axis=tuple(ez), seg=32, mat="lock_brass", asm=a)
    # its own plane inside the door: as near to the curved face as the thickness of the sheet allows
    x_of = rear_wall()[1]
    W = lambda u, v: (lambda p: np.array([float(x_of(abs(p[1]), p[2])), p[1], p[2]]))(at(u, v, 0))                    # noqa: E731
    ey2 = W(.008, .0780) - W(.008, -.0400)
    ey2 = ey2 - ex * (ey2 @ ex)
    ey2 /= np.linalg.norm(ey2)
    ez2 = np.cross(ex, ey2)
    ez2 *= np.sign(ez2 @ ez)
    H = max(float((W(u, v) - q) @ ez2) for u in np.linspace(-.0190, .0300, 9) for v in np.linspace(-.0460, .0840, 40)) + .0014
    lib.lathe(f"lk_shaft_{sd}", [(0, .0084), (.0062, .0084), (.0062, gap + H + .0060), (0, gap + H + .0060)], origin=tuple(c), axis=tuple(ez), seg=28, mat="steel", asm=a)
    T.pl(f"lk_collar_{sd}", D.ring(0, 0, .0222, 40), tuple(q), tuple(ex), tuple(ey2), H - .0009, H - .0001, n=tuple(ez2), holes=[(0, 0, .0068)], mat="rubber", asm=a, bevel=0)
    loc = lambda p: np.array([(p - q) @ ex, (p - q) @ ey2, (p - q) @ ez2])                                            # noqa: E731
    pl = lambda nm, pts, h0, h1, mat="zinc_yellow", **kw: T.pl(f"{nm}_{sd}", pts, tuple(q), tuple(ex), tuple(ey2), H + h0, H + h1, n=tuple(ez2), mat=mat, asm=a, **kw)      # noqa: E731
    seat = [W(u, v) for u, v in LOCK_SCREWS]
    pl("lk_plate", [(-.0190, -.0400), (.0240, -.0460), (.0360, -.0300), (.0360, .0560), (.0300, .0840), (-.0130, .0780), (-.0190, .0600)], 0, .0022, r=.006, holes=[(*loc(p)[:2], .0040) for p in seat] + [(0, 0, .0066)])
    pl("lk_case", [(-.0125, -.0180), (.0075, -.0300), (.0095, -.0440), (.0230, -.0440), (.0300, -.0280), (.0300, .0500), (.0180, .0620), (-.0125, .0620)], .0022, .0130, mat="zinc", r=.004, bevel=.0012)
    pl("lk_cover", [(-.0095, -.0120), (.0110, -.0360), (.0240, -.0360), (.0240, .0480), (-.0095, .0480)], .0130, .0142, r=.004)
    for j, (u, v, r) in enumerate(((-.0050, .0400, .0036), (.0150, .0420, .0030), (-.0040, .0020, .0034), (.0180, -.0290, .0030), (.0190, .0050, .0040))):
        lib.cyl(f"lk_rivet_{sd}{j}", *[tuple(q + ex * u + ey2 * v + ez2 * (H + h)) for h in (.0138, .0158)], r, 20, .0005, mat="zinc", asm=a)
    # lever of the inner handle's cable, fork of the locking rod, tab for the rod of the outer handle
    pl("lk_lever1", [(.0120, .0060), (.0250, .0080), (.0260, .0000), (.0215, -.0300), (.0205, -.0600), (.0100, -.0600), (.0110, -.0300)], .0150, .0166, r=.004)
    pl("lk_lever2", [(.0060, .0300), (.0180, .0290), (.0240, .0560), (.0260, .0860), (.0218, .0860), (.0208, .0760), (.0152, .0760), (.0142, .0860), (.0100, .0860), (.0100, .0560)], .0150, .0166, r=.0018)
    pl("lk_lever3", [(-.0225, .0070), (-.0080, .0050), (-.0080, .0170), (-.0225, .0170)], .0085, .0101, r=.0030)
    e0, e1 = [q + ex * .0170 + ey2 * v + ez2 * (H + .0190) for v in (.0360, -.0140)]                                   # 24 tension spring
    lib.spring(f"lk_spring_{sd}", tuple(e0), .0036, .0006, float(np.linalg.norm(e1 - e0)), turns=16, seg=6, per_turn=14, axis=tuple(e1 - e0), mat="steel", asm=a)
    for j, e in enumerate((e0, e1)):
        lib.cyl(f"lk_spring_eye_{sd}{j}", tuple(e - ez2 * .0040), tuple(e + ez2 * .0020), .0018, 12, .0002, mat="zinc", asm=a)
    for j, p in enumerate(seat):                                                                                     # 25 in dimples of the face, 25A between the face and the plate
        n = -ez2
        screw(f"lk_screw_{sd}{j}", p + n * .0002, n, .0058, a, mat="zinc", h=.0020)
        lib.cyl(f"lk_screw_{sd}{j}_shank", tuple(p), tuple(p - n * .0140), .0030, 16, mat="zinc", asm=a)
        hp = float(loc(p)[2])
        if H - hp - .0011 > .0003:
            lib.ring(f"lk_screw_{sd}{j}_washer", tuple(p - n * .0011), tuple(p - n * (H - hp - .0001)), .0085, .0034, seg=28, mat="zinc", asm=a)
    return a, q, ex, ey2, ez2, H


def clip(name, p, s, asm):
    """804-05/18 plastic clip on the end of a rod."""
    lib.box(name, p[0] - .0050, p[0] + .0050, p[1] - .0040, p[1] + .0040, p[2] - .0045, p[2] + .0045, mat="plastic_white", asm=asm, bevel=.0012)


def rods(sd, s, parent, q, ex, ey, ez, H):
    a = Asm(f"lock_rods_{sd}", "Lock rods and cable", "body", parent=parent, info={"Joins": "Lock, inner handle, lock button"}, out=(0, -s, 0))
    k = np.array([1, s, 1.0])
    x, z = D.ROSETTE
    # 16 mounting with the two-armed lever, screws 19, spring washers 20
    on(f"lr_mount_{sd}", [(-.0290, -.0100), (-.0120, -.0190), (.0120, -.0190), (.0290, -.0100), (.0290, .0100), (.0100, .0200), (-.0100, .0200), (-.0290, .0100)], x, z, -.0028, -.0011, s, r=.004, holes=[(0, 0, .0072), (-.0220, 0, .0026), (.0220, 0, .0026)], mat="zinc", asm=a, bevel=.0004)
    for j, u in enumerate((-.0220, .0220)):
        T.allen(f"lr_screw19_{sd}{j}", tuple(P(x + u, z, 0, s)), tuple(frame(x, z, 0, s)[1]), .0042, a, mat="zinc", h=.0028, washer=.0050, L=.008)
    lib.cyl(f"lr_spindle_{sd}", tuple(P(x, z, -.0200, s)), tuple(P(x, z, .0044, s)), .0070, 24, .0006, mat="zinc", asm=a)
    lib.cyl(f"lr_spindle_end_{sd}", tuple(P(x, z, .0040, s)), tuple(P(x, z, .0085, s)), .0040, 18, .0004, mat="zinc", asm=a)
    on(f"lr_crank_{sd}", [(-.0330, -.0060), (-.0080, -.0120), (.0060, -.0120), (.0120, .0180), (.0070, .0300), (-.0030, .0300), (-.0060, .0110), (-.0330, .0060)], x, z, -.0190, -.0168, s, r=.004, mat="zinc", asm=a, bevel=.0004)
    # 17 rod of the lock button
    top = np.array(D.LOCK_BUTTON)
    e = P(x - .0290, z, -.0222, 1)
    path = [tuple(top - D.LOCK_AXIS * .0064), tuple(top - D.LOCK_AXIS * .0330), (x - .0290, e[1] - .0030, z + .0560), (x - .0290, e[1], z + .0300), (x - .0290, e[1], z + .0060)]
    lib.tube(f"lr_rod17_{sd}", [tuple(np.array(p) * k) for p in T.smooth_path(path, 6)], .0021, seg=12, mat="zinc", asm=a)
    clip(f"lr_clip_{sd}0", np.array((x - .0290, e[1], z)) * k, s, a)
    # 21 connecting rod to the upper lever of the lock
    e = P(x + .0050, z + .0240, -.0226, 1)
    l1 = q + ex * .0180 + ey * .0815 + ez * (H + .0195)
    f = np.array([l1[0], abs(l1[1]), l1[2]])
    path = [tuple(e), tuple(e + [.0150, 0, 0]), (x + .1000, e[1] + .0040, z + .0180), (1.4200, float(D.place(1.4200, .7300)[1]) + .0200, f[2] + .0300), (f[0] - .0140, f[1], f[2]), tuple(f)]
    lib.tube(f"lr_rod21_{sd}", [tuple(np.array(p) * k) for p in T.smooth_path(path, 8)], .0024, seg=12, mat="zinc", asm=a)
    clip(f"lr_clip_{sd}1", e * k, s, a)
    clip(f"lr_clip_{sd}2", (f + [.0010, 0, 0]) * k, s, a)
    for j, u in enumerate((1.2100, 1.3500)):                                                                        # 22 rubber pads under the rod
        on(f"lr_pad_{sd}{j}", D.ring(0, 0, .0185, 32), u, (.7700, .7410)[j], -.0100, -.0011, s, mat="foam", asm=a, bevel=.0015)
    # 29 relay lever behind the opener, 31 screws, 32 speed nuts
    ox, oz = 1.0250, .5600
    on(f"lr_relay_{sd}", [(-.0420, -.0120), (-.0100, -.0360), (.0180, -.0360), (.0440, -.0100), (.0440, .0120), (.0100, .0400), (-.0140, .0400), (-.0420, .0140)], ox, oz, -.0030, -.0012, s, r=.006, holes=[(-.0200, .0060, .0090)], mat="zinc", asm=a, bevel=.0004)
    on(f"lr_relay_lever_{sd}", [(-.0280, .0000), (-.0130, -.0010), (.0060, -.0060), (.0100, -.0420), (.0200, -.0420), (.0200, .0060), (.0080, .0140), (-.0130, .0130), (-.0280, .0120)], ox, oz, -.0100, -.0080, s, r=.0035, mat="zinc", asm=a, bevel=.0004)
    lib.cyl(f"lr_relay_pin_{sd}", tuple(P(ox + .0100, oz + .0030, -.0125, s)), tuple(P(ox + .0100, oz + .0030, -.0026, s)), .0045, 18, .0005, mat="zinc", asm=a)
    for j, (u, v) in enumerate(((-.0330, .0010), (.0350, .0010))):
        n = frame(ox + u, oz + v, 0, s)[1]
        T.allen(f"lr_screw31_{sd}{j}", tuple(P(ox + u, oz + v, 0, s)), tuple(n), .0036, a, mat="zinc", h=.0016, L=.010)
        on(f"lr_speednut_{sd}{j}", lib.rect2d(-.0065, .0065, -.0055, .0055, .001, 2), ox + u, oz + v, -.0042, -.0032, s, holes=[(0, 0, .0021)], mat="steel_dark", asm=a, bevel=0)
    # 26 bowden cable, 27 and 28 its supports
    b = P(ox + .0150, oz - .0370, -.0115, 1)
    l2 = q + ex * .0152 - ey * .0550 + ez * (H + .0190)
    g = np.array([l2[0], abs(l2[1]), l2[2]])
    c0, c1 = np.array(P(1.0850, .5000, -.0060, 1)), np.array([g[0] - .0560, g[1] - .0070, g[2] - .0080])
    mid = [P(1.1100, .4960, -.0052, 1), P(1.1700, .4960, -.0052, 1), P(1.2600, .5100, -.0070, 1), P(1.4200, .5700, -.0070, 1)]
    outer = T.smooth_path([tuple(v) for v in (c0, *mid, c1)], 8)
    lib.tube(f"lr_cable_{sd}", [tuple(np.array(p) * k) for p in outer], .0024, seg=12, mat="plastic_black", asm=a)
    lib.tube(f"lr_wire_{sd}0", [tuple(np.array(p) * k) for p in T.smooth_path([tuple(b), tuple((np.array(b) + c0) / 2 + [0, 0, -.002]), tuple(c0 + [.0040, 0, 0])], 5)], .0010, seg=8, mat="steel", asm=a)
    lib.tube(f"lr_wire_{sd}1", [tuple(np.array(p) * k) for p in T.smooth_path([tuple(c1 - [.0040, 0, 0]), tuple((c1 + g) / 2), tuple(g)], 5)], .0010, seg=8, mat="steel", asm=a)
    clip(f"lr_clip_{sd}3", np.array(b) * k, s, a)
    clip(f"lr_clip_{sd}4", g * k, s, a)
    for nm, c, w, h in (("27", c0 + [.0080, 0, 0], .0170, .0130), ("28", None, .0265, .0145)):
        if c is None:
            c = np.array(outer[-9])
        on(f"lr_support{nm}_{sd}", lib.rect2d(-w, w, -h, h, .003, 3), c[0], c[2], -.0026, -.0011, s, mat="zinc", asm=a, bevel=.0004)
        y0 = float(D.place(c[0], c[2], -.0024)[1])
        lib.box(f"lr_saddle{nm}_{sd}", c[0] - .0070, c[0] + .0070, s * y0, s * (c[1] + .0044), c[2] - .0060, c[2] + .0060, mat="plastic_white", asm=a, bevel=.0010)
    # 30 pull rod with turnbuckle between the outer handle and the lock
    e0 = q - ex * .0195 + ey * .0120 + ez * (H + .0130)
    e1 = np.array([1.6380, s * .7560, .7560])
    d = (e1 - e0) / np.linalg.norm(e1 - e0)
    L = np.linalg.norm(e1 - e0)
    lib.cyl(f"lr_pull30_{sd}", tuple(e0), tuple(e1), .0019, 12, .0002, mat="zinc", asm=a)
    lib.cyl(f"lr_turnbuckle_{sd}", tuple(e0 + d * L * .32), tuple(e0 + d * L * .68), .0040, 18, .0006, mat="zinc", asm=a)
    lib.cyl(f"lr_locknut_{sd}", tuple(e0 + d * L * .25), tuple(e0 + d * L * .32), .0046, 6, 0, mat="zinc", asm=a)
    for j, e in enumerate((e0, e1)):
        lib.cyl(f"lr_pull30_hook_{sd}{j}", tuple(e), tuple(e - ez * .0060 if j == 0 else e + np.array([0, s * .0120, 0])), .0019, 12, .0002, mat="zinc", asm=a)
    return a


def frame_mounts(sd, s, R):
    """804-15/4-15: what holds the window frame in the door."""
    a = Asm(f"window_frame_mounts_{sd}", "Window frame mounts", "body", parent=D.door(sd), info={"Screws": "5 M8 with hexagon socket"}, out=(0, -s, 0))
    k = np.array([1, s, 1.0])
    leg = lambda nm, z: (lambda c: (c[:, 0].mean(), c[:, 1].min()))(fit.cut(nm, 2, z))                                 # noqa: E731
    # 10 bracket from the inner panel to the foot of the vent post, 11 pad, 12 and 13
    lx, ly = leg("frame_leg_R_front", .6250)
    y0 = lambda x: float(D.place(x, .6250, -.0012)[1])                                                               # noqa: E731
    path = [(.8800, y0(.8800)), (.9230, y0(.9230)), (.9450, ly - .0030), (lx + .0140, ly - .0030)]
    lib.loft(f"fm_bracket_{sd}", [[(x, s * y, .6250 - .0200), (x, s * y, .6250 + .0200), (x, s * (y + .0018), .6250 + .0200), (x, s * (y + .0018), .6250 - .0200)] for x, y in path], mat="zinc", asm=a, smooth=30)
    T.pl(f"fm_pad_{sd}", lib.rect2d(-.0130, .0120, -.0190, .0190, .003, 3), (lx, s * (ly - .0012), .6250), (1, 0, 0), (0, 0, 1), 0, .0012, n=(0, s, 0), mat="rubber", asm=a, bevel=0)
    T.allen(f"fm_screw12_{sd}", (lx, s * (ly - .0030), .6250), (0, -s, 0), .0065, a, mat="zinc", h=.0070, washer=.0080, L=.014)
    p, n, _, _ = frame(.9000, .6250, 0, s)
    T.allen(f"fm_screw10_{sd}", tuple(p), tuple(n), .0045, a, mat="zinc", h=.0028, washer=.0062, L=.010)
    # 9 cover plate with the screw 5 at the top of the rear leg, 6 through the rear face of the door at its foot
    rows = []
    for z in (.6900, .7300, .7700, .8080):
        x, y = leg("frame_leg_R_rear", z)
        rows.append((x, y - .0016, z))
    lib.loft(f"fm_cover_{sd}", [[(x + u, s * (y + v), z) for u, v in ((-.0110, 0), (.0110, 0), (.0110, .0014), (-.0110, .0014))] for x, y, z in rows], mat="zinc", asm=a, smooth=30)
    x, y, z = rows[2]
    T.allen(f"fm_screw5_{sd}", (x, s * y, z), (0, -s, 0), .0062, a, mat="zinc", h=.0055, washer=.0078, L=.012)
    # its foot is bolted from inside to an angle welded to the rear face; outside there is no bolt [F BaT-162 no. 163, BaT-165 no. 219]
    rows = []
    for z in np.linspace(.5290, .5570, 5):
        x, y = leg("frame_leg_R_rear", z)
        y -= .0004
        xs = lambda v: door_x(v, z) - .0013                                                                             # noqa: E731
        rows.append([(u, s * v, z) for u, v in ((x - .0100, y), (xs(y) - .0024, y), (xs(y - .0180) - .0024, y - .0180), (xs(y - .0180), y - .0180), (xs(y - .0022), y - .0022), (x - .0100, y - .0022))])
    lib.loft(f"door_leg_angle_{sd}", rows, mat=INNER, asm=D.door(sd), smooth=20)
    x, y = leg("frame_leg_R_rear", .5430)
    T.allen(f"fm_screw6_{sd}", (x, s * (y - .0026), .5430), (0, -s, 0), .0062, a, mat="zinc", h=.0055, washer=.0078, L=.012)
    # 4: two screws through the inner panel into the foot at the front lower end of the frame
    c = fit.cut("frame_R", 0, .8700)
    q = c[c[:, 2] < .885]
    y1 = float(q[:, 1].mean())
    path = [(.8690, y1, .8900), (.8720, y1, .8640), (.8740, float(D.place(.8740, .8300, -.0100)[1]), .8300), (*FRAME_FOOT[0][:1], float(D.place(*FRAME_FOOT[0], -.0092)[1]), FRAME_FOOT[0][1]),
            (*FRAME_FOOT[1][:1], float(D.place(*FRAME_FOOT[1], -.0092)[1]), FRAME_FOOT[1][1]), (.9130, float(D.place(.9130, .7560, -.0092)[1]), .7560)]
    path = T.smooth_path(path, 5)
    lib.loft(f"fm_foot_{sd}", [[(x + u, s * (y + v), z) for u, v in ((-.0130, 0), (.0130, 0), (.0130, .0030), (-.0130, .0030))] for x, y, z in path], mat="trim_black", asm=a, smooth=40)
    # 14 V and H: rubbers in the joint between the frame's lower ends and the top of the door; 15: plastic rivet in the rear leg [K picture, sizes E]
    for nm, xs in (("V", (.8030, .8110, .8190, .8290)), ("H", (1.6860, 1.6890, 1.6920, 1.6950))):
        rows = []
        for x in xs:
            c = fit.cut("frame_R", 0, x)
            c = c[c[:, 2] < c[:, 2].min() + .016]
            e, q = c[np.argmin(c[:, 2])], c[np.argmax(c[:, 1])]
            t = np.array([q[1] - e[1], q[2] - e[2]])
            t /= np.linalg.norm(t)
            m = np.array([t[1], -t[0]])                              # away from the frame, down and out
            a0, a1 = np.array(e[1:]) - t * .0030 + m * .0004, np.array(e[1:]) + t * .0065 + m * .0004
            rows.append([(x, s * b[0], b[1]) for b in (a0, a1, a1 + m * .0026, a0 + m * .0026)])
        lib.loft(f"fm_rubber14{nm}_{sd}", rows, mat="rubber", asm=a, smooth=30)
    x, y = leg("frame_leg_R_rear", .6550)
    lib.lathe(f"fm_rivet15_{sd}", [(0, -.0062), (.0022, -.0060), (.0025, .0002), (.0052, .0004), (.0050, .0014), (.0025, .0022), (0, .0022)], origin=(x, s * y, .6550), axis=(0, -s, 0), seg=24, mat="plastic_white", asm=a)
    for j, (x, z) in enumerate(FRAME_FOOT):
        p, n, _, _ = frame(x, z, -.0092, s)
        T.allen(f"fm_screw4_{sd}{j}", tuple(p), tuple(n), .0065, a, mat="zinc", h=.0072, washer=.0080, L=.014)
    return a


def faces(sd, s):
    """Front and rear faces of the door and the hinge pillar: arrester 804-00/13-15, plugs 12, plug 31, contact 903-05/41-44."""
    a = Asm(f"door_arrester_{sd}", "Door arrester", "body", parent=D.door(sd), info={"Holds": "The open door"}, out=(-1, 0, 0))
    y, z, xd = .7330, .5120, .5298
    T.pl(f"da_plate_{sd}", lib.rect2d(-.0140, .0140, -.0290, .0290, .004, 4), (xd + .0016, s * y, z), (0, s, 0), (0, 0, 1), 0, .0025, n=(1, 0, 0), mat="zinc", asm=a, bevel=.0005)
    lib.lathe(f"da_housing_{sd}", [(0, .0020), (.0125, .0020), (.0130, .0040), (.0130, .0420), (.0115, .0450), (.0115, .0600), (.0095, .0630), (0, .0630)], origin=(xd + .0016, s * y, z), axis=(1, 0, 0), seg=36, mat="zinc", asm=a)
    lib.lathe(f"da_boot_{sd}", [(0, .0420), (.0138, .0420), (.0142, .0440), (.0142, .0560), (.0135, .0580), (0, .0580)], origin=(xd + .0016, s * y, z), axis=(1, 0, 0), seg=36, mat="rubber", asm=a)
    for i, u in enumerate((-.0215, .0215)):
        T.nut(f"da_nut_{sd}{i}", (xd, s * y, z + u), (-1, 0, 0), .0100, a, h=.0060, bore=.0030, washer=.0060, stud=.0030, nyloc=True)
    T.pl(f"da_strap_{sd}", [(-.0290, -.0060), (-.0290, .0060), (.0020, .0090), (.0200, .0090), (.0200, -.0090), (.0020, -.0090)], (xd, s * y, z), (1, 0, 0), (0, 0, 1), -.0016, .0016, n=(0, s, 0), r=.003, mat="steel", asm=a)
    xp = .4872
    for e in (-1, 1):
        lib.box(f"da_ear_{sd}{e:+d}", xp - .0010, xp + .0120, s * (y - .0080), s * (y + .0080), z + e * .0075, z + e * .0095, mat="zinc", asm=a, bevel=.0008)
    lib.box(f"da_foot_{sd}", xp, xp + .0016, s * (y - .0080), s * (y + .0080), z - .0200, z + .0200, mat="zinc", asm=a, bevel=.0005)
    lib.cyl(f"da_pin_{sd}", (.4952, s * y, z - .0125), (.4952, s * y, z + .0125), .0030, 16, .0004, mat="steel", asm=a)
    b = Asm(f"door_contact_{sd}", "Door contact switch", "electrics", parent=None, info={"Switches": "Interior light, key buzzer" if sd == "L" else "Interior light"}, out=(1, 0, 0))
    lib.lathe(f"dc_cap_{sd}", [(0, .0150), (.0040, .0146), (.0062, .0120), (.0070, .0070), (.0110, .0052), (.0168, .0040), (.0182, .0022), (.0182, 0), (0, 0)], origin=(xp, s * .7120, .6070), axis=(1, 0, 0), seg=44, mat="rubber", asm=b)
    lib.cyl(f"dc_body_{sd}", (xp - .0300, s * .7120, .6070), (xp - .0002, s * .7120, .6070), .0060, 20, .0005, mat="zinc", asm=b)
    lib.cyl(f"dc_terminal_{sd}", (xp - .0390, s * .7120, .6070), (xp - .0300, s * .7120, .6070), .0022, 12, .0003, mat="brass", asm=b)
    c = Asm(f"door_plugs_{sd}", "Door plugs", "body", parent=D.door(sd), info={"Close": "Holes in the door"}, out=(1, 0, 0))
    at = []
    for y, z in PLUGS:
        x1, x0 = door_x(y, z + .01), door_x(y, z - .01)
        at.append(((door_x(y, z), s * y, z), np.array([.02, 0, -(x1 - x0)])))
    V = inner_panel()[0].V
    for x, z in PLUGS_F:                                                                                               # plane through the sheet round the hole
        q = V[np.hypot(V[:, 0] - x, V[:, 2] - z) < .0125]
        k = np.linalg.lstsq(np.c_[q[:, 0] - x, q[:, 2] - z, np.ones(len(q))], q[:, 1], rcond=None)[0]
        at.append(((x, s * k[2], z), np.array([k[0], -s, k[1]])))
    for i, (o, n) in enumerate(at):
        n = n / np.linalg.norm(n)
        lib.lathe(f"pg_plug_{sd}{i}", [(0, .0016), (.0080, .0020), (.0112, .0018), (.0122, .0008), (.0122, .0002), (.0099, 0), (.0096, -.0040), (0, -.0040)], origin=tuple(o), axis=tuple(n), seg=32, mat="rubber", asm=c)
    p, n, _, _ = frame(1.6500, .8380, 0, s)
    lib.lathe(f"pg_stopper31_{sd}", [(0, .0030), (.0060, .0032), (.0130, .0024), (.0136, .0004), (.0100, 0), (.0095, -.0180), (0, -.0190)], origin=tuple(p), axis=tuple(n), seg=32, mat="plastic_white", asm=c)
    return a


def build():
    if D.Y is None:
        D.Y = D._surface()
    R = K.skin("R")
    for sd, s, _ in SIDES:
        a = lifter(sd, s, R)
        motor(sd, s, a)
        b, *f = lock(sd, s)
        rods(sd, s, b, *f)
        frame_mounts(sd, s, R)
        faces(sd, s)
