"""What every episode shares: timing, camera stations, floor layout, the finale. Pure data and a
tiny helper, no bpy. A car's own script, scripts/<car>/episode.py, starts with
`from director_base import *` and sets TITLE, SUBTITLE, CAR, ACTS, UNMATCHED_BEFORE and the axle
stands; anything else here may be overridden there too. director.py picks the car."""

FPS = 30
TITLE = ""
SUBTITLE = ""
CAR = (1.25, 0.0, 0.95)          # what the camera looks at while the car is whole

# --- camera stations ------------------------------------------------------------------
# az: 0 = seen from behind (+X), -90 = from the car's left, +-180 = from the front
# shift: metres the whole rig slides to its own left, which parks the car right of centre
#        and leaves the left of the frame for the part on show
STATIONS = {
    "front_left": dict(az=-141, el=11.0, r=9.2, lens=40, shift=1.15),
    "left":       dict(az=-104, el=10.0, r=9.2, lens=40, shift=1.15),
    "rear_left":  dict(az=-52,  el=11.5, r=9.4, lens=40, shift=1.15),
    "front":      dict(az=-163, el=9.5,  r=9.2, lens=40, shift=1.15),
    "high_left":  dict(az=-128, el=21.0, r=9.8, lens=40, shift=1.15),
    "low_left":   dict(az=-120, el=9.0,  r=9.0, lens=40, shift=1.15),
}

# --- intro: beauty shots of the complete car (cuts between shots) ------------------------
# each shot: duration, start state, end state (target = point looked at)
INTRO = [
    (3.4, dict(az=-152, el=3.0, r=5.6, lens=35, tgt=(0.7, 0.0, 0.85)),
          dict(az=-134, el=4.5, r=5.0, lens=35, tgt=(0.8, 0.0, 0.90))),
    (2.6, dict(az=-34, el=9.0, r=7.6, lens=45, tgt=(1.6, 0.0, 1.00)),
          dict(az=-54, el=7.0, r=7.2, lens=45, tgt=(1.5, 0.0, 1.00))),
    (3.6, dict(az=-172, el=22.0, r=8.5, lens=40, tgt=(1.25, 0.0, 0.90)),
          dict(az=-141, el=11.0, r=9.2, lens=40, tgt=CAR, shift=1.15)),
]
T_TITLE = (0.4, 5.2)   # the opening title: in, out (s), counted from the first intro shot
# the hook: None, or the first seconds of the film, before any title. The whole car bursts into an
# exploded view and snaps back:
#   dict(t_start, t_out, t_hold, t_back, t_rest,   seconds: whole car, burst, exploded, back home, whole again
#        spread, [spread_y,] lift,                 how far apart, about the car's centre (x, y) and up from the floor (z)
#        cam=[4 camera states: at 0, exploded, about to return, end])
HOOK = None

# --- timing (seconds) -----------------------------------------------------------------
T_LIFT = 0.50        # part pulls clear of the car
T_FLY = 0.95         # ... and swings in front of the camera
T_HOLD = 3.40        # on show with its caption (parts that do not come apart on show)
T_HOLD_STRIP = 2.00  # on show before it comes apart; the caption stays through the explosion
T_EXPLODE = 0.85
T_HOLD_EXPL = 2.60   # exploded, with call-outs
T_SUB_FLY = 0.65     # one inner part comes forward out of the exploded unit
T_SUB_HOLD = 3.00
T_SUB_BACK = 0.50
D_MAX_SHOW = 7.5    # furthest a part on show may sit from the camera (m)
D_MAX_EXPL = 8.6    # ... and when it is exploded
EXPLODE_CLEAR = False   # True: an exploded unit is pushed apart until no part sits inside another (slower)
T_FLOOR = 1.25       # flight to its place on the floor
T_OVERLAP = 0.20     # next act starts this long after the previous part leaves for the floor
T_BATCH_STAGGER = 0.28
T_BATCH_TAIL = 1.10
T_STAY = 3.2

# --- staging options. The values here are the pilot's (its film is published and must come out
# the same); a later episode overrides them in its own script.
T_CAM_MOVE = 1.2         # the camera's move to its next station (s)
CAM_MOVE_RATE = None     # deg/s: a longer swing takes longer than T_CAM_MOVE, at this average speed
T_INTRO_OVERLAP = 0.0    # the first part starts to lift this long before the last intro shot ends
# the camera never stands still during the tear-down: slow waves on top of its stations,
# dict(az=deg, az_period=s, el=deg, el_period=s, push=fraction of the distance, push_period=s)
CAM_LIVE = None
SHOW_YAW = -28.0         # a part on show is turned this far off face-on to the camera (deg)
SHOW_SWING = None        # None: one slow turn of 26 deg. dict(amp=deg, rate=deg/s, period=s per swing)
D_MIN_SHOW = 2.3         # nearest a part on show comes to the camera (m): small parts fill less of the frame
LABEL_ANCHOR = False     # True: leaders end on the surface of the part, not at the origin of its assembly
TAG_VIS = False          # True: name tags only while their part is really in view (ray-cast per frame)
T_BATCH_HOVER = 0.0      # a part leaving in a group waits this long clear of the car, with its tag, before it flies off
BATCH_FAR_RISE = 0.0     # m: a part that leaves by the side away from the camera also comes up, into view
HOLD_FEW = 1.0           # the exploded hold of a unit with one or two pieces is this much of T_HOLD_EXPL
CAPTION_LATE = 0.0       # 0..1: the caption comes up this far into the part's flight to its show place
FLOOR_EASE = "smoother"  # "smooth": a gentler flight to the floor (lower top speed)
SHOW_FILL = 0.60         # a part on show fills this much of the half-height of the frame
SHOW_LONG = 1.0          # < 1: a long thin unit (a spring, an axle) is brought this much closer
STAY_PAD_MIN = -1.0      # the bare frame's hold may give up this much to put the slam on a downbeat
CAM_FOLLOW = None        # dict(margin=0.12, wait=0.9): wait - the next part starts this much later when
                         # the place it leaves from is out of frame, back - the camera's way back takes no longer; the camera turns to see a shown part land when its place is out of frame
FLY_OVER = False   # "feature": shown parts only.         # True: every unit on its way to the floor goes over what still stands on the car
                         # (by bounding boxes, so it hops higher than it must); one act alone: over=True
STYLE = {}               # options for overlay.py, written into the labels: see overlay.py

# --- the score (measured on the generated cues, see music_edit.py). The cut is padded by up to
# one bar while the bare chassis is on show, so that cue A's beat enters as the first part
# flies off AND cue B's drums stop on the cut to the top shot, with both grooves on one grid.
MUSIC = dict(bar=2.3472, a_entry=18.88, a_drop=94.18, b_groove=4.77, b_stop=120.05)
T_BEAT_IN = 0.50     # the beat enters this long after the first part starts to lift

# --- floor layout ---------------------------------------------------------------------
# rows run along X and stack towards +Y; the camera lives on the -Y side
FIELDS = {
    "R": (-1.30, 10.40, 1.75, 9.60),    # right of the car
    "F": (-8.40, -1.75, -1.20, 9.60),   # in front of it
    "B": (4.45, 10.40, -1.60, 1.45),    # behind it
    "X": (-8.40, 10.40, 9.90, 16.0),    # overflow
}
FIELDS_FAR_FIRST = ("F",)               # fill these from the far edge towards the camera
GROUP_FIELDS = {
    "body": "RFBX", "interior": "RFBX",
    "powertrain": "FRBX", "ancillaries": "FRBX",
    "axles": "BFRX", "wheels": "BFRX", "chassis": "BFRX",
}


def R(match, kind="feature", **kw):
    if isinstance(match, str):
        match = [match]
    return dict(match=match, kind=kind, **kw)


# --- finale ----------------------------------------------------------------------------
# the top shot looks straight down, squared up with the bays; animate.py centres it on the
# laid-out parts and picks the distance so that they fill the frame
FINALE_TOP = dict(az=-90, el=86.0, r=20.0, lens=30, tgt=(1.0, 3.6, 0.0), free=1.0)
FINALE_FILL = 0.90
FINALE_HERO = dict(az=-141, el=8.0, r=8.6, lens=45, tgt=CAR)
T_FINALE_HOLD = 8.5
T_FINALE_CLEAN = 3.0     # the layout alone before the count comes up
T_REASSEMBLE = 4.5
T_END_TITLE = 5.5        # the closing title stays this long ...
T_END_HOLD = 13.0        # ... and the car holds for the end screen
