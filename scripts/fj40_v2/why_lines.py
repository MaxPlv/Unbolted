"""What the narrator says in the question Shorts of the Land Cruiser FJ40 (scripts/why.py). Plain data, no bpy.

One Short = one odd detail of the car: the question in the first second, the answer in 20-27 s, and a last line
that asks a NEW question whose answer is only in the full teardown (`tease` = its two lines on the frame, `show` = where
the long video answers it). Every fact has its source next to it; nothing goes in that has none.
"""
TITLES = {
    "tank": dict(title="What's Hiding Under This Land Cruiser's Seat?", hook=("WHAT'S UNDER", "THIS SEAT?"),
                 tease=("WHICH BRAKE", "TOUCHES NO WHEEL?"), show="4:09 parking brake on the transfer case"),
    "hoops": dict(title="What Are These Brackets on a Land Cruiser's Bonnet For?", hook=("WHAT ARE THESE", "BRACKETS FOR?"),
                  tease=("WHAT IS THE ROOF", "MADE OF?"), show="0:44 roof cap: glass-fibre reinforced plastic"),
    "hubs": dict(title="Why Does This Wheel Have a Dial on It?", hook=("WHY A DIAL", "ON A WHEEL?"),
                 tease=("WHAT MOVES", "THIS NEEDLE?"), show="1:34 speedometer: flexible cable from the transfer case"),
    # 22-26 December 2026: no spoken "see the full teardown" at the end (retention fell off a cliff there); the last line
    # leads back into the first one, the small channel button stays
    "thumb": dict(title="This Steering Wheel Can Break Your Thumb", hook=("THIS STEERING WHEEL", "CAN BREAK YOUR THUMB")),
    "sideways": dict(title="Banned in Europe, Still Legal in America: Sideways Car Seats", hook=("BANNED IN EUROPE", "LEGAL IN AMERICA")),
    "clip": dict(title="One Small Clip Keeps This Wheel on the Car", hook=("ONE SMALL CLIP", "HOLDS THIS WHEEL")),
    "river": dict(title="Why This Fan Is Dangerous in a River", hook=("THIS FAN CAN KILL", "ITS OWN RADIATOR")),
    "sand": dict(title="Stuck in Sand? Let the Air Out of Your Tyres", hook=("STUCK IN SAND?", "LET THE AIR OUT")),
}
LINES = {
    # 62 litres: ih8mud 175253 "40 Series Fluid Capacities", 16.4 US gal 09/73-12/78 (18.5 before, 22 from 1979); auto-data.net; ih8mud 738676 "40 Series Differences":
    # the 1979-83 tub differs in part because the tank moved from inside the tub to under it
    "tank": [
        "What's hiding under this Land Cruiser's passenger seat?",
        "Not a toolbox. The fuel tank.",
        "Sixty-two litres of petrol, inside the cab, right under you.",
        "The filler cap sits behind the door, and the pipe runs straight to the seat.",
        "For 1979, Toyota changed the body, and moved the tank under the floor.",
        "But one brake on this car doesn't touch a single wheel. Can you spot it in the full teardown?",
    ],
    # ih8mud 738676 and 756715: "75 and up had a bracket with a pad" (photos 1438146, 1472073); ih8mud 1368210: the top has to be lifted clear of
    # the frame; slashgear 1826228 and motorbiscuit: wartime jeeps folded theirs for a low shape and for shipping
    "hoops": [
        "What are these two brackets on a Land Cruiser's bonnet for?",
        "They're a pillow. For the windscreen.",
        "Lift off the roof, and the whole screen folds forward, glass and all.",
        "The brackets hold the frame up, so it never hits the bonnet.",
        "It's a trick from wartime jeeps. Screen down, they were lower, and easier to ship.",
        "And that roof? It isn't steel. Guess what it is, then check the full teardown.",
    ],
    # Wikipedia "Locking hubs" (wheels turn freely when unlocked, less fuel and wear, the driver has to get out);
    # the speedometer is turned by a cable from the transfer case; its magnet drags the needle, no battery needed;
    # an open differential gives a locked wheel no more torque than the free one gets, which is none
    "hubs": [
        "Why does this Land Cruiser have a dial on its front wheels?",
        "Turn it to free, and the wheel lets go of its axle.",
        "Now the wheel rolls, but the shafts and gears behind it stand still. Less wear, less fuel.",
        "Before the mud, you get out, and turn both dials to lock.",
        "Forget just one, and neither front wheel pulls.",
        "But there's another dial, on the dash. Its needle works even without a battery. So what moves it? See the full teardown.",
    ],
    # no power steering on a stock 1977: factory power steering came with the 1979 cars (ih8mud 1382552); thumbs outside, spokes: ih8mud 872561,
    # 1274744; offroad-ed.com "Positioning your hands correctly" (a rock can jerk the wheel violently, serious injury if thumbs are wrapped round it);
    # broken or dislocated thumbs: kars4kidsblog; Toyota manuals: 2003 Tundra p. 206 (hands and thumbs on the outside of the rim), 2005 Land Cruiser p. 252
    "thumb": [
        "This steering wheel can break your thumb.",
        "There's no power steering. Just steel rods and gears between the front wheels and your hands.",
        "So when a tyre slams into a rock, the steering wheel snaps round.",
        "Hook your thumb inside the rim, and a spoke can smash straight into it.",
        "That's why off-road drivers keep their thumbs outside.",
        "Decades later, Toyota's manuals still gave the same warning. So, where do you keep yours?",
    ],
    # EU: directive 2005/39/EC, new cars from 20 Oct 2007 (see the Defender's "seats"); US: 49 CFR 571.208 S4.1.5.5.1 and S4.2.7.6: rear seats need a
    # lap and shoulder belt, side-facing ones may have a lap belt only; the body moves sideways, upper-body flailing: NTSB HSR-19/02 p. 11;
    # neck and flailing injuries: FAA DOT/FAA/AM-12/18; lap belts on the FJ40's jump seats: ih8mud 913825
    "sideways": [
        "Europe banned these seats from new cars. America still allows them.",
        "They face sideways, and all that holds you is a belt across your lap.",
        "In a head-on crash, the belt stops your hips. But the rest of you whips sideways.",
        "And your neck takes the strain.",
        "In America, a normal back seat must have a shoulder belt. A sideways one? A lap belt is enough.",
        "So, would you sit back here?",
    ],
    # US FJ40: semi-floating rear axle with C-clips (ih8mud 374819, 388790, 1213423); a broken shaft can leave with drum and wheel (theautopian.com
    # "Why off-roaders sometimes tie logs to their Jeeps"; ih8mud 271056, 212355), it often jams instead (893288): "can", never "will"; it breaks where the
    # splines leave the side gear (22451); full-floating: the hub has its own two bearings (ih8mud 1014149)
    "clip": [
        "One small clip keeps this whole wheel on the car.",
        "The wheel is bolted to a steel shaft that runs deep inside the axle.",
        "And at the far end, this clip stops the shaft from sliding out.",
        "But if the shaft snaps, the clip only holds the broken end.",
        "The rest can slide right out. And your own wheel rolls past you.",
        "Tougher axles carry the wheel on its own bearings. There, the shaft can snap, and the wheel stays on.",
    ],
    # offroaders.com "Water crossing": a fan in water acts like a propeller, a light one flexes towards the radiator and may cut into it; it sprays water
    # over the ignition; take the belt off a fixed fan; a sheet over the front works only while moving. A real case: a 1997 FZJ80's fan went into the
    # radiator (ih8mud 1172986). A fan with a fluid coupling, as on this 2F, slips and is at less risk (same page): said in the description
    "river": [
        "Drive into deep water, and this fan can wreck its own radiator.",
        "In air, it pulls the wind through, to cool the engine.",
        "In water, it turns into a propeller. The blades can bend forward, and bite into the radiator.",
        "It also throws water over the ignition. And the engine can die, right in the river.",
        "So some drivers take the fan belt off first. Others hang a sheet over the grille, and keep moving.",
        "Just don't stop in the middle.",
    ],
    # unsealed4x4.com.au "How to get off-road tyre pressures right": Land Cruiser, 285/75R16, 40 -> 15 psi: tread length 19 -> 33 cm, width 23.5 both times,
    # ground pressure -42 %; never at speed or on the road with low pressure: heat, and the tyre can come off the rim (same page, how-to-tyre-pressures)
    "sand": [
        "Stuck in the sand? Don't dig. Let the air out of your tyres.",
        "A hard tyre stands on a tiny patch, so it digs itself in.",
        "Let it go soft, and the patch grows. Not wider. Longer.",
        "In one Land Cruiser test, from nineteen centimetres to thirty-three.",
        "Same weight, more rubber on the ground. So the car floats instead of digging.",
        "But pump them up before the road. At speed, a soft tyre can overheat, and come off the rim.",
    ],
}
ABOUT = {
    "tank": "Until 1978, a Toyota Land Cruiser FJ40 carried its fuel tank inside the cab, under the passenger seat. "
            "Where the filler pipe runs, and where the tank went in 1979.",
    "hoops": "Two small steel brackets on the bonnet of a Toyota Land Cruiser FJ40 are there to catch the windscreen. "
             "How the screen folds flat, and where the idea came from.",
    "hubs": "The front wheels of a Toyota Land Cruiser FJ40 have a dial in the middle: FREE or LOCK. What it disconnects, "
            "and why you have to turn both.",
    "thumb": "A 1977 Toyota Land Cruiser FJ40 has no power steering. Why a rock under the front tyre can hurt the driver's hand, "
             "and where off-road drivers keep their thumbs.",
    "sideways": "The two little back seats of a 1977 Toyota Land Cruiser FJ40 face each other. Europe banned side-facing seats from new "
                "cars; US rules still allow them, with a lap belt.",
    "clip": "The back wheels of a US-market Toyota Land Cruiser FJ40 are bolted to their axle shafts, and a small C-clip inside the "
            "differential keeps each shaft in. What can happen when a shaft snaps.",
    "river": "What an engine fan can do to its own radiator in deep water, and how off-road drivers prevent it. A fan with a fluid coupling, "
             "like the one on this 1977 Toyota Land Cruiser FJ40, can slip, so it is at less risk than a fixed one.",
    "sand": "Why drivers let air out of their tyres in the desert: the footprint of a soft tyre gets longer, not wider. "
            "Measured on a Land Cruiser: 19 cm at 40 psi, 33 cm at 15 psi (285/75 R16).",
}
HASHTAGS = "#LandCruiser #FJ40 #CarFacts #Shorts"
