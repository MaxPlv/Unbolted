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
}
ABOUT = {
    "tank": "Until 1978, a Toyota Land Cruiser FJ40 carried its fuel tank inside the cab, under the passenger seat. "
            "Where the filler pipe runs, and where the tank went in 1979.",
    "hoops": "Two small steel brackets on the bonnet of a Toyota Land Cruiser FJ40 are there to catch the windscreen. "
             "How the screen folds flat, and where the idea came from.",
    "hubs": "The front wheels of a Toyota Land Cruiser FJ40 have a dial in the middle: FREE or LOCK. What it disconnects, "
            "and why you have to turn both.",
}
HASHTAGS = "#LandCruiser #FJ40 #CarFacts #Shorts"
