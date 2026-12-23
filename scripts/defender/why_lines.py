"""What the narrator says in the question Shorts of the Defender (scripts/why.py). Plain data, no bpy.

One Short = one odd detail of the car: the question (or the odd fact) in the first second, the answer
in 20-27 s. Every fact has its source next to it; nothing goes in that has none.
"""
TITLES = {                       # the YouTube title and the two lines on the frame while the hook is said
    "seats": dict(title="Why Were These Defender Seats Banned?", hook=("WHY WERE THESE", "SEATS BANNED?")),
    "handbrake": dict(title="A Defender's Handbrake Doesn't Touch the Wheels", hook=("HANDBRAKE ON.", "WHEELS FREE?")),
    "ball": dict(title="Why Is There a Giant Steel Ball Behind This Wheel?", hook=("WHY THE GIANT", "STEEL BALL?")),
    "flaps": dict(title="Why Did Land Rovers Have Flaps Under the Windscreen?", hook=("WHAT ARE THESE", "FLAPS FOR?")),
}
LINES = {
    # Directive 2005/39/EC, recital 8 and art. 1 (side-facing seats prohibited in M1; no belt gives the same
    # safety as in a front-facing seat): adopted 7 Sept 2005, all new cars from 20 Oct 2007;
    # Autocar 2013 (2007: a pair of forward-facing rear seats)
    "seats": [
        "These Defender seats were banned.",
        "Four people in the back, sitting sideways, face to face.",
        "That's how six people fit into a car this short.",
        "But in a crash, you fly forward. Sit sideways, and no belt can hold you properly.",
        "In 2005, Europe voted to ban them. By 2007, they were gone from new cars.",
        "The Defender 90 got two seats instead, both facing forward.",
    ],
    # Defender owner's handbook 1991 and 1996: the handbrake acts on the transmission, not on the rear wheels;
    # it may not hold the car when it is jacked up, so chock a wheel. The reason is the differential: with the
    # shaft held, one rear wheel can turn forward while the lifted one turns back
    "handbrake": [
        "Pull the handbrake in a Defender, and it doesn't touch a single wheel.",
        "So what does it hold?",
        "This. One drum, on the back of the transfer box.",
        "Two shoes press against it from inside, and the shaft to the axle locks.",
        "Locked shaft, locked axle, parked car.",
        "But jack up one rear wheel, and the differential lets it spin. Now the car can roll away.",
        "That's why the handbook says: chock a wheel first.",
    ],
    # Land Rover Monthly and the workshop manual: the swivel housing turns on the ball, the CV joint lives
    # inside in oil or grease, a seal wipes the ball; pitting ruins the seal
    "ball": [
        "Why is there a giant steel ball behind this wheel?",
        "Because the front wheels have two jobs. They steer, and they pull.",
        "The ball is bolted to the axle, and never moves. The wheel swivels around it.",
        "Inside hides the driveshaft, with a joint that bends as you steer.",
        "That joint swims in grease, and one rubber ring keeps the grease in.",
        "But when the ball rusts, it chews through the ring, and your Land Rover starts to drip.",
    ],
    # littlegreenlandy.com "Scuttle Vents" (lever, air straight into the cab, hinged at the top, up to 2007);
    # Wikipedia, What Van?, CarsGuide (dropped in 2007 with the new dashboard, outline still in the pressing)
    "flaps": [
        "Why does this Land Rover have two flaps under the windscreen?",
        "Move a lever on the dash, the flap opens, and the wind blows straight into the cab.",
        "No fan needed, no ducts. Just a hole in the bulkhead, with a lid.",
        "Land Rovers had them for decades.",
        "Then, in 2007, they were gone.",
        "But look under the windscreen of a later one. The outline is still there, pressed into the metal.",
    ],
}
# first paragraph of the YouTube description
ABOUT = {
    "seats": "A short Land Rover Defender 90 used to carry six people, four of them on benches along the sides. "
             "Why Europe banned those seats, and what replaced them.",
    "handbrake": "The handbrake of a Land Rover Defender works on one drum behind the transfer box, not on the rear "
                 "wheels. How it holds the car, and why you chock a wheel before jacking one up.",
    "ball": "Behind each front wheel of a Land Rover Defender sits a steel ball. It lets the wheel steer and pull at "
            "the same time, and it is the reason old Land Rovers drip.",
    "flaps": "Two flaps under the windscreen were the fresh-air system of Land Rovers for decades. How they worked, "
             "and the trace they left in the bodywork after 2007.",
}
HASHTAGS = "#LandRover #Defender #CarFacts #Shorts"
