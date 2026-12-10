#!/usr/bin/env pybricks-micropython
from low_level_control.xyDrawController import XYDrawController
controller = XYDrawController()
controller.startOdometry(debugOdometry=False)

gotoNext = 0.3
coordinates = [
    # triangle
    # (15.0, 0.0, False),
    # (0.0, 5.0, True),
    # (0.0, 0.0, True),
    # (15.0, 0.0, True),
    # (15.0, 5.0, True),
    # (0.0, 0.0, True),
    # (0.0, 5.0, True),
    # (15.0, 5.0, True),

    # rectangle
    # (0.0, 10.0, False),
    # (15.0, 10.0, True),
    # (15.0, 0.0, True),
    # (0.0, 0.0, True),
    # (0.0, 10.0, True),
    # (0.0, 0.0, False),

    # hourglass-like shape
    # (0.0, 10.0, True),
    # (0.0, 0.0, False),

    # (15.0, 10.0, True),
    # (15.0, 0.0, True),
    # (0.0, 10.0, True),

    # hexagon
    (12.5, 5.0, False),
    (10.0, 9.33, True),
    (5.0, 9.33, True),
    (2.5, 5.0, True),
    (5.0, 0.67, True),
    (10.0, 0.67, True),
    (12.5, 5.0, True),
    
    # (15.0, 0.0, False),
]

try:
    while True:
        for x, y, draw in coordinates:
            controller.goto(x, y, draw=draw, gotoNext=gotoNext, debug=True)
        x, y, draw = (0.0, 0.0, False)
        controller.goto(x, y, draw=draw, gotoNext=gotoNext, debug=True)
        x, y, draw = (0.0, 0.0, True)
        controller.goto(x, y, draw=draw, gotoNext=gotoNext, debug=True)
finally:
    # x, y, draw = (0.0, 0.0, False)
    # controller.goto(x, y, draw=draw, gotoNext=gotoNext, debug=False)
    # x, y, draw = (0.0, 0.0, True)
    # controller.goto(x, y, draw=draw, gotoNext=gotoNext, debug=False)
    controller.stopOdometry()
