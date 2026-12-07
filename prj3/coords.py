#!/usr/bin/env pybricks-micropython
from low_level_control.xyDrawController import XYDrawController
controller = XYDrawController()
controller.startOdometry(debugOdometry=False)

coordinates = [
    (5.0, 0.0, False),
    (5.0, 5.0, True),
    (0.0, 5.0, True),
    (0.0, 0.0, True),
    (5.0, 0.0, True),
]

try:
    for x, y, draw in coordinates:
        controller.goto(x, y, draw=draw, gotoNext=0.1, debug=True)
finally:
    controller.stopOdometry()
