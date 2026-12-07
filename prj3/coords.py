#!/usr/bin/env pybricks-micropython
from low_level_control.xyDrawController import XYDrawController
controller = XYDrawController()
controller.startOdometry(debugOdometry=False)

coordinates = [
    (0.0, 0.0),
    (5.0, 0.0),
    (5.0, 5.0),
    (0.0, 5.0),
    (0.0, 0.0),
]

try:
    for x, y in coordinates:
        controller.goto(x, y, draw=True, gotoNext=0.1, debug=True)
finally:
    controller.stopOdometry()
