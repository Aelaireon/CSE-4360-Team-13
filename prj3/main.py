#!/usr/bin/env pybricks-micropython
from pybricks.ev3devices import Motor
from pybricks.hubs import EV3Brick
from pybricks.parameters import Port
from pybricks.tools import wait

from low_level_control.xyDrawController import XYDrawController

def main():
    ev3 = EV3Brick()

    xyDrawController = XYDrawController()

    try:
        xyDrawController.startOdometry(debugOdometry=False)
        while True:
            # Example usage: Move to (5, 5)
            
            xyDrawController.goto(15.0, 10.0, draw=True, gotoNext=0.1, debug=True)
            xyDrawController.goto(0.0, 0.0, draw=False, gotoNext=0.1, debug=True)
            xyDrawController.goto(15.0, 0.0, draw=True, gotoNext=0.1, debug=True)
            xyDrawController.goto(0.0, 0.0, draw=False, gotoNext=0.1, debug=True)
            xyDrawController.goto(0.0, 10.0, draw=True, gotoNext=0.1, debug=True)
            xyDrawController.goto(0.0, 0.0, draw=False, gotoNext=0.1, debug=True)
            """
            # hexagon
            xyDrawController.goto(12.5, 5.0, draw=False, gotoNext=0.1, debug=True)
            xyDrawController.goto(10.0, 9.33, draw=True, gotoNext=0.1, debug=True)
            xyDrawController.goto(5.0, 9.33, draw=True, gotoNext=0.1, debug=True)
            xyDrawController.goto(2.5, 5.0, draw=True, gotoNext=0.1, debug=True)
            xyDrawController.goto(5.0, 0.67, draw=True, gotoNext=0.1, debug=True)
            xyDrawController.goto(10.0, 0.67, draw=True, gotoNext=0.1, debug=True)
            """
            
            pass
            # break
    except KeyboardInterrupt:
        print("interrupted")
    finally:
        xyDrawController.stopOdometry()

if __name__ == "__main__":
    main()