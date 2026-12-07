#!/usr/bin/env pybricks-micropython
import math
import threading
import _thread  # for allocate_lock(): the lock that makes ownership changes atomic

from pybricks.ev3devices import Motor
from pybricks.parameters import Direction, Port
from pybricks.tools import StopWatch, wait
from low_level_control.pid import PID

class XYDrawController:
    def __init__(self, x=0.0, y=0.0, drawZ=0.0, xMotor=Port.D, yMotor=Port.A, drawMotor=Port.C, xyMotorMaxDC=17.0, xMax=15.0, yMax=10.0, xyMotorKickDC=16.0, xyMotorRampRate=30.0, xyMotorRampDownRate=120.0, xyMotorKickFadeDistance=0.5):
        self.x = x
        self.y = y
        self.drawZ = drawZ
        self.xMotor = Motor(xMotor, Direction.COUNTERCLOCKWISE)
        self.yMotor = Motor(yMotor, Direction.COUNTERCLOCKWISE)
        self.drawMotor = Motor(drawMotor, Direction.CLOCKWISE)
        self.xMax = xMax
        self.yMax = yMax
        self.xyMotorKickDC = xyMotorKickDC
        self.xyMotorRampRate = xyMotorRampRate
        self.xyMotorRampDownRate = xyMotorRampDownRate
        self.xyMotorKickFadeDistance = xyMotorKickFadeDistance
        self.xMotorDC = 0.0
        self.yMotorDC = 0.0
        
        # Odometry parameters
        wheelDiameter = 3.569 # cm
        self.wheelCircumference = wheelDiameter * math.pi # cm
        self.debugOdometry = False
        self.odometryThread = threading.Thread(target=self._odometryLoop)
        self.drawZLiftTo = 30 # degrees
        self.drawZDownTo = -1 # degrees
        # Control parameters
        self.running = False
        self.xPID = PID(kP=5.0, kI=0.3, kD=0.0, outputRange=[-xyMotorMaxDC, xyMotorMaxDC], accumLimit=1000.0, accumUnder=5.0, resetIntegralOnSignChange=True) # cm
        self.yPID = PID(kP=3.0, kI=0.1, kD=0.0, outputRange=[-xyMotorMaxDC, xyMotorMaxDC], accumLimit=1000.0, accumUnder=5.0, resetIntegralOnSignChange=True) # cm
        self.drawPID = PID(kP=4.0, kI=0.0, kD=1.0, outputRange=[-40, 100], accumLimit=1000.0, accumUnder=1.0, resetIntegralOnSignChange=True) # cm
        
        self.prevTime = -0.0001
    
    def goto(self, targetX, targetY, draw=False, gotoNext=0.1, debug=False):
        # In centimeters
        self.timer = StopWatch()
        self.prevTime = self.timer.time()
        self.xPID.reset()
        self.yPID.reset()
        while abs((self.drawZDownTo if draw else self.drawZLiftTo) - self.drawZ) > 5:
            self.stopXY()
            wait(10)
            currentTime = self.timer.time()
            dt = currentTime - self.prevTime
            self.prevTime = currentTime
            outputZ = self.drawPID.calculate(target=self.drawZDownTo if draw else self.drawZLiftTo, current=self.drawZ, dt=dt)
            if debug: 
                print("Draw PID Output: ", outputZ)
                print("Draw Motor Angle: ", self.drawZ, "Target Draw Z: ", self.drawZDownTo if draw else self.drawZLiftTo)
            self.drawMotor.dc(outputZ + 10 if outputZ > 0 else outputZ)
        while abs(targetX - self.x) > gotoNext or abs(targetY - self.y) > gotoNext:
            wait(10)
            currentTime = self.timer.time()
            dt = currentTime - self.prevTime
            self.prevTime = currentTime
            # Clamp target positions to the defined maximums
            targetX = max(0.0, min(targetX, self.xMax))
            targetY = max(0.0, min(targetY, self.yMax))
            
            errorX = targetX - self.x
            errorY = targetY - self.y

            # Calculate the PID outputs for X and Y
            outputX = self.xPID.calculate(target=targetX, current=self.x, dt=dt)
            outputY = self.yPID.calculate(target=targetY, current=self.y, dt=dt)
            outputZ = self.drawPID.calculate(target=self.drawZDownTo if draw else self.drawZLiftTo, current=self.drawZ, dt=dt)
            
            if debug:
                print("Target: (", targetX, ", ", targetY, ")")
                print("Current: (", self.x, ", ", self.y, ")")
                print("PID Output: (", outputX, ", ", outputY, ")")
                print("Accumulated Integral: (", self.xPID.integral, ", ", self.yPID.integral, ")")
                print("Time delta: ", dt)
                print("Draw PID Output: ", outputZ)

            # Fade kick near target
            if abs(errorX) > gotoNext:
                kickX = self.xyMotorKickDC * min(1.0, abs(errorX) / self.xyMotorKickFadeDistance)
                outputX += kickX if errorX > 0 else -kickX
            else:
                outputX = 0.0
            if abs(errorY) > gotoNext:
                kickY = self.xyMotorKickDC * min(1.0, abs(errorY) / self.xyMotorKickFadeDistance)
                outputY += kickY if errorY > 0 else -kickY
            else:
                outputY = 0.0

            self.xMotorDC = self._rampDC(self.xMotorDC, outputX, dt)
            self.yMotorDC = self._rampDC(self.yMotorDC, outputY, dt)
            if debug:
                print("Ramped XY DC: (", self.xMotorDC, ", ", self.yMotorDC, ")")
            self.drawMotor.dc(outputZ)
            self.xMotor.dc(self.xMotorDC)
            self.yMotor.dc(self.yMotorDC)
        self.stopXY()

    def _rampDC(self, current, target, dt):
        rampDown = abs(target) < abs(current) or current * target < 0
        rate = self.xyMotorRampDownRate if rampDown else self.xyMotorRampRate
        maxChange = rate * max(dt, 0) / 1000.0
        difference = target - current
        if abs(difference) <= maxChange:
            return target
        return current + maxChange if difference > 0 else current - maxChange
    
    def stopXY(self):
        self.xMotor.stop()
        self.yMotor.stop()
        self.xMotorDC = 0.0
        self.yMotorDC = 0.0
    
    def startOdometry(self, debugOdometry=False):
        if not self.running:
            self.debugOdometry = debugOdometry
            self.running = True
            self.odometryThread.start()
        
    def stopOdometry(self):
        if self.running:
            self.running = False

    def _odometryLoop(self):
        while self.running:
            # Get the current motor rotations
            xMotorRotation = self.xMotor.angle() # in degrees
            yMotorRotation = self.yMotor.angle() # in degrees
            drawMotorRotation = self.drawMotor.angle() # in degrees

            # Update odometry based on motor rotations
            self.odometryUpdate(xMotorRotation, yMotorRotation, drawMotorRotation)
            
            if self.debugOdometry:
                print("Odometry Update: (", self.x, ", ", self.y, ")", "Draw Motor Angle:", drawMotorRotation)
            wait(10) # yield 10ms so this thread doesnt busy-loop and potentially starve the control loop
        
    def odometryUpdate(self, xMotorRotation, yMotorRotation, drawMotorRotation):
        self.x = xMotorRotation * (self.wheelCircumference / 360.0)
        self.y = yMotorRotation * (self.wheelCircumference / 360.0)
        self.drawZ = drawMotorRotation

if __name__ == "__main__":
    xyController = XYDrawController()

    try:
        xyController.debugOdometry = True
        xyController.running = True
        xyController._odometryLoop()
    except KeyboardInterrupt:
        print("interrupted")
    finally:
        xyController.stopOdometry()