#!/usr/bin/env pybricks-micropython
import math
import threading
import _thread  # for allocate_lock(): the lock that makes ownership changes atomic

from pybricks.ev3devices import Motor
from pybricks.parameters import Direction, Port
from pybricks.tools import StopWatch, wait
from low_level_control.pid import PID

class XYDrawController:
    def __init__(self, x=0.0, y=0.0, drawZ=0.0, xMotor=Port.D, yMotor=Port.A, drawMotor=Port.C, xyMotorMaxDC=27.0, xMax=15.0, yMax=10.0, xyMotorKickDC=20.0, xyMotorRampRate=100.0, xyMotorRampDownRate=60.0, xyMotorKickFadeDistance=0.1, xyMaxSpeed=10.0, xyAcceleration=10.0):
        if xyMaxSpeed <= 0 or xyAcceleration <= 0:
            raise ValueError("xyMaxSpeed and xyAcceleration must be positive")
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
        self.xyMotorMaxDC = xyMotorMaxDC
        self.xyMaxSpeed = xyMaxSpeed
        self.xyAcceleration = xyAcceleration
        self.xMotorDC = 0.0
        self.yMotorDC = 0.0
        
        # Odometry parameters
        # wheelDiameter = 3.570 # cm
        self.wheelCircumferenceX = 3.572 * math.pi # cm; diameter*pi
        self.wheelCircumferenceY = 3.561 * math.pi # cm; diameter*pi
        self.debugOdometry = False
        self.odometryThread = threading.Thread(target=self._odometryLoop)
        self.drawZLiftTo = 25 # degrees
        self.drawZDownTo = -1 # degrees
        self.vx = 0.0 # cm/s
        self.vy = 0.0 # cm/s
        # Control parameters
        self.running = False
        self.xPID = PID(kP=20.0, kI=0.0, kD=0.0, outputRange=[-xyMotorMaxDC, xyMotorMaxDC], accumLimit=1000.0, accumUnder=3.0, resetIntegralOnSignChange=True) # cm
        self.yPID = PID(kP=20.0, kI=0.5, kD=0.0, outputRange=[-xyMotorMaxDC, xyMotorMaxDC], accumLimit=1000.0, accumUnder=4.0, resetIntegralOnSignChange=True) # cm
        self.drawPID = PID(kP=5.0, kI=0.0, kD=1.0, outputRange=[-40, 100], accumLimit=1000.0, accumUnder=1.0, resetIntegralOnSignChange=True) # cm
        
        self.prevTime = -0.0001
        
    def setDrawZ(self, targetZ, debug=False):
        while abs((targetZ) - self.drawZ) > 5:
            self.stopXY()
            wait(10)
            currentTime = self.timer.time()
            dt = currentTime - self.prevTime
            self.prevTime = currentTime
            outputZ = self.drawPID.calculate(target=targetZ, current=self.drawZ, dt=dt)
            if debug: 
                print("Draw PID Output: ", outputZ)
                print("Draw Motor Angle: ", self.drawZ, "Target Draw Z: ", targetZ)
                # wait(50)
            self.drawMotor.dc(outputZ + 10 if outputZ > 0 else outputZ)
    
    def goto(self, targetX, targetY, draw=False, gotoNext=0.1, debug=False):
        # In centimeters
        self.timer = StopWatch()
        self.prevTime = self.timer.time()
        self.xPID.reset()
        self.yPID.reset()
        targetX = max(0.0, min(targetX, self.xMax))
        targetY = max(0.0, min(targetY, self.yMax))
        self.setDrawZ(self.drawZDownTo if draw else self.drawZLiftTo, debug=debug)

        startX = self.x
        startY = self.y
        deltaX = targetX - startX
        deltaY = targetY - startY
        pathLength = math.sqrt(deltaX * deltaX + deltaY * deltaY)
        directionX = deltaX / pathLength if pathLength > 0 else 0.0
        directionY = deltaY / pathLength if pathLength > 0 else 0.0
        profileDistance = 0.0
        profileSpeed = 0.0

        while (profileDistance < pathLength or
               abs(targetX - self.x) > gotoNext or
               abs(targetY - self.y) > gotoNext):
            wait(10)
            currentTime = self.timer.time()
            dt = currentTime - self.prevTime
            self.prevTime = currentTime

            remainingDistance = pathLength - profileDistance
            brakingDistance = (profileSpeed * profileSpeed) / (2.0 * self.xyAcceleration)
            dtSeconds = max(dt, 0.0) / 1000.0
            if remainingDistance <= brakingDistance:
                profileSpeed = max(0.0, profileSpeed - self.xyAcceleration * dtSeconds)
            else:
                profileSpeed = min(
                    self.xyMaxSpeed,
                    profileSpeed + self.xyAcceleration * dtSeconds
                )
            profileDistance = min(
                pathLength,
                profileDistance + profileSpeed * dtSeconds
            )
            if profileDistance >= pathLength:
                profileSpeed = 0.0

            referenceX = startX + directionX * profileDistance
            referenceY = startY + directionY * profileDistance
            feedForward = self.xyMotorMaxDC * profileSpeed / self.xyMaxSpeed
            outputX = self.xPID.calculate(target=referenceX, current=self.x, dt=dt)
            outputY = self.yPID.calculate(target=referenceY, current=self.y, dt=dt)
            outputX += feedForward * directionX
            outputY += feedForward * directionY

            errorX = targetX - self.x
            errorY = targetY - self.y
            dominantError = max(abs(errorX), abs(errorY))
            if dominantError > gotoNext:
                syncX = errorX / dominantError
                syncY = errorY / dominantError
                kickFade = min(1.0, dominantError / self.xyMotorKickFadeDistance)
                kick = self.xyMotorKickDC * kickFade * profileSpeed / self.xyMaxSpeed
                outputX += kick * syncX
                outputY += kick * syncY

            outputZ = self.drawPID.calculate(target=self.drawZDownTo if draw else self.drawZLiftTo, current=self.drawZ, dt=dt)
            
            if debug:
                print("Target: (", targetX, ", ", targetY, ")")
                print("Current: (", self.x, ", ", self.y, ")")
                print("Profile Position: (", referenceX, ", ", referenceY, ")")
                print("Profile Speed: ", profileSpeed)
                print("PID Output: (", outputX, ", ", outputY, ")")
                print("Time delta: ", dt)
                print("Draw PID Output: ", outputZ, "\n")
                # wait(50)

            self.xMotorDC = self._rampDC(self.xMotorDC, outputX, dt)
            self.yMotorDC = self._rampDC(self.yMotorDC, outputY, dt)
            self.xMotorDC = max(-self.xyMotorMaxDC, min(self.xyMotorMaxDC, self.xMotorDC))
            self.yMotorDC = max(-self.xyMotorMaxDC, min(self.xyMotorMaxDC, self.yMotorDC))
            if debug:
                print("XY Motor DC: (", self.xMotorDC, ", ", self.yMotorDC, ")")
                # wait(50)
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
        self.x = xMotorRotation * (self.wheelCircumferenceX / 360.0) # cm
        self.y = yMotorRotation * (self.wheelCircumferenceY / 360.0) # cm
        self.drawZ = drawMotorRotation
        
        self.vx = self.xMotor.speed() * (self.wheelCircumferenceX / 360.0) # cm/s
        self.vy = self.yMotor.speed() * (self.wheelCircumferenceY / 360.0) # cm/s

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