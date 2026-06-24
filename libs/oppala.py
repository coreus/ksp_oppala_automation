
from krpc.services.spacecenter import Vessel
from typing import Type, TypeVar
import logging, time

T = TypeVar('T', bound='Oppala')

class Oppala(Vessel):
    ROLL_DIFF = 8
    @classmethod
    def cast(cls: Type[T], vessel: Vessel) -> T:
        vessel.__class__ = cls
        vessel.baseAngleTopLeftWing = 0
        vessel.baseAngleTopRightWing = 0
        vessel.baseAngleBottomLeftWing = 0
        vessel.baseAngleBottomRightWing = 0
        vessel.frontFlapAngle = vessel.parts.robotic_hinges[2].target_angle
        vessel.backFlapAngle = vessel.parts.robotic_hinges[0].target_angle
        return vessel
    
    def limitCurve(self,curve) -> float:
        return max(20, min(curve, 90))
    
    def getFrontFlapAngle(self) -> float:
        return self.frontFlapAngle
        #return self.parts.robotic_hinges[2].target_angle
        
    
    def getBackFlapAngle(self) -> float:
        return self.backFlapAngle
        #return self.parts.robotic_hinges[0].target_angle
        
    
    def setFrontFlap(self,curve) -> None:
        self.frontFlapAngle = self.limitCurve(curve)
        self.parts.robotic_hinges[2].target_angle = self.limitCurve(self.frontFlapAngle + self.baseAngleTopLeftWing)
        self.parts.robotic_hinges[3].target_angle = self.limitCurve(self.frontFlapAngle + self.baseAngleTopRightWing)
    
    def setBackFlap(self,curve) -> None:
        self.backFlapAngle = self.limitCurve(curve)
        self.parts.robotic_hinges[0].target_angle = self.limitCurve(self.backFlapAngle  - self.baseAngleBottomLeftWing)
        self.parts.robotic_hinges[1].target_angle = self.limitCurve(self.backFlapAngle  - self.baseAngleBottomRightWing)
    
    def rollLeft(self) -> None:
        if self.flight().pitch < 0:
            self.baseAngleTopLeftWing = Oppala.ROLL_DIFF
            self.baseAngleTopRightWing = 0
            self.baseAngleBottomLeftWing = 0
            self.baseAngleBottomRightWing = 0
        if self.flight().pitch > 0:
            self.baseAngleTopLeftWing = 0
            self.baseAngleTopRightWing = 0
            self.baseAngleBottomLeftWing = Oppala.ROLL_DIFF
            self.baseAngleBottomRightWing = 0

    def rollRight(self) -> None:
        if self.flight().pitch < 0:
            self.baseAngleTopLeftWing = 0
            self.baseAngleTopRightWing = Oppala.ROLL_DIFF
            self.baseAngleBottomLeftWing = 0
            self.baseAngleBottomRightWing = 0
        if self.flight().pitch > 0:
            self.baseAngleTopLeftWing = 0
            self.baseAngleTopRightWing = 0
            self.baseAngleBottomLeftWing = 0
            self.baseAngleBottomRightWing = Oppala.ROLL_DIFF

    def rollNone(self) -> None:
        self.resetBaseAngles()

    def turnLeft(self) -> None:
        #self.baseAngleTopLeftWing = Oppala.ROLL_DIFF
        #self.baseAngleTopRightWing = 0
        #self.baseAngleBottomLeftWing = 0
        #self.baseAngleBottomRightWing = -Oppala.ROLL_DIFF
        self.auto_pilot.target_roll = -Oppala.ROLL_DIFF
    
    def turnRight(self) -> None:
        #self.baseAngleTopLeftWing = 0
        #self.baseAngleTopRightWing = Oppala.ROLL_DIFF
        #self.baseAngleBottomLeftWing = -Oppala.ROLL_DIFF
        #self.baseAngleBottomRightWing = 0
        self.auto_pilot.target_roll = Oppala.ROLL_DIFF

    def goStraight(self) -> None:
        self.resetBaseAngles()
        self.auto_pilot.target_roll = 0

    def resetBaseAngles(self) -> None:
        self.baseAngleTopLeftWing = 0
        self.baseAngleTopRightWing = 0
        self.baseAngleBottomLeftWing = 0
        self.baseAngleBottomRightWing = 0

    def setSAS(self,mode = None):
        self.auto_pilot.disengage()
        self.control.sas = True
        time.sleep(0.1)
        self.control.sas_mode = (self.control.sas_mode.stability_assist if mode == None else mode)

    def deployLegs(self) -> None:
        for leg in self.parts.legs:
            logging.info("deploy legs")
            leg.deployed = True


    def activateRCS(self,active = True) -> None:
        for rcs in self.parts.rcs:
            if rcs.part.name == "RCSBlock.v2":
                rcs.enabled = active

    def deploySolarPanels(self, state = True):
        for panel in self.parts.solar_panels:
            panel.deployed = state
    
    def deployAntenna(self, state = True):
        try:
            self.parts.with_name("mediumDishAntenna")[0].antenna.deployed = state
        except IndexError:
            logging.warning("No mediumDishAntenna found, cannot deploy antenna")
        try:
            self.parts.with_name("HighGainAntenna")[0].antenna.deployed = state
        except IndexError:
            logging.warning("No HighGainAntenna found, cannot deploy antenna")
        time.sleep(1)
        
    def openDockingPort(self, state = True):
        self.parts.docking_ports[0].shielded = not state
