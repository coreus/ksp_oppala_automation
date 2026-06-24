from .abstract_predict_tuning import AbstractPredictTuning
import logging

class HeadTuning(AbstractPredictTuning):
    def __init__(self,turnLeft, turnRight, noTurn, getHeading, setAPHeading) -> None:
        super().__init__(getHeading)
        self.turnLeft = turnLeft
        self.turnRight = turnRight
        self.noTurn = noTurn
        self.setAPHeading = setAPHeading
        self.angle = 0  
        self.reset()
    
    def setAngle(self,angle) -> None:
        self.angle = angle
        self.setAPHeading(angle)

    
    def update(self,k):
        if abs(self.getPosition()-self.angle)>1:
            if self.getPosition() < self.angle:
                self.turnLeft()
            else:
                self.turnRight()
        else:
            self.noTurn()