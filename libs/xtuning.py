from .abstract_predict_tuning import AbstractPredictTuning
import math
import logging

class XTuning(AbstractPredictTuning):
    MAX_ANGLE = 10
    def __init__(self,getTargetPitch, setTargetPitch, getVector, getDirection, getPitch) -> None:
        
        self.getTargetPitch = getTargetPitch
        self.setTargetPitch = setTargetPitch
        self.getPitch = getPitch
        self.getVector = getVector
        self.getDirection = getDirection
        self.step = 0.4
        super().__init__(self.getNorm)
        self.reset()
    
    def getNorm(self):
        vector = self.getVector()
        return math.sqrt(vector[0]**2 + vector[1]**2)

    def getScalarProduct(self):
        vector = self.getVector()
        direction = self.getDirection()
        return vector[0]*direction[0] + vector[1]*direction[1]

    def setStep(self,step) -> None:
        self.step = step

    def update(self,k):
        if abs(self.getTargetPitch()-self.getPitch())<2 and abs(self.getTargetPitch() - k*self.step) <= XTuning.MAX_ANGLE and k != 0:
            logging.debug('scalar product: ' + str(self.getScalarProduct()) + ' k: ' + str(k) )

            if self.getScalarProduct() > 0:
                self.setTargetPitch(self.getTargetPitch() + k*self.step)
            else:
                self.setTargetPitch(self.getTargetPitch() - k*self.step)

            
        
        