from .abstract_predict_tuning import AbstractPredictTuning
import logging

class BankingTuning(AbstractPredictTuning):
    MAX_ANGLE = 5
    def __init__(self,getTargetRoll, setTargetRoll, getY, getRoll) -> None:
        super().__init__(getY)
        self.getTargetRoll = getTargetRoll
        self.setTargetRoll = setTargetRoll
        self.getRoll = getRoll
        self.step = 5.0
        self.reset()
        
    def setFrontState(self, auto) -> None:
        self.tuneFront = auto

    def setBackState(self, auto) -> None:
        self.tuneBack = auto
    
    def setStep(self,step) -> None:
        self.step = step

    def update(self,k):
        logging.debug('target roll: ' + str(self.getTargetRoll()) + ' current roll: ' + str(self.getRoll()) + ' k: ' + str(k) + ' step: ' + str(self.step))
        if abs(self.getTargetRoll()-self.getRoll())<2 and abs(self.getTargetRoll() - k*self.step) <= BankingTuning.MAX_ANGLE and k != 0:
            self.setTargetRoll(self.getTargetRoll() - k*self.step)
        
        