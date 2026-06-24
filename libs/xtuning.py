from .abstract_predict_tuning import AbstractPredictTuning

class XTuning(AbstractPredictTuning):
    MAX_ANGLE = 10
    def __init__(self,getTargetPitch, setTargetPitch, getX, getPitch) -> None:
        super().__init__(getX)
        self.getTargetPitch = getTargetPitch
        self.setTargetPitch = setTargetPitch
        self.getPitch = getPitch
        self.step = 0.4
        self.pid.setParameters(kp=0.6, ki=0.3, kd=0.005)
        self.reset()
        
    def setFrontState(self, auto) -> None:
        self.tuneFront = auto

    def setBackState(self, auto) -> None:
        self.tuneBack = auto
    
    def setStep(self,step) -> None:
        self.step = step

    def update(self,k):
        if abs(self.getTargetPitch()-self.getPitch())<2 and abs(self.getTargetPitch() - k*self.step) <= XTuning.MAX_ANGLE and k != 0:
            self.setTargetPitch(self.getTargetPitch() - k*self.step)
        
        