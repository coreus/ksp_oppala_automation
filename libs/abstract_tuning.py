import logging
import abc
import numpy as np
from .pidcontroller import PIDController

class AbstractTuning(metaclass=abc.ABCMeta):
    def __init__(self, getPosition):
        logging.basicConfig(level=logging.INFO)
        self.threshold = 1
        self.targetPosition = 0
        self.getPosition = getPosition
        self.reset()
        self.pid = PIDController(kp=0.1, ki=0.01, kd=0.05)

    def setTargetPosition(self,target):
        self.targetPosition = target
        #self.reset()

    def getTargetPosition(self):
        return self.targetPosition
    
    def setThreshold(self,threshold):
        self.threshold = threshold
    
    def reset(self) -> None:
        self.positionT1 = self.getPosition()
        self.deltaPositionT1 = 0
        self.deltaDeltaPositionT1 = 0
        self.deltaDeltaDeltaPositionT1 = 0
    
    #return position when velocity reach 0 or false if that's not going to happen
    def predictPositionAtZeroVelocity(self,currentPosition, currentVelocity, currentAcceleration, currentJerk) -> float | bool:
        logging.debug('position: ' + str(currentPosition) + ' velocity: ' + str(currentVelocity) + ' acceleration: ' + str(currentAcceleration) + ' jerk: ' + str(currentJerk))

        #solve t when speed = 0
        speedTs = np.sort(np.roots([currentJerk/2, currentAcceleration, currentVelocity]).real)
        logging.debug('speedTs' + str(speedTs))
        #only future values of t
        speedTs = speedTs[speedTs>0]
        if len(speedTs) > 0 :
            t = speedTs[0]
            return currentPosition + currentVelocity * t + currentAcceleration * t * t / 2 + currentJerk * t * t * t / 6
        
        return False

    @abc.abstractmethod
    def update(self, k):
        return

    def tune(self) -> None:
        return

