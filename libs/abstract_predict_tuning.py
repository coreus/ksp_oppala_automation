from .abstract_tuning import AbstractTuning
import numpy as np
import logging

class AbstractPredictTuning(AbstractTuning):
    def __init__(self, getPosition):
        logging.basicConfig(level=logging.INFO)
        super().__init__(getPosition)
        self.positionAtZeroVelocity = 0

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
        speedTs = speedTs[speedTs<100]
        if len(speedTs) > 0 :
            t = speedTs[0]
            return currentPosition + currentVelocity * t + currentAcceleration * t * t / 2 + currentJerk * t * t * t / 6
        
        return False

    def tune(self) -> None:
        self.positionT0 = self.positionT1
        self.deltaPositionT0 = self.deltaPositionT1
        self.deltaDeltaPositionT0 = self.deltaDeltaPositionT1
        self.deltaDeltaDeltaPositionT0 = self.deltaDeltaDeltaPositionT1

        #position
        self.positionT1 = self.getPosition()
        #velocity
        self.deltaPositionT1 = self.positionT1 - self.positionT0
        #acceleration
        self.deltaDeltaPositionT1 = self.deltaPositionT1 - self.deltaPositionT0
        #jerk
        self.deltaDeltaDeltaPositionT1 = self.deltaDeltaPositionT1 - self.deltaDeltaPositionT0

        self.positionAtZeroVelocity = self.predictPositionAtZeroVelocity(self.positionT1, self.deltaPositionT1, self.deltaDeltaPositionT1, self.deltaDeltaDeltaPositionT1)

        if self.positionAtZeroVelocity == False:
            k = 0
            if (self.positionT1 > self.targetPosition and self.deltaPositionT1 > 0) or (self.positionT1 < self.targetPosition and self.deltaPositionT1 > 0):
                k = -1
            if (self.positionT1 > self.targetPosition and self.deltaPositionT1 < 0) or (self.positionT1 < self.targetPosition and self.deltaPositionT1 < 0):
                k = 1
            if self.positionT1 < self.targetPosition and self.deltaPositionT1 < -.1:
                k = 5
            logging.debug('k=' + str(k) + ' wont reach target position')
            self.update(k)
        else:
            #if we cross target position, which is good, we try to minimize error
            if (self.positionT1 > self.targetPosition and self.positionAtZeroVelocity < self.targetPosition - self.threshold ) or (self.positionT1 < self.targetPosition and self.positionAtZeroVelocity > self.targetPosition + self.threshold ) :
                k=0
                if self.positionT1 > self.targetPosition:
                    k = 1
                if self.positionT1 < self.targetPosition:
                    k = -1
                logging.debug('k=' + str(k) + ' will cross target position')
                self.update(k)
            else:
                if (self.positionT1 > self.targetPosition and self.positionAtZeroVelocity > self.targetPosition + self.threshold ) or (self.positionT1 < self.targetPosition and self.positionAtZeroVelocity < self.targetPosition - self.threshold ) :
                    k = 0
                    if self.positionT1 > self.targetPosition:
                        k = -1
                    if self.positionT1 < self.targetPosition:
                        k = 1
                    logging.debug('k=' + str(k) + ' will cross target position')
                    self.update(k)