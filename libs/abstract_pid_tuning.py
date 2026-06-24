from abstract_tuning import AbstractTuning
from pidcontroller import PIDController
import logging

class AbstractPIDTuning(AbstractTuning):
    def __init__(self, getPosition):
        logging.basicConfig(level=logging.INFO)
        super().__init__(getPosition)
        self.pid = PIDController(kp=0.1, ki=0.01, kd=0.05)


    def tune(self) -> None:
        super().tune()
        correction = self.pid.computeDelta(self.targetPosition, self.getPosition(), 0.1)
        logging.debug('correction: ' + str(correction) + ' kp: ' + str(self.pid.kp) + ' ki: ' + str(self.pid.ki) + ' kd: ' + str(self.pid.kd))
        self.update(correction)
