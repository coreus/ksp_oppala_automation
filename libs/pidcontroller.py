import logging
class PIDController:
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.prev_error = 0
        self.prev_prev_error = 0
        self.integral = 0

    def setParameters(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        logging.debug('PID parameters updated: kp=' + str(self.kp) + ' ki=' + str(self.ki) + ' kd=' + str(self.kd))
    
    def compute(self, setpoint, measured_value, dt):
        # Calculer l'erreur
        error = setpoint - measured_value
        
        # Calculer l'intégrale et la dérivée
        self.integral += error * dt
        derivative = (error - self.prev_error) / dt

        # Calculer la sortie PID
        output = self.kp * error + self.ki * self.integral + self.kd * derivative

        # Mémoriser l'erreur pour la prochaine itération
        self.prev_error = error

        return output
    
    def computeDelta(self, setpoint, measured_value, dt):
        # Calculer l'erreur
        error = setpoint - measured_value
        logging.debug(('error: ' + str(error) + ' kp error: ' + str(self.kp * (error - self.prev_error)) + ' ki error: ' + str(self.ki * error * dt) + ' kd error: ' + str(self.kd * ( error - 2 * self.prev_error + self.prev_prev_error) / dt)))
        # Calculer la sortie PID
        output = self.kp * (error - self.prev_error) + self.ki * error * dt + self.kd * ( error - 2 * self.prev_error + self.prev_prev_error) / dt
        
        # Mémoriser l'erreur pour la prochaine itération
        self.prev_prev_error = self.prev_error
        self.prev_error = error

        return output