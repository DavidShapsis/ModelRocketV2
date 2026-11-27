from machine import Pin, PWM

class Servo:
    def __init__(self, pin_num, freq=50):
        self.pin_num = pin_num
        self.freq = freq
        self.min_duty = 1638
        self.max_duty = 8192
        self.pwm = None
        self._start()

    def _start(self):
        self.pwm = PWM(Pin(self.pin_num))
        self.pwm.freq(self.freq)

    def write_angle(self, degrees):
        if self.pwm is None:
            self._start()
        if degrees < 0: degrees = 0
        if degrees > 180: degrees = 180
        duty = int(self.min_duty + (degrees / 180.0) * (self.max_duty - self.min_duty))
        self.pwm.duty_u16(duty)

    def deinit(self):
        if self.pwm is not None:
            self.pwm.deinit()
            self.pwm = None