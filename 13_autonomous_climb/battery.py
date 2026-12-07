"""Estimated 6S battery energy, not a cell electrochemical or BMS model."""
import math
from physics import PRESSURE, TORQUE

NOMINAL_V=22.2
FULL_V=25.2
EMPTY_V=19.2
FAN_MAX_W=67.2            # Wonsmart 24 V * 2.8 A free-flow datasheet
MOTOR_IDLE_A=.2           # NFP 24 V datasheet
MOTOR_RATED_A=1.5
ELECTRONICS_W=8.          # estimate, MCU/camera/sensors
CONVERTER_EFF=.90        # assumption, regulated 24V rail
MAX_INPUT_W=(2*FAN_MAX_W+2*24*MOTOR_RATED_A+ELECTRONICS_W)/CONVERTER_EFF

class Battery:
    def __init__(self, capacity_ah=6., soc=100.):
        if not 0.1<=capacity_ah<=100 or not 0<=soc<=100: raise ValueError("battery configuration")
        self.capacity_ah=capacity_ah
        self.capacity_wh=NOMINAL_V*capacity_ah
        self.remaining_wh=self.capacity_wh*soc/100.
        self.initial_wh=self.remaining_wh
        self.power_w=0.
        self.fan_w=0.
        self.motor_w=0.

    @property
    def soc(self): return 100.*self.remaining_wh/self.capacity_wh
    @property
    def empty(self): return self.remaining_wh<=1e-9

    def step(self, dt, pressures, torques):
        if self.empty: self.power_w=self.fan_w=self.motor_w=0.; return
        # Fan affinity-law approximation (pressure ~ speed²; power ~ speed³).
        # A vented/failed fan in this experiment is electrically switched off.
        self.fan_w=sum(FAN_MAX_W*max(0.,min(1.,p/PRESSURE))**1.5 for p in pressures)
        self.motor_w=sum(24*(MOTOR_IDLE_A+(MOTOR_RATED_A-MOTOR_IDLE_A)
                           *min(1.,abs(t)/TORQUE)) for t in torques)
        self.power_w=(self.fan_w+self.motor_w+ELECTRONICS_W)/CONVERTER_EFF
        self.remaining_wh=max(0.,self.remaining_wh-self.power_w*max(0.,dt)/3600.)

    def state(self):
        # Linear OCV proxy; no sag, temperature or BMS cell balancing.
        voltage=EMPTY_V+(FULL_V-EMPTY_V)*self.soc/100.
        return dict(battery_soc=self.soc,battery_wh=self.remaining_wh,
                    battery_used_wh=self.initial_wh-self.remaining_wh,
                    battery_voltage=voltage,battery_current=self.power_w/voltage,
                    battery_power=self.power_w,battery_fan_w=self.fan_w,
                    battery_motor_w=self.motor_w,battery_empty=self.empty)

def return_energy_wh(s):
    # Worst-case conservative return budgeting, speed 0.035 m/s plus 20 s
    # stabilization, another 30% reserve. No regenerative braking credit.
    from physics import START
    return 1.3*MAX_INPUT_W*(max(0.,s-START)/.035+20.)/3600.
