#pragma once
#include "Arduino.h"
struct TMC2209Stepper {
 TMC2209Stepper(SerialPort*,float,int){}
 void begin(){}
 void pdn_disable(bool){}
 void I_scale_analog(bool){}
 void toff(int){}
 void rms_current(int){}
 void microsteps(int){}
 void en_spreadCycle(bool){}
 void pwm_autoscale(bool){}
 void TCOOLTHRS(int){}
 void SGTHRS(int){}
 int IFCNT(){return 0;}
 int version(){return 0;}
 int DRV_STATUS(){return 0;}
};
