#ifndef PIDCONTROLLER_H
#define PIDCONTROLLER_H

#include <Arduino.h>

class PIDController {
private:
  float Kp, Ki, Kd;
  float prevError;
  float integral;
  unsigned long prevTime;
  const float INTEGRAL_MIN = -1000.0f;
  const float INTEGRAL_MAX = 1000.0f;

public:
  PIDController(float p, float i, float d);
  float compute(float error, unsigned long currentTime);
  void reset();
};

#endif
