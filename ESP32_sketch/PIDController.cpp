#include "PIDController.h"

PIDController::PIDController(float p, float i, float d)
  : Kp(p), Ki(i), Kd(d), prevError(0), integral(0), prevTime(0) {}

float PIDController::compute(float error, unsigned long currentTime) {
  float dt = (currentTime - prevTime) / 1000.0f;
  prevTime = currentTime;
  if (dt <= 0) return 0;

  float proportional = Kp * error;
  integral += error * dt;
  integral = constrain(integral, INTEGRAL_MIN, INTEGRAL_MAX);
  float integralTerm = Ki * integral;
  float derivative = (error - prevError) / dt;
  prevError = error;
  float derivativeTerm = Kd * derivative;

  return proportional + integralTerm + derivativeTerm;
}

void PIDController::reset() {
  prevError = 0;
  integral = 0;
  prevTime = 0;
}
