#ifndef TURRET_H
#define TURRET_H
#include "config.h"

inline float wrapAngle(float x)
{
  if (x > PI)
    x -= TWO_PI;
  if (x < -PI)
    x += TWO_PI;
  return x;
}

inline float radToDegrees(float radians)
{
  return radians * 180 / PI;
}

class LowLevelTurret
{
public:
  LowLevelTurret();
  void TCA9548A(uint8_t bus);
  void init();
  void run();
  void setVelocities(float yawVelocity, float pitchVelocity);

  std::array<float, 4> getFeedback(bool degrees = false);
  BLDCMotor motorYaw = BLDCMotor(M1_POLE_PAIRS);
  BLDCMotor motorPitch = BLDCMotor(M2_POLE_PAIRS);

  MagneticSensorI2C yawSensor = MagneticSensorI2C(ENCODER_TYPE);
  MagneticSensorI2C yawMotorSensor = MagneticSensorI2C(ENCODER_TYPE);
  MagneticSensorI2C pitchSensor = MagneticSensorI2C(ENCODER_TYPE);
  MagneticSensorI2C pitchMotorSensor = MagneticSensorI2C(ENCODER_TYPE);

private:
  BLDCDriver3PWM driverYaw = BLDCDriver3PWM(M1_A, M1_B, M1_C, M1_ENABLE);
  BLDCDriver3PWM driverPitch = BLDCDriver3PWM(M2_A, M2_B, M2_C, M2_ENABLE);
};

#endif