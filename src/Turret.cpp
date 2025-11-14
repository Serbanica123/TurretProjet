#include <Turret.h>

LowLevelTurret::LowLevelTurret()
{
}

void LowLevelTurret::TCA9548A(uint8_t bus)
{
  Wire.beginTransmission(TCA_ADDR); // TCA9548A address
  Wire.write(1 << bus);             // send byte to select bus
  Wire.endTransmission();
}

void LowLevelTurret::init()
{
  Wire.begin();
  SimpleFOCDebug::enable(&Serial);
  // Yaw motor setup
  driverYaw.voltage_power_supply = MOTOR_VOLTAGE_SUPPLY;
  driverYaw.init();
  motorYaw.linkDriver(&driverYaw);

  TCA9548A(ENCODER_CHANNEL_M1);
  yawMotorSensor.init();
  motorYaw.linkSensor(&yawMotorSensor);
  motorYaw.voltage_limit = MOTOR_VOLTAGE_LIMIT;

  motorYaw.voltage_sensor_align = MOTOR_VOLTAGE_SENSOR_ALIGN;

  motorYaw.foc_modulation = MOTOR_FOC_MODULATION;

  // PID setup
  motorYaw.controller = YAW_MOTOR_CTRL_CONFIG.controller;
  motorYaw.PID_velocity.P = YAW_MOTOR_CTRL_CONFIG.pid_P;
  motorYaw.PID_velocity.I = YAW_MOTOR_CTRL_CONFIG.pid_I;
  motorYaw.PID_velocity.D = YAW_MOTOR_CTRL_CONFIG.pid_D;
  motorYaw.LPF_velocity.Tf = YAW_MOTOR_CTRL_CONFIG.lpf_Tf;
  motorYaw.PID_velocity.output_ramp = YAW_MOTOR_CTRL_CONFIG.pid_output_ramp;
  motorYaw.current_limit = 2.25;
  motorYaw.init();

  motorYaw.initFOC();

  motorYaw.useMonitoring(Serial);
  // Pitch motor setup
  driverPitch.voltage_power_supply = MOTOR_VOLTAGE_SUPPLY;
  driverPitch.init();
  motorPitch.linkDriver(&driverPitch);
  TCA9548A(ENCODER_CHANNEL_M2);
  pitchMotorSensor.init();
  motorPitch.linkSensor(&pitchMotorSensor);
  motorPitch.voltage_limit = MOTOR_VOLTAGE_LIMIT;
  motorPitch.current_limit = 2.25;
  motorPitch.voltage_sensor_align = MOTOR_VOLTAGE_SENSOR_ALIGN;

  motorPitch.foc_modulation = MOTOR_FOC_MODULATION;

  // PID setup
  motorPitch.controller = PITCH_MOTOR_CTRL_CONFIG.controller;
  motorPitch.PID_velocity.P = PITCH_MOTOR_CTRL_CONFIG.pid_P;
  motorPitch.PID_velocity.I = PITCH_MOTOR_CTRL_CONFIG.pid_I;
  motorPitch.PID_velocity.D = PITCH_MOTOR_CTRL_CONFIG.pid_D;
  motorPitch.LPF_velocity.Tf = PITCH_MOTOR_CTRL_CONFIG.lpf_Tf;
  motorPitch.PID_velocity.output_ramp = PITCH_MOTOR_CTRL_CONFIG.pid_output_ramp;
  motorPitch.init();
  motorPitch.initFOC();

  TCA9548A(ENCODER_CHANNEL_YAW);
  yawSensor.init();
  TCA9548A(ENCODER_CHANNEL_PITCH);
  pitchSensor.init();
}

void LowLevelTurret::run()
{
  TCA9548A(ENCODER_CHANNEL_M1);
  motorYaw.loopFOC();
  motorYaw.move();

  TCA9548A(ENCODER_CHANNEL_M2);
  motorPitch.loopFOC();
  motorPitch.move();
}

std::array<float, 4> LowLevelTurret::getFeedback(bool degrees)
{
  std::array<float, 4> feedback;

  TCA9548A(ENCODER_CHANNEL_YAW);
  yawSensor.update();
  feedback[0] = yawSensor.getVelocity();

  float yawAngle = yawSensor.getMechanicalAngle();
  yawAngle = wrapAngle(yawAngle - YAW_OFFSET);
  feedback[1] = (degrees == false)? yawAngle: radToDegrees(yawAngle);

  TCA9548A(ENCODER_CHANNEL_PITCH);
  pitchSensor.update();
  feedback[2] = pitchSensor.getVelocity();

  float pitchAngle = pitchSensor.getMechanicalAngle();
  pitchAngle = wrapAngle(pitchAngle - PITCH_OFFSET);
  feedback[3] = (degrees == false)? pitchAngle: radToDegrees(pitchAngle);

  return feedback;
}

void LowLevelTurret::setVelocities(float yawVelocity, float pitchVelocity)
{
  this->motorYaw.target = yawVelocity;
  this->motorPitch.target = pitchVelocity;
}
