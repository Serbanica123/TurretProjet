#include <Arduino.h>
#include "Turret.h"
#include "config.h"

void TCA9548A(uint8_t bus)
{
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << bus);
  Wire.endTransmission();
}
std::array<float, 4> feedback;
LowLevelTurret turret = LowLevelTurret();
// --- Serial Commander ---
Commander command = Commander(Serial);
void doMotor(char *cmd) { command.motor(&turret.motorYaw, cmd); }

void setup()
{
  Serial.begin(SERIAL_BAUD);
  // // Add serial command 'Y' to set velocity
  turret.init();
  command.add('M', doMotor, (char*)'motor');
}

void loop()
{
  turret.setVelocities(0, 0);
  turret.run();
  feedback = turret.getFeedback(true);
  for (float sensor : feedback)
  {
    Serial.print(sensor);
    Serial.print(" ");
  }
  Serial.println();
}
