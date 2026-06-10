/*!
 * Serial bridge for DFRobot Matrix Lidar SEN0628.
 *
 * Upload this to an Arduino-compatible board connected to the sensor over I2C.
 * The PC viewer reads the Y0/Y1/... rows printed by this sketch.
 */
#include "DFRobot_MatrixLidar.h"

DFRobot_MatrixLidar_I2C tof(0x33);
uint16_t buf[64];

void setup(void) {
  Serial.begin(115200);

  while (tof.begin() != 0) {
    Serial.println("begin error");
    delay(1000);
  }

  while (tof.setRangingMode(eMatrix_8X8) != 0) {
    Serial.println("init error");
    delay(1000);
  }

  Serial.println("init success");
}

void loop(void) {
  if (tof.getAllData(buf) != 0) {
    Serial.println("read error");
    delay(100);
    return;
  }

  for (uint8_t y = 0; y < 8; y++) {
    Serial.print("Y");
    Serial.print(y);
    Serial.print(": ");

    for (uint8_t x = 0; x < 8; x++) {
      Serial.print(buf[y * 8 + x]);
      Serial.print(",");
    }

    Serial.println();
  }

  Serial.println("------------------------------");
  delay(100);
}
