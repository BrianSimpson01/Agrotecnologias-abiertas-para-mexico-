#include <Wire.h>

void setup() {
  Serial.begin(9600);
  Wire.begin();
  Wire.setClock(100000);
}

void loop() {
  Wire.beginTransmission(0x36);
  Wire.write(0x0C);
  byte error = Wire.endTransmission();

  if (error != 0) {
    Serial.print("Error I2C: ");
    Serial.println(error);
  } else {
    byte cantidad = Wire.requestFrom((uint8_t)0x36, (uint8_t)2);

    if (cantidad == 2) {
      uint16_t posicion = (uint16_t)Wire.read() << 8;
      posicion |= Wire.read();

      Serial.println(posicion & 0x0FFF);
    } else {
      Serial.print("Bytes recibidos: ");
      Serial.println(cantidad);
    }
  }

  delay(10);
}
