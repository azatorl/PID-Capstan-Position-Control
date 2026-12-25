// UART bridge: PC (USB, 115200 baud) <-> PIC16F877A (9600 baud)
// Wiring: PIC RC6/TX -> D8, PIC RC7/RX <- D9, common GND
#include <AltSoftSerial.h>
AltSoftSerial pic;            // RX = D8, TX = D9 (fixed on the Uno)
void setup() {
  Serial.begin(115200);       // PC side
  pic.begin(9600);            // PIC side
}
void loop() {
  if (pic.available()) Serial.write(pic.read());
  if (Serial.available()) pic.write(Serial.read());
}