#include <AltSoftSerial.h>
AltSoftSerial pic;            // RX = D8, TX = D9 (UNO'da sabit)
void setup() {
  Serial.begin(115200);       // PC tarafı
  pic.begin(9600);            // PIC tarafı
}
void loop() {
  if (pic.available()) Serial.write(pic.read());
  if (Serial.available()) pic.write(Serial.read());
}