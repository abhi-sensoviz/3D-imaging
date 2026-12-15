// Makes an XX3D-013 projector start with a stored pattern, without a PC.
// Measure the projector's serial holes (J7) first, projector on and nothing connected, TX against GND:
//   about -5 V or lower: RS232. Use an Arduino Nano or Uno with a MAX3232 module in between:
//     Nano TX (D1) -> MAX3232 TTL input,  MAX3232 RS232 output -> projector RX,  GND -> GND
//   about +3.3 V or +5 V: TTL. Leave the MAX3232 out, and use an Arduino with the same voltage.
// Unplug the TX wire while uploading this sketch over USB.

const byte CARD = 0x16;          // slot of the pattern to show
const byte BRIGHTNESS = 150;     // 0 to 249

void sendCommand(byte command, byte value) {
  byte packet[10] = {0x54, 0x80, command, value, 0, 0, 0, 0, 0, 0};
  for (int i = 0; i < 9; i++) packet[9] ^= packet[i];   // checksum
  Serial.write(packet, 10);
  Serial.flush();
  delay(300);
}

void setup() {
  Serial.begin(115200);
  delay(5000);                       // let the projector finish starting
  for (int i = 0; i < 3; i++) {      // repeat in case the first ones arrive too early
    sendCommand(0x04, 0x0F);         // normal mode, no automatic power-off
    sendCommand(0x08, 0x01);         // LED on
    sendCommand(0x02, BRIGHTNESS);
    sendCommand(0x01, CARD);
  }
}

void loop() {}
