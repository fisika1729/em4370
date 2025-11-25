#include <HardwareSerial.h>

HardwareSerial rs485(2);   // UART2 on ESP32
#define DE_PIN 4           // RS485 DE/RE pin
#define SLAVE_ID 2
#define BAUDRATE 9600

// ---------------- CRC16 Modbus ----------------
uint16_t crc16_modbus(const uint8_t *data, uint16_t length) {
  uint16_t crc = 0xFFFF;
  for (uint16_t pos = 0; pos < length; pos++) {
    crc ^= (uint16_t)data[pos];
    for (int i = 0; i < 8; i++) {
      if (crc & 0x0001) {
        crc >>= 1;
        crc ^= 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

// ------------ IEEE754 FLOAT (big endian) ------------
float toFloat32(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3) {
  uint32_t raw = (uint32_t)b0 << 24 |
                 (uint32_t)b1 << 16 |
                 (uint32_t)b2 << 8  |
                 (uint32_t)b3;

  float f;
  memcpy(&f, &raw, sizeof(f));
  return f;
}

// -------- Send Modbus Request -----------
void sendModbusRequest(uint16_t reg, uint16_t count) {

  uint8_t frame[8];
  frame[0] = SLAVE_ID;
  frame[1] = 0x03; // Read holding registers
  frame[2] = reg >> 8;
  frame[3] = reg & 0xFF;
  frame[4] = count >> 8;
  frame[5] = count & 0xFF;

  uint16_t crc = crc16_modbus(frame, 6);
  frame[6] = crc & 0xFF;       // CRC Low
  frame[7] = (crc >> 8) & 0xFF; // CRC High

  digitalWrite(DE_PIN, HIGH);
  delayMicroseconds(500);
  rs485.write(frame, 8);
  rs485.flush();
  delayMicroseconds(500);
  digitalWrite(DE_PIN, LOW);
}

// -------- Read Modbus Response ----------
bool readResponse(uint8_t *buffer, uint16_t expectedBytes) {
  unsigned long start = millis();
  uint16_t idx = 0;

  while (millis() - start < 800) {
    if (rs485.available()) {
      buffer[idx++] = rs485.read();
      if (idx >= expectedBytes)
        return true;
    }
  }
  return false;
}

// -------- Read Float Register ------------
bool readFloatReg(uint16_t reg, const char* label) {

  sendModbusRequest(reg, 2);  // 2 registers = 4 bytes

  uint16_t expected = 3 + 4 + 2; // addr + func + bytecount + data + crc
  uint8_t resp[16];

  if (!readResponse(resp, expected)) {
    Serial.printf("%s : No response\n", label);
    return false;
  }

  uint16_t crc_calc = crc16_modbus(resp, expected - 2);
  uint16_t crc_recv = resp[expected - 2] | (resp[expected - 1] << 8);

  if (crc_calc != crc_recv) {
    Serial.printf("%s : CRC Error\n", label);
    return false;
  }

  float value = toFloat32(resp[3], resp[4], resp[5], resp[6]);
  Serial.printf("%-25s : %.3f\n", label, value);

  return true;
}

// ------------ Register List ----------------
struct RegDef {
  const char* name;
  uint16_t address;
};

RegDef registers[] = {
  {"Voltage_L1", 0x0010},
  {"Voltage_L2", 0x0012},
  {"Voltage_L3", 0x0014},
  {"Current_L1", 0x0016},
  {"Current_L2", 0x0018},
  {"Current_L3", 0x001A},
  {"Active_Power_L1", 0x0020},
  {"Active_Power_L2", 0x0022},
  {"Active_Power_L3", 0x0024},
  {"Active_Power_Total", 0x0026},
  {"Reactive_Power_L1", 0x0028},
  {"Reactive_Power_L2", 0x002A},
  {"Reactive_Power_L3", 0x002C},
  {"Frequency", 0x0040},
  {"Active_Energy_Import", 0x0160},
  {"Active_Energy_Export", 0x0162},
  {"Reactive_Energy_Import", 0x0164},
  {"Reactive_Energy_Export", 0x0168},
};

const int NUM_REGS = sizeof(registers)/sizeof(registers[0]);

// ----------------------------------------------------

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(DE_PIN, OUTPUT);
  digitalWrite(DE_PIN, LOW);

  rs485.begin(BAUDRATE, SERIAL_8N1, 16, 17);   // RX=16, TX=17

  Serial.println("EM4370 Energy Meter - ESP32");
}

void loop() {
  Serial.println("\n-------------------------------------------");

  for (int i = 0; i < NUM_REGS; i++) {
    readFloatReg(registers[i].address, registers[i].name);
    delay(50);
  }

  delay(2000);
}
