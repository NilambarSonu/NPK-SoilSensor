// ============================================================================
// ZTS-3002 SOIL SENSOR - PRODUCTION FIRMWARE (ESP32-S3)
// ============================================================================
// Based on: ZTS-3002-TR-N01 Manual (Modbus-RTU, IEEE754 floats for NPK)
// Purpose: Query moisture, temperature, conductivity, pH, N/P/K with frame-level
//          Modbus debugging, CRC validation, and unit test capability
// ============================================================================

#include <Arduino.h>
#include <time.h>

// ============================================================================
// CONFIGURATION & HARDWARE PINS (DO NOT CHANGE - soldered pins)
// ============================================================================
#define RS485_RX  16   // GPIO16 = UART1 RX
#define RS485_TX  17   // GPIO17 = UART1 TX
#define RS485_DE  18   // GPIO18 = Driver Enable (HIGH=transmit, LOW=receive)
#define RS485_RE  19   // GPIO19 = Receiver Enable (LOW=receive, HIGH=transmit)

#define MODBUS_BAUD      4800
#define MODBUS_ADDRESS   1      // Default sensor address
#define MODBUS_TIMEOUT   800    // ms
#define POLL_INTERVAL    5000   // ms

// ============================================================================
// REGISTER MAP (from manual, page 3-4, Modbus FC03 offsets)
// ============================================================================
#define REG_MOISTURE       0x0000   // 40001 - Moisture (x10)
#define REG_TEMPERATURE    0x0001   // 40002 - Temperature (x10, signed)
#define REG_CONDUCTIVITY   0x0002   // 40003 - Conductivity (raw)
#define REG_PH             0x0003   // 40004 - pH (x10)

// NPK: Floating point (IEEE754) - 2 registers each
#define REG_NITROGEN_H     0x03E8   // 41001 - N high word
#define REG_NITROGEN_L     0x03E9   // 41002 - N low word
#define REG_PHOSPHORUS_H   0x03F2   // 41011 - P high word
#define REG_PHOSPHORUS_L   0x03F3   // 41012 - P low word
#define REG_POTASSIUM_H    0x03FC   // 41021 - K high word
#define REG_POTASSIUM_L    0x03FD   // 41022 - K low word

// ============================================================================
// DATA STRUCTURES
// ============================================================================
struct SensorData {
  float moisture;          // %
  float temperature;       // C
  uint16_t conductivity;   // uS/cm
  float ph;                // pH
  float nitrogen;          // mg/kg
  float phosphorus;        // mg/kg
  float potassium;         // mg/kg
  uint32_t timestamp;      // millis()
  bool basicValid;
  bool npkValid;
  bool npkDataValid;       // Added field for NPK data validation
};

struct ModbusFrame {
  uint8_t addr;
  uint8_t func;
  uint16_t startReg;
  uint16_t regCount;
  uint8_t *data;
  uint16_t dataLen;
  uint16_t crc;
};

// ============================================================================
// CRC16 (Modbus RTU - polynomial 0xA001)
// ============================================================================
uint16_t crc16_modbus(uint8_t *buf, int len) {
  uint16_t crc = 0xFFFF;
  for (int i = 0; i < len; i++) {
    crc ^= buf[i];
    for (int j = 0; j < 8; j++) {
      if (crc & 1) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

// ============================================================================
// SERIAL UTILITIES
// ============================================================================
void printTimestamp() {
  static unsigned long bootMs = millis();
  unsigned long elapsed = millis() - bootMs;
  Serial.printf("[%7lu ms] ", elapsed);
}

void printHexFrame(const char *label, uint8_t *buf, int len) {
  printTimestamp();
  Serial.printf("%s: ", label);
  for (int i = 0; i < len; i++) {
    Serial.printf("%02X ", buf[i]);
  }
  Serial.println();
}

// ============================================================================
// MODBUS REQUEST BUILDING
// ============================================================================
// Build FC03 (Read Holding Registers) request frame
int buildModbusRequest(uint8_t *frame, uint8_t addr, uint16_t startReg, uint16_t regCount) {
  int pos = 0;
  
  frame[pos++] = addr;              // Slave address
  frame[pos++] = 0x03;              // Function code 03 (Read Holding Registers)
  frame[pos++] = (startReg >> 8);   // Starting register (high byte)
  frame[pos++] = (startReg & 0xFF); // Starting register (low byte)
  frame[pos++] = (regCount >> 8);   // Quantity of registers (high byte)
  frame[pos++] = (regCount & 0xFF); // Quantity of registers (low byte)
  
  // Calculate CRC
  uint16_t crc = crc16_modbus(frame, pos);
  frame[pos++] = (crc & 0xFF);      // CRC low
  frame[pos++] = (crc >> 8);        // CRC high
  
  return pos;
}

// ============================================================================
// MODBUS RESPONSE PARSING
// ============================================================================
bool validateModbusResponse(uint8_t *buf, int len, uint8_t expectedAddr, uint16_t *regs, int regCount) {
  printTimestamp();
  Serial.printf("Response length: %d bytes\n", len);
  
  if (len < 5) {
    printTimestamp();
    Serial.println("[ERROR] Response too short");
    return false;
  }
  
  uint8_t addr = buf[0];
  uint8_t func = buf[1];
  uint8_t byteCount = buf[2];
  
  printTimestamp();
  Serial.printf("Addr=0x%02X Func=0x%02X ByteCount=%d Expected=%d\n",
                addr, func, byteCount, regCount * 2);
  
  // Validate address and function
  if (addr != expectedAddr) {
    printTimestamp();
    Serial.printf("[ERROR] Address mismatch: got 0x%02X, expected 0x%02X\n", addr, expectedAddr);
    return false;
  }
  
  if (func != 0x03) {
    printTimestamp();
    Serial.printf("[ERROR] Function code mismatch: got 0x%02X, expected 0x03\n", func);
    return false;
  }
  
  // Validate byte count
  if (byteCount != regCount * 2) {
    printTimestamp();
    Serial.printf("[ERROR] Byte count mismatch: got %d, expected %d\n", byteCount, regCount * 2);
    return false;
  }
  
  // Validate frame length (addr + func + bytecount + data + CRC)
  int expectedLen = 1 + 1 + 1 + byteCount + 2;
  if (len != expectedLen) {
    printTimestamp();
    Serial.printf("[ERROR] Frame length mismatch: got %d, expected %d\n", len, expectedLen);
    return false;
  }
  
  // Validate CRC
  uint16_t receivedCrc = (buf[len-1] << 8) | buf[len-2];
  uint16_t calculatedCrc = crc16_modbus(buf, len - 2);
  
  printTimestamp();
  Serial.printf("CRC: received=0x%04X calculated=0x%04X ", receivedCrc, calculatedCrc);
  
  if (receivedCrc != calculatedCrc) {
    Serial.println("[FAIL]");
    return false;
  }
  Serial.println("[OK]");
  
  // Extract registers
  for (int i = 0; i < regCount; i++) {
    regs[i] = (buf[3 + i*2] << 8) | buf[3 + i*2 + 1];
    printTimestamp();
    Serial.printf("  Reg[%d] = 0x%04X (%u)\n", i, regs[i], regs[i]);
  }
  
  return true;
}

// ============================================================================
// MODBUS COMMUNICATION
// ============================================================================
bool modbusRead(uint8_t addr, uint16_t startReg, uint16_t regCount, uint16_t *result) {
  uint8_t txBuf[12];
  uint8_t rxBuf[256];
  
  // Build request
  int txLen = buildModbusRequest(txBuf, addr, startReg, regCount);
  
  printTimestamp();
  Serial.printf("=== MODBUS READ: addr=0x%02X reg=0x%04X count=%d ===\n", addr, startReg, regCount);
  printHexFrame("TX", txBuf, txLen);
  
  // Clear input buffer
  while (Serial1.available()) {
    Serial1.read();
  }
  
  // Set DE/RE for transmit
  digitalWrite(RS485_DE, HIGH);
  digitalWrite(RS485_RE, HIGH);
  delay(2);
  
  // Transmit
  Serial1.write(txBuf, txLen);
  Serial1.flush();
  
  // Set DE/RE for receive
  digitalWrite(RS485_DE, LOW);
  digitalWrite(RS485_RE, LOW);
  delay(2);
  
  // Wait for response with timeout
  unsigned long startTime = millis();
  int rxLen = 0;
  
  while (millis() - startTime < MODBUS_TIMEOUT) {
    if (Serial1.available()) {
      uint8_t byte = Serial1.read();
      rxBuf[rxLen++] = byte;
      
      // Minimal response is 8 bytes (addr + func + bytecount + 2 data + 2 CRC + margin)
      if (rxLen >= 8) {
        // Check if we have complete frame (depends on byte count)
        if (rxLen > 3) {
          uint8_t byteCount = rxBuf[2];
          int expectedTotal = 1 + 1 + 1 + byteCount + 2;
          if (rxLen >= expectedTotal) {
            break; // Got complete frame
          }
        }
      }
    }
  }
  
  printTimestamp();
  Serial.printf("Response received in %lums, length=%d\n", millis() - startTime, rxLen);
  
  if (rxLen == 0) {
    printTimestamp();
    Serial.println("[ERROR] No response from sensor");
    return false;
  }
  
  printHexFrame("RX", rxBuf, rxLen);
  
  // Validate and extract
  if (!validateModbusResponse(rxBuf, rxLen, addr, result, regCount)) {
    return false;
  }
  
  return true;
}

// ============================================================================
// DATA CONVERSION (per manual)
// ============================================================================
float convertTemperature(uint16_t raw) {
  // Manual: "Temperature real-time value (expanded 10 times)"
  // Signed 16-bit, negative temperatures in two's complement
  int16_t temp_raw = (raw > 32767) ? (int16_t)(raw - 65536) : (int16_t)raw;
  return temp_raw / 10.0f;
}

float convertMoisture(uint16_t raw) {
  // Manual: "Moisture content (expanded 10 times)"
  return raw / 10.0f;
}

float convertPH(uint16_t raw) {
  // Manual: "pH Real-time value (expanded tenfold)"
  return raw / 10.0f;
}

float assembleFloat(uint16_t high, uint16_t low) {
  // IEEE754 32-bit float from two 16-bit words
  union {
    uint32_t i;
    float f;
  } conv;
  conv.i = ((uint32_t)high << 16) | (uint32_t)low;
  return conv.f;
}

// ============================================================================
// SENSOR READ FUNCTIONS
// ============================================================================
bool readBasicParameters(SensorData &data) {
  uint16_t regs[4];
  
  printTimestamp();
  Serial.println("\n>>> Reading BASIC parameters (Moisture, Temp, Conductivity, pH)");
  
  if (!modbusRead(MODBUS_ADDRESS, REG_MOISTURE, 4, regs)) {
    return false;
  }
  
  data.moisture = convertMoisture(regs[0]);
  data.temperature = convertTemperature(regs[1]);
  data.conductivity = regs[2];
  data.ph = convertPH(regs[3]);
  
  // Validate ranges (per manual page 1)
  printTimestamp();
  Serial.println("\nBasic Parameter Validation:");
  
  bool valid = true;
  
  if (data.moisture < 0 || data.moisture > 100) {
    printTimestamp();
    Serial.printf("[WARN] Moisture %.1f%% out of range (0-100%%)\n", data.moisture);
    valid = false;
  } else {
    printTimestamp();
    Serial.printf("[OK] Moisture: %.1f%%\n", data.moisture);
  }
  
  if (data.temperature < -40 || data.temperature > 80) {
    printTimestamp();
    Serial.printf("[WARN] Temperature %.1fC out of range (-40 to 80C)\n", data.temperature);
    valid = false;
  } else {
    printTimestamp();
    Serial.printf("[OK] Temperature: %.1fC\n", data.temperature);
  }
  
  if (data.conductivity > 20000) {
    printTimestamp();
    Serial.printf("[WARN] Conductivity %u uS/cm out of range (0-20000)\n", data.conductivity);
    valid = false;
  } else {
    printTimestamp();
    Serial.printf("[OK] Conductivity: %u uS/cm\n", data.conductivity);
  }
  
  if (data.ph < 3 || data.ph > 9) {
    printTimestamp();
    Serial.printf("[WARN] pH %.1f out of range (3-9)\n", data.ph);
    valid = false;
  } else {
    printTimestamp();
    Serial.printf("[OK] pH: %.1f\n", data.ph);
  }
  
  data.basicValid = valid;
  return valid;
}

bool readNPKParameters(SensorData &data) {
  uint16_t regs[2];
  
  printTimestamp();
  Serial.println("\n>>> Reading NPK parameters (IEEE754 floats, 2 registers each)");
  
  // Nitrogen
  printTimestamp();
  Serial.println("\nNitrogen:");
  if (!modbusRead(MODBUS_ADDRESS, REG_NITROGEN_H, 2, regs)) {
    data.nitrogen = NAN;
    return false;
  }
  data.nitrogen = assembleFloat(regs[0], regs[1]);
  printTimestamp();
  Serial.printf("[OK] Nitrogen: %.2f mg/kg\n", data.nitrogen);
  delay(200);
  
  // Phosphorus
  printTimestamp();
  Serial.println("\nPhosphorus:");
  if (!modbusRead(MODBUS_ADDRESS, REG_PHOSPHORUS_H, 2, regs)) {
    data.phosphorus = NAN;
    return false;
  }
  data.phosphorus = assembleFloat(regs[0], regs[1]);
  printTimestamp();
  Serial.printf("[OK] Phosphorus: %.2f mg/kg\n", data.phosphorus);
  delay(200);
  
  // Potassium
  printTimestamp();
  Serial.println("\nPotassium:");
  if (!modbusRead(MODBUS_ADDRESS, REG_POTASSIUM_H, 2, regs)) {
    data.potassium = NAN;
    return false;
  }
  data.potassium = assembleFloat(regs[0], regs[1]);
  printTimestamp();
  Serial.printf("[OK] Potassium: %.2f mg/kg\n", data.potassium);
  
  data.npkDataValid = true;
  return true;
}

// ============================================================================
// UNIT TEST / SIMULATION
// ============================================================================
void unitTestGoodResponse() {
  // Simulates a valid response from manual example (page 4):
  // Query: 01 03 00 00 00 04 44 09
  // Response: 01 03 08 02 92 FF 9B 03 E8 57 B6
  // Moisture: 0x0292 = 658 -> 65.8%
  // Temperature: 0xFF9B = -101 -> -10.1C
  // Conductivity: 0x03E8 = 1000 uS/cm
  // pH: 0x0057 = 87 (but manual says 0x38=56 -> 5.6)
  
  printTimestamp();
  Serial.println("\n=== UNIT TEST: Good Response ===");
  
  uint8_t rxBuf[] = {0x01, 0x03, 0x08, 0x02, 0x92, 0xFF, 0x9B, 0x03, 0xE8, 0x57, 0xB6};
  uint16_t regs[4];
  
  printHexFrame("Simulated RX", rxBuf, sizeof(rxBuf));
  
  if (validateModbusResponse(rxBuf, sizeof(rxBuf), 0x01, regs, 4)) {
    printTimestamp();
    Serial.printf("Moisture: %.1f%%\n", regs[0] / 10.0f);
    printTimestamp();
    Serial.printf("Temperature: %.1fC\n", ((int16_t)regs[1]) / 10.0f);
    printTimestamp();
    Serial.printf("Conductivity: %u uS/cm\n", regs[2]);
    printTimestamp();
    Serial.printf("pH: %.1f\n", regs[3] / 10.0f);
  }
}

void unitTestBadCRC() {
  printTimestamp();
  Serial.println("\n=== UNIT TEST: Bad CRC ===");
  
  uint8_t rxBuf[] = {0x01, 0x03, 0x08, 0x02, 0x92, 0xFF, 0x9B, 0x03, 0xE8, 0x00, 0x00};
  uint16_t regs[4];
  
  printHexFrame("Simulated RX (bad CRC)", rxBuf, sizeof(rxBuf));
  
  if (!validateModbusResponse(rxBuf, sizeof(rxBuf), 0x01, regs, 4)) {
    printTimestamp();
    Serial.println("[Expected] CRC validation failed");
  }
}

// ============================================================================
// MAIN SETUP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(2000);
  
  Serial.println("\n\n");
  Serial.println("╔═══════════════════════════════════════════════════════════════╗");
  Serial.println("║     ZTS-3002 SOIL SENSOR - MODBUS RTU DIAGNOSTIC v3.0        ║");
  Serial.println("║          ESP32-S3 with Frame-Level Debugging                 ║");
  Serial.println("╚═══════════════════════════════════════════════════════════════╝");
  
  Serial.println("\n[INIT] Configuring RS485 interface:");
  pinMode(RS485_DE, OUTPUT);
  pinMode(RS485_RE, OUTPUT);
  digitalWrite(RS485_DE, LOW);
  digitalWrite(RS485_RE, LOW);
  Serial.printf("   DE (GPIO%d) = OUTPUT, RE (GPIO%d) = OUTPUT\n", RS485_DE, RS485_RE);
  
  Serial.println("\n[INIT] Starting UART1 (Serial1):");
  Serial1.begin(MODBUS_BAUD, SERIAL_8N1, RS485_RX, RS485_TX);
  Serial.printf("   Baud: %d, RX(GPIO%d), TX(GPIO%d)\n", MODBUS_BAUD, RS485_RX, RS485_TX);
  
  Serial.println("\n[CONFIG] Modbus RTU Master:");
  Serial.printf("   Slave Address: %d (0x%02X)\n", MODBUS_ADDRESS, MODBUS_ADDRESS);
  Serial.printf("   Timeout: %d ms\n", MODBUS_TIMEOUT);
  Serial.printf("   Poll Interval: %d ms\n", POLL_INTERVAL);
  
  Serial.println("\n[DIAGNOSTIC] Quick unit tests:");
  unitTestGoodResponse();
  delay(500);
  unitTestBadCRC();
  
  Serial.println("\n=== Ready ===");
  Serial.println("Commands:");
  Serial.println("  'b' = read basic params");
  Serial.println("  'n' = read NPK params");
  Serial.println("  'a' = read all");
  Serial.println("  't' = unit tests");
  Serial.println();
}

// ============================================================================
// MAIN LOOP
// ============================================================================
void loop() {
  static unsigned long lastPoll = 0;
  
  // Handle serial commands
  if (Serial.available()) {
    char cmd = Serial.read();
    Serial.println();
    
    switch (cmd) {
      case 'b': {
        SensorData data = {0};
        readBasicParameters(data);
        break;
      }
      case 'n': {
        SensorData data = {0};
        readNPKParameters(data);
        break;
      }
      case 'a': {
        SensorData data = {0};
        data.timestamp = millis();
        printTimestamp();
        Serial.println("\n╔═════════════════════════════════════════╗");
        Serial.println("║   FULL SENSOR READ                      ║");
        Serial.println("╚═════════════════════════════════════════╝");
        readBasicParameters(data);
        delay(300);
        readNPKParameters(data);
        printTimestamp();
        Serial.println("\n*** RESULTS ***");
        printTimestamp();
        Serial.printf("Moisture:    %.1f%%\n", data.moisture);
        printTimestamp();
        Serial.printf("Temperature: %.1fC\n", data.temperature);
        printTimestamp();
        Serial.printf("Conductivity:%u uS/cm\n", data.conductivity);
        printTimestamp();
        Serial.printf("pH:          %.1f\n", data.ph);
        printTimestamp();
        Serial.printf("Nitrogen:    %.2f mg/kg\n", data.nitrogen);
        printTimestamp();
        Serial.printf("Phosphorus:  %.2f mg/kg\n", data.phosphorus);
        printTimestamp();
        Serial.printf("Potassium:   %.2f mg/kg\n", data.potassium);
        break;
      }
      case 't': {
        unitTestGoodResponse();
        delay(500);
        unitTestBadCRC();
        break;
      }
      default:
        Serial.println("[INFO] Unknown command");
    }
    
    delay(100);
  }
  
  // Automatic polling every POLL_INTERVAL
  if (millis() - lastPoll >= POLL_INTERVAL) {
    SensorData data = {0};
    data.timestamp = millis();
    
    printTimestamp();
    Serial.println("\n╔═════════════════════════════════════════╗");
    Serial.println("║   AUTOMATIC POLL                        ║");
    Serial.println("╚═════════════════════════════════════════╝");
    
    readBasicParameters(data);
    delay(300);
    readNPKParameters(data);
    
    printTimestamp();
    Serial.println("\n*** RESULTS ***");
    printTimestamp();
    Serial.printf("Moisture:    %.1f%% | Temp: %.1fC | EC: %u uS/cm | pH: %.1f\n",
                  data.moisture, data.temperature, data.conductivity, data.ph);
    printTimestamp();
    Serial.printf("N: %.1f mg/kg | P: %.1f mg/kg | K: %.1f mg/kg\n",
                  data.nitrogen, data.phosphorus, data.potassium);
    
    lastPoll = millis();
  }
  
  delay(50);
}