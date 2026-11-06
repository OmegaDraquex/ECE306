/*
 * ==============================================================================
 * Project: Seeed Studio XIAO SAMD21 I2C Slave Bridge for PMW3901 Optical Flow
 * Target: Seeed Studio XIAO SAMD21 (Arduino IDE)
 * Description: Reads PMW3901 optical flow over 4-wire SPI at high speed and
 *              acts as an I2C Slave at address 0x30 for the MSP430 robot car.
 *              Whenever the MSP430 requests 4 bytes over I2C, this bridge sends:
 *                [dX_low, dX_high, dY_low, dY_high] (signed 16-bit little-endian)
 *              and resets its internal running accumulators.
 *
 * Wiring from PMW3901 to XIAO SAMD21:
 *   PMW3901 VDD / 3V3  -> XIAO 3V3
 *   PMW3901 GND        -> XIAO D0 (Configured as OUTPUT LOW virtual ground)
 *   PMW3901 SCLK / CLK -> XIAO D8 (SCK)
 *   PMW3901 MOSI / MOS -> XIAO D10 (MOSI)
 *   PMW3901 MISO / MIS -> XIAO D9 (MISO)
 *   PMW3901 CS         -> XIAO D7
 *   PMW3901 RST        -> (Optional, or connect to D2)
 *
 * Wiring from XIAO SAMD21 to MSP430 Robot Car:
 *   XIAO 3V3           -> Robot 3.3V
 *   XIAO GND           -> Robot GND
 *   XIAO D4 (SDA)      -> Robot P2.0 (SDA) - Shared with BNO055 / VL53L0X
 *   XIAO D5 (SCL)      -> Robot P3.4 (SCL) - Shared with BNO055 / VL53L0X
 * ==============================================================================
 */

#include <Wire.h>
#include <SPI.h>

#define I2C_SLAVE_ADDRESS  0x30
#define PIN_GND_VIRTUAL    0   // D0 driven LOW as virtual ground for PMW3901
#define PIN_CS             7
#define PIN_RST            2

// PMW3901 Registers
#define REG_PRODUCT_ID     0x00
#define REG_REVISION_ID    0x01
#define REG_MOTION         0x02
#define REG_DELTA_X_L      0x03
#define REG_DELTA_X_H      0x04
#define REG_DELTA_Y_L      0x05
#define REG_DELTA_Y_H      0x06
#define REG_SQUAL          0x07

volatile int16_t accumulated_dx = 0;
volatile int16_t accumulated_dy = 0;
bool sensor_ok = false;

// SPI Helper Functions
uint8_t readReg(uint8_t reg) {
  digitalWrite(PIN_CS, LOW);
  SPI.transfer(reg & 0x7F); // Read bit (MSB = 0)
  delayMicroseconds(50);
  uint8_t val = SPI.transfer(0x00);
  digitalWrite(PIN_CS, HIGH);
  delayMicroseconds(5);
  return val;
}

void writeReg(uint8_t reg, uint8_t val) {
  digitalWrite(PIN_CS, LOW);
  SPI.transfer(reg | 0x80); // Write bit (MSB = 1)
  SPI.transfer(val);
  digitalWrite(PIN_CS, HIGH);
  delayMicroseconds(20);
}

void initPMW3901() {
  // First initialize Pin 0 as strong LOW virtual ground before touching sensor
  pinMode(PIN_GND_VIRTUAL, OUTPUT);
  digitalWrite(PIN_GND_VIRTUAL, LOW);
  delay(10);

  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);

  pinMode(PIN_RST, OUTPUT);
  digitalWrite(PIN_RST, HIGH);
  delay(10);
  digitalWrite(PIN_RST, LOW);
  delay(10);
  digitalWrite(PIN_RST, HIGH);
  delay(50);

  SPI.begin();
  SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE3));

  // Verify Product ID (should be 0x49)
  uint8_t pid = readReg(REG_PRODUCT_ID);
  Serial.print("PMW3901 Raw PID: 0x");
  Serial.println(pid, HEX);
  if (pid == 0x49) {
    sensor_ok = true;
    digitalWrite(LED_BUILTIN, LOW); // LED ON
  }

  // Recommended PMW3901 startup power sequence
  writeReg(0x3A, 0x5A); // Soft reset
  delay(5);
  readReg(REG_MOTION);
  readReg(REG_DELTA_X_L);
  readReg(REG_DELTA_X_H);
  readReg(REG_DELTA_Y_L);
  readReg(REG_DELTA_Y_H);
}

// I2C Request Handler: called whenever MSP430 reads from address 0x30
void requestEvent() {
  noInterrupts();
  int16_t send_x = accumulated_dx;
  int16_t send_y = accumulated_dy;
  accumulated_dx = 0;
  accumulated_dy = 0;
  interrupts();

  uint8_t payload[4];
  payload[0] = (uint8_t)(send_x & 0xFF);
  payload[1] = (uint8_t)((send_x >> 8) & 0xFF);
  payload[2] = (uint8_t)(send_y & 0xFF);
  payload[3] = (uint8_t)((send_y >> 8) & 0xFF);

  Wire.write(payload, 4);
}

// I2C Receive Handler: catches and discards any write bytes or bus probes sent to 0x30
// CRITICAL: Without this handler, SAMD21's SERCOM slave freezes and clamps SDA low!
void receiveEvent(int howMany) {
  while (Wire.available()) {
    Wire.read();
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH); // LED off initially

  // Guarantee Pin 0 is driven LOW immediately upon boot
  pinMode(PIN_GND_VIRTUAL, OUTPUT);
  digitalWrite(PIN_GND_VIRTUAL, LOW);

  initPMW3901();

  // Initialize I2C Slave at address 0x30 with both Request AND Receive callbacks
  Wire.begin(I2C_SLAVE_ADDRESS);
  Wire.onRequest(requestEvent);
  Wire.onReceive(receiveEvent);

  Serial.println("XIAO PMW3901 I2C Slave Ready at 0x30");
  Serial.print("Sensor status: ");
  Serial.println(sensor_ok ? "OK (0x49)" : "FAILED");
}

void loop() {
  static unsigned long last_print = 0;
  if (millis() - last_print >= 1000) {
    last_print = millis();
    Serial.print("PMW3901 status: ");
    Serial.print(sensor_ok ? "OK " : "FAIL ");
    Serial.print("PID: 0x");
    Serial.print(readReg(REG_PRODUCT_ID), HEX);
    Serial.print(" dX: ");
    Serial.print(accumulated_dx);
    Serial.print(" dY: ");
    Serial.println(accumulated_dy);
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN)); // toggle LED every second
  }

  if (!sensor_ok) {
    // Retry initialization every second if sensor not detected
    initPMW3901();
    delay(10);
    return;
  }

  // Poll motion registers periodically (~100 Hz)
  uint8_t motion = readReg(REG_MOTION);
  if (motion & 0x80) { // Motion occurred bit
    int16_t dx = (int16_t)(readReg(REG_DELTA_X_L) | (readReg(REG_DELTA_X_H) << 8));
    int16_t dy = (int16_t)(readReg(REG_DELTA_Y_L) | (readReg(REG_DELTA_Y_H) << 8));

    noInterrupts();
    accumulated_dx += dx;
    accumulated_dy += dy;
    interrupts();
  }

  delay(10);
}
