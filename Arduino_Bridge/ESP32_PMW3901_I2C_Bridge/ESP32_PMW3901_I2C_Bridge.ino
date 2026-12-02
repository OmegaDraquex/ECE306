/*
 * ==============================================================================
 * Project: ESP32 DevKitC I2C Slave Bridge for PMW3901 Optical Flow
 * Target: ESP32 DevKitC (ESP-WROOM-32, Wi-Fi & BT disabled to save power)
 * Description: Reads PMW3901 optical flow over 4-wire bit-banged SPI using the
 *              proven 0x02..0x07 single-register sequence and exposes an 8-byte
 *              I2C slave packet at address 0x30 matching the XIAO SAMD21 format:
 *                [dX_L, dX_H, dY_L, dY_H, SQUAL, health_flags, shutter_L, shutter_H]
 * ==============================================================================
 */

#include <Wire.h>
#include <WiFi.h>

#define I2C_SLAVE_ADDRESS  0x30
#define PIN_I2C_SDA        21
#define PIN_I2C_SCL        22
#define PIN_LED            2

#define PIN_CS             5
#define PIN_SCK            18
#define PIN_MISO           19
#define PIN_MOSI           23

#define REG_PRODUCT_ID     0x00
#define REG_MOTION         0x02
#define REG_DELTA_X_L      0x03
#define REG_DELTA_X_H      0x04
#define REG_DELTA_Y_L      0x05
#define REG_DELTA_Y_H      0x06
#define REG_SQUAL          0x07
#define REG_RAWDATA_SUM    0x08
#define REG_SHUTTER_LOWER  0x0B
#define REG_SHUTTER_UPPER  0x0C

#define PMW3901_PROD_ID    0x49
#define FLOW_SQUAL_MIN     20
#define HEALTH_SPI_OK      0x01
#define HEALTH_MOTION_BIT  0x02
#define HEALTH_SQUAL_OK    0x04
#define HEALTH_EXPOSURE_OK 0x08

portMUX_TYPE flowMux = portMUX_INITIALIZER_UNLOCKED;
volatile int16_t  accumulated_dx = 0;
volatile int16_t  accumulated_dy = 0;
volatile uint8_t  latest_squal   = 0;
volatile uint8_t  latest_health  = 0;
volatile uint16_t latest_shutter = 0;
static uint8_t    spi_chip_ok    = 0;

static uint8_t spiTransferByte(uint8_t tx) {
  uint8_t rx = 0;
  for (uint8_t bit = 0x80u; bit != 0u; bit >>= 1) {
    digitalWrite(PIN_SCK, LOW);
    digitalWrite(PIN_MOSI, (tx & bit) ? HIGH : LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_SCK, HIGH);
    if (digitalRead(PIN_MISO)) {
      rx |= bit;
    }
    delayMicroseconds(2);
  }
  return rx;
}

uint8_t registerRead(uint8_t reg) {
  reg &= ~0x80u;
  digitalWrite(PIN_SCK, HIGH);
  digitalWrite(PIN_CS, LOW);
  delayMicroseconds(5);
  spiTransferByte(reg);
  delayMicroseconds(50);
  uint8_t value = spiTransferByte(0x00);
  delayMicroseconds(5);
  digitalWrite(PIN_CS, HIGH);
  delayMicroseconds(50);
  return value;
}

void registerWrite(uint8_t reg, uint8_t value) {
  reg |= 0x80u;
  digitalWrite(PIN_SCK, HIGH);
  digitalWrite(PIN_CS, LOW);
  delayMicroseconds(5);
  spiTransferByte(reg);
  spiTransferByte(value);
  delayMicroseconds(40);
  digitalWrite(PIN_CS, HIGH);
  delayMicroseconds(200);
}

static void initRegisters() {
  registerWrite(0x7F, 0x00);
  registerWrite(0x61, 0xAD);
  registerWrite(0x7F, 0x03);
  registerWrite(0x40, 0x00);
  registerWrite(0x7F, 0x05);
  registerWrite(0x41, 0xB3);
  registerWrite(0x43, 0xF1);
  registerWrite(0x45, 0x14);
  registerWrite(0x5B, 0x32);
  registerWrite(0x5F, 0x34);
  registerWrite(0x7B, 0x08);
  registerWrite(0x7F, 0x06);
  registerWrite(0x44, 0x1B);
  registerWrite(0x40, 0xBF);
  registerWrite(0x4E, 0x3F);
  registerWrite(0x7F, 0x08);
  registerWrite(0x65, 0x20);
  registerWrite(0x6A, 0x18);
  registerWrite(0x7F, 0x09);
  registerWrite(0x4F, 0xAF);
  registerWrite(0x5F, 0x40);
  registerWrite(0x48, 0x80);
  registerWrite(0x49, 0x80);
  registerWrite(0x57, 0x77);
  registerWrite(0x60, 0x78);
  registerWrite(0x61, 0x78);
  registerWrite(0x62, 0x08);
  registerWrite(0x63, 0x50);
  registerWrite(0x7F, 0x0A);
  registerWrite(0x45, 0x60);
  registerWrite(0x7F, 0x00);
  registerWrite(0x4D, 0x11);
  registerWrite(0x55, 0x80);
  registerWrite(0x74, 0x1F);
  registerWrite(0x75, 0x1F);
  registerWrite(0x4A, 0x78);
  registerWrite(0x4B, 0x78);
  registerWrite(0x44, 0x08);
  registerWrite(0x45, 0x50);
  registerWrite(0x64, 0xFF);
  registerWrite(0x65, 0x1F);
  registerWrite(0x7F, 0x14);
  registerWrite(0x65, 0x60);
  registerWrite(0x66, 0x08);
  registerWrite(0x63, 0x78);
  registerWrite(0x7F, 0x15);
  registerWrite(0x48, 0x58);
  registerWrite(0x7F, 0x07);
  registerWrite(0x41, 0x0D);
  registerWrite(0x43, 0x14);
  registerWrite(0x4B, 0x0E);
  registerWrite(0x45, 0x0F);
  registerWrite(0x44, 0x42);
  registerWrite(0x4C, 0x80);
  registerWrite(0x7F, 0x10);
  registerWrite(0x5B, 0x02);
  registerWrite(0x7F, 0x07);
  registerWrite(0x40, 0x41);
  registerWrite(0x70, 0x00);

  delay(100);
  registerWrite(0x32, 0x44);
  registerWrite(0x7F, 0x07);
  registerWrite(0x40, 0x40);
  registerWrite(0x7F, 0x06);
  registerWrite(0x62, 0xF0);
  registerWrite(0x63, 0x00);
  registerWrite(0x7F, 0x0D);
  registerWrite(0x48, 0xC0);
  registerWrite(0x6F, 0xD5);
  registerWrite(0x7F, 0x00);
  registerWrite(0x5B, 0xA0);
  registerWrite(0x4E, 0xA8);
  registerWrite(0x5A, 0x50);
  registerWrite(0x40, 0x80);
}

void initPMW3901() {
  digitalWrite(PIN_CS, HIGH); delay(1);
  digitalWrite(PIN_CS, LOW);  delay(1);
  digitalWrite(PIN_CS, HIGH); delay(1);

  registerWrite(0x3A, 0x5A); // Soft reset
  delay(5);

  uint8_t prod_id = registerRead(REG_PRODUCT_ID);
  spi_chip_ok = (prod_id == PMW3901_PROD_ID) ? 1 : 0;

  // Prime motion and delta latches before register table upload
  registerRead(REG_MOTION);
  registerRead(REG_DELTA_X_L);
  registerRead(REG_DELTA_X_H);
  registerRead(REG_DELTA_Y_L);
  registerRead(REG_DELTA_Y_H);
  delay(1);

  if (spi_chip_ok) {
    initRegisters();
    digitalWrite(PIN_LED, HIGH);
  }
}

void requestEvent() {
  portENTER_CRITICAL_ISR(&flowMux);
  // Map rotated PMW3901 mounting (-chip_dx = forward, chip_dy = lateral) into car frame (+Y = forward)
  int16_t  send_x       = accumulated_dy;
  int16_t  send_y       = (accumulated_dx == -32768) ? 32767 : (int16_t)(-accumulated_dx);
  uint8_t  send_squal   = latest_squal;
  uint8_t  send_health  = latest_health;
  uint16_t send_shutter = latest_shutter;
  accumulated_dx = 0;
  accumulated_dy = 0;
  portEXIT_CRITICAL_ISR(&flowMux);

  uint8_t payload[8];
  payload[0] = (uint8_t)(send_x & 0xFF);
  payload[1] = (uint8_t)((send_x >> 8) & 0xFF);
  payload[2] = (uint8_t)(send_y & 0xFF);
  payload[3] = (uint8_t)((send_y >> 8) & 0xFF);
  payload[4] = send_squal;
  payload[5] = send_health;
  payload[6] = (uint8_t)(send_shutter & 0xFF);
  payload[7] = (uint8_t)((send_shutter >> 8) & 0xFF);
  Wire.write(payload, 8);
}

void receiveEvent(int howMany) {
  (void)howMany;
  while (Wire.available()) {
    Wire.read();
  }
}

void setup() {
  WiFi.mode(WIFI_OFF);
  btStop();

  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  pinMode(PIN_SCK, OUTPUT);
  digitalWrite(PIN_SCK, HIGH);
  pinMode(PIN_MOSI, OUTPUT);
  digitalWrite(PIN_MOSI, LOW);
  pinMode(PIN_MISO, INPUT_PULLUP);
  delay(350);

  initPMW3901();

  Wire.onRequest(requestEvent);
  Wire.onReceive(receiveEvent);
  Wire.begin((uint8_t)I2C_SLAVE_ADDRESS, PIN_I2C_SDA, PIN_I2C_SCL, 100000);

  Serial.println("ESP32 PMW3901 I2C Bridge @ 0x30");
}

void loop() {
  static unsigned long last_dbg = 0;
  static uint8_t dead_frame_polls = 0;

  if (!spi_chip_ok) {
    initPMW3901();
    digitalWrite(PIN_LED, !digitalRead(PIN_LED));
    if (millis() - last_dbg >= 500) {
      last_dbg = millis();
      Serial.print("PMW FAIL PID=0x");
      Serial.print(registerRead(REG_PRODUCT_ID), HEX);
      Serial.print(" REV=0x");
      Serial.print(registerRead(0x01), HEX);
      Serial.print(" MOT=0x");
      Serial.println(registerRead(REG_MOTION), HEX);
    }
    delay(250);
    return;
  }

  uint8_t motion = registerRead(REG_MOTION);
  int16_t dx = 0;
  int16_t dy = 0;
  if ((motion & 0x80u) && (motion != 0xFFu)) {
    uint8_t xl = registerRead(REG_DELTA_X_L);
    uint8_t xh = registerRead(REG_DELTA_X_H);
    uint8_t yl = registerRead(REG_DELTA_Y_L);
    uint8_t yh = registerRead(REG_DELTA_Y_H);
    dx = (int16_t)((uint16_t)xl | ((uint16_t)xh << 8));
    dy = (int16_t)((uint16_t)yl | ((uint16_t)yh << 8));
  }
  uint8_t squal = registerRead(REG_SQUAL);
  uint8_t raw_sum = registerRead(REG_RAWDATA_SUM);
  uint16_t shutter = (uint16_t)registerRead(REG_SHUTTER_LOWER) |
                     ((uint16_t)registerRead(REG_SHUTTER_UPPER) << 8);

  if (squal == 0u && raw_sum == 0u && shutter == 900u) {
    if (++dead_frame_polls >= 25u) {
      dead_frame_polls = 0u;
      initPMW3901();
    }
  } else {
    dead_frame_polls = 0u;
  }

  uint8_t health = 0;
  if (spi_chip_ok && motion != 0xFFu) {
    health |= HEALTH_SPI_OK;
  }
  if (motion & 0x80u) {
    health |= HEALTH_MOTION_BIT;
  }
  if (squal >= FLOW_SQUAL_MIN) {
    health |= HEALTH_SQUAL_OK;
  }
  if (shutter > 0 && shutter < 0xFFF0u && raw_sum > 10) {
    health |= HEALTH_EXPOSURE_OK;
  }

  portENTER_CRITICAL(&flowMux);
  latest_squal   = squal;
  latest_health  = health;
  latest_shutter = shutter;
  if ((motion & 0x80u) && (motion != 0xFFu)) {
    if (dx != 0 || dy != 0) {
      int32_t nx = (int32_t)accumulated_dx + (int32_t)dx;
      int32_t ny = (int32_t)accumulated_dy + (int32_t)dy;
      if (nx > 32000L)       nx = 32000L;
      else if (nx < -32000L) nx = -32000L;
      if (ny > 32000L)       ny = 32000L;
      else if (ny < -32000L) ny = -32000L;
      accumulated_dx = (int16_t)nx;
      accumulated_dy = (int16_t)ny;
    }
  }
  portEXIT_CRITICAL(&flowMux);

  if (millis() - last_dbg >= 500) {
    last_dbg = millis();
    Serial.print("MOT="); Serial.print(motion, HEX);
    Serial.print(" dx="); Serial.print(dx);
    Serial.print(" dy="); Serial.print(dy);
    Serial.print(" SQ="); Serial.print(squal);
    Serial.print(" RAW="); Serial.print(raw_sum);
    Serial.print(" SH="); Serial.print(shutter);
    Serial.print(" FL="); Serial.println(health, HEX);
  }

  delay(10);
}
