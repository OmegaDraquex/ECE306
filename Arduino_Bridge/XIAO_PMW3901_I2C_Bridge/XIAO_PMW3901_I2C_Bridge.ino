/*
 * ==============================================================================
 * Project: Seeed Studio XIAO SAMD21 I2C Slave Bridge for PMW3901 Optical Flow
 * Target: Seeed Studio XIAO SAMD21 (Arduino IDE)
 * Description: Motion_Burst (0x16) driver using official Bitcraze Crazyflie struct.
 * ==============================================================================
 */

#include <Wire.h>
#include <SPI.h>

#define I2C_SLAVE_ADDRESS  0x30
#define PIN_GND_VIRTUAL    0   // D0 driven LOW as virtual ground for PMW3901
#define PIN_CS             7

#define PMW3901_PROD_ID    0x49
#define FLOW_SQUAL_MIN     20
#define HEALTH_SPI_OK      0x01
#define HEALTH_MOTION_BIT  0x02
#define HEALTH_SQUAL_OK    0x04
#define HEALTH_EXPOSURE_OK 0x08

typedef struct __attribute__((packed)) {
  uint8_t  motion;
  uint8_t  observation;
  int16_t  deltaX;
  int16_t  deltaY;
  uint8_t  squal;
  uint8_t  rawDataSum;
  uint8_t  maxRawData;
  uint8_t  minRawData;
  uint16_t shutter;
} motionBurst_t;

volatile int16_t  accumulated_dx    = 0;
volatile int16_t  accumulated_dy    = 0;
volatile uint8_t  latest_squal      = 0;
volatile uint8_t  latest_health     = 0;
volatile uint16_t latest_shutter    = 0;
static   uint8_t  spi_chip_ok       = 0;

uint8_t registerRead(uint8_t reg) {
  reg &= ~0x80u;
  SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE3));
  digitalWrite(PIN_CS, LOW);
  delayMicroseconds(50);
  SPI.transfer(reg);
  delayMicroseconds(50);
  uint8_t value = SPI.transfer(0);
  delayMicroseconds(100);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
  delayMicroseconds(50);
  return value;
}

void registerWrite(uint8_t reg, uint8_t value) {
  reg |= 0x80u;
  SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE3));
  digitalWrite(PIN_CS, LOW);
  delayMicroseconds(50);
  SPI.transfer(reg);
  SPI.transfer(value);
  delayMicroseconds(50);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
  delayMicroseconds(200);
}

void initRegisters() {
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
  registerWrite(0x68, 0x70);
  registerWrite(0x69, 0x02);
  registerWrite(0x7F, 0x0A);
  registerWrite(0x72, 0x05);
  registerWrite(0x7F, 0x00);
  registerWrite(0x61, 0x00);
  registerWrite(0x7F, 0x0D);
  registerWrite(0x48, 0xC0);
  registerWrite(0x7F, 0x00);
  registerWrite(0x40, 0x00);
  delay(10);
}

void setup() {
  pinMode(PIN_GND_VIRTUAL, OUTPUT);
  digitalWrite(PIN_GND_VIRTUAL, LOW);

  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);

  SPI.begin();
  delay(10);

  digitalWrite(PIN_CS, HIGH); delay(1);
  digitalWrite(PIN_CS, LOW);  delay(1);
  digitalWrite(PIN_CS, HIGH); delay(1);

  registerWrite(0x3A, 0x5A);
  delay(5);

  registerRead(0x02);
  registerRead(0x03);
  registerRead(0x04);
  registerRead(0x05);
  registerRead(0x06);
  delay(1);

  initRegisters();

  uint8_t prod_id = registerRead(0x00);
  spi_chip_ok = (prod_id == PMW3901_PROD_ID) ? 1 : 0;

  Wire.begin(I2C_SLAVE_ADDRESS);
  Wire.onRequest(requestEvent);
  Wire.onReceive(receiveEvent);
}

void readBurst(motionBurst_t *burst) {
  uint8_t *ptr = (uint8_t *)burst;
  SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE3));
  digitalWrite(PIN_CS, LOW);
  delayMicroseconds(50);

  SPI.transfer(0x16); // Motion_Burst register
  delayMicroseconds(50);

  for (size_t i = 0; i < sizeof(motionBurst_t); i++) {
    ptr[i] = SPI.transfer(0x00);
  }

  delayMicroseconds(10);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
  delayMicroseconds(50);
}

void requestEvent() {
  noInterrupts();
  int16_t  send_x       = accumulated_dx;
  int16_t  send_y       = accumulated_dy;
  uint8_t  send_squal   = latest_squal;
  uint8_t  send_health  = latest_health;
  uint16_t send_shutter = latest_shutter;
  accumulated_dx = 0;
  accumulated_dy = 0;
  interrupts();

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
  while (Wire.available()) Wire.read();
}

void loop() {
  motionBurst_t burst;
  readBurst(&burst);

  uint8_t health = 0;
  if (spi_chip_ok && burst.motion != 0xFF) {
    health |= HEALTH_SPI_OK;
  }
  if (burst.motion & 0x80) {
    health |= HEALTH_MOTION_BIT;
  }
  if (burst.squal >= FLOW_SQUAL_MIN) {
    health |= HEALTH_SQUAL_OK;
  }
  if (burst.shutter > 0 && burst.shutter < 0xFFF0u && burst.rawDataSum > 10) {
    health |= HEALTH_EXPOSURE_OK;
  }

  noInterrupts();
  latest_squal   = burst.squal;
  latest_health  = health;
  latest_shutter = burst.shutter;
  if ((burst.motion & 0x80) && (burst.motion != 0xFF)) {
    if (burst.deltaX != 0 || burst.deltaY != 0) {
      accumulated_dx += burst.deltaX;
      accumulated_dy += burst.deltaY;
    }
  }
  interrupts();

  delay(10);
}
