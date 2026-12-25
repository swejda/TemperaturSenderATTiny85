
#include <avr/sleep.h>
#include <avr/wdt.h>
#include <avr/interrupt.h>
#include <TinyWireM.h>

// ----------------------------
// Hardware
// ----------------------------

#define SHT31_ADDR 0x44
#define RF_PIN     1

#define SENSOR_ID  7

#define SEND_INTERVAL 60000UL

// ------------------------------
// Stromsparmodus
// ------------------------------
volatile uint8_t watchdogCounter = 0;

ISR(WDT_vect) {
  watchdogCounter++;
}

void setupWatchdog() {
  cli();

  wdt_reset();
  MCUSR &= ~(1 << WDRF);

  WDTCR = (1 << WDCE) | (1 << WDE);
  WDTCR = (1 << WDIE) | (1 << WDP3) | (1 << WDP0);

  sei();
}

void sleepFor60Seconds() {
  watchdogCounter = 0;

  setupWatchdog();

  set_sleep_mode(SLEEP_MODE_PWR_DOWN);

  while (watchdogCounter < 6) {
    sleep_enable();
    sei();
    sleep_cpu();
    sleep_disable();
  }

  wdt_disable();
}

// ----------------------------
// CRC8
// ----------------------------

uint8_t crc8(uint8_t *data, uint8_t len) {
  uint8_t crc = 0xFF;

  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];

    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x80)
        crc = (crc << 1) ^ 0x31;
      else
        crc <<= 1;
    }
  }

  return crc;
}

// ----------------------------
// SHT31 auslesen
// ----------------------------

uint8_t readSHT31(int16_t &temperature,
                  uint16_t &humidity) {

  TinyWireM.beginTransmission(SHT31_ADDR);
  TinyWireM.write(0x24);
  TinyWireM.write(0x00);

  uint8_t result = TinyWireM.endTransmission();

  if (result != 0)
    return 2;

  delay(30);

  uint8_t status = TinyWireM.requestFrom(SHT31_ADDR, 6);

  if (status != 0)
    return 3;

  if (TinyWireM.available() < 6)
    return 4;

  uint8_t data[6];

  for (uint8_t i = 0; i < 6; i++) {
    if (!TinyWireM.available())
      return 5;

    data[i] = TinyWireM.read();
  }

  if (crc8(data, 2) != data[2])
    return 6;

  if (crc8(data + 3, 2) != data[5])
    return 7;

  uint16_t rawTemp =
    ((uint16_t)data[0] << 8) | data[1];

  uint16_t rawHum =
    ((uint16_t)data[3] << 8) | data[4];

  temperature =
    (int16_t)(-4500L + (17500L * rawTemp) / 65535L);

  humidity =
    (uint16_t)((10000UL * rawHum) / 65535UL);

  return 1;
}

// ----------------------------
// Batteriespannung messen
// ----------------------------

uint16_t readBatteryMillivolts() {

  // Interne 1,1-V-Bandgap-Referenz
  // als ADC-Eingang, VCC als ADC-Referenz

  ADMUX = _BV(MUX3) | _BV(MUX2);

  ADCSRA |= _BV(ADEN);

  delay(2);

  // Erste Messung verwerfen
  ADCSRA |= _BV(ADSC);
  while (ADCSRA & _BV(ADSC));
  (void)ADC;

  // Zweite Messung verwenden
  ADCSRA |= _BV(ADSC);
  while (ADCSRA & _BV(ADSC));

  uint16_t adc = ADC;

  if (adc == 0)
    return 0;

  // Näherungswert für 1,1 V Bandgap
  //return (1125300UL / adc);

  // mit Korrekturfaktor 0,9198 damit die übertragene Batteriespannung mit dem
  // gemessenen Wert übereinstimmt
  return ((1125300UL / adc) * 920UL) / 1000UL;
}

// ----------------------------
// Einzelnes Funkbit senden
// ----------------------------

void sendBit(bool bit) {

  digitalWrite(RF_PIN, HIGH);

  if (bit)
    delayMicroseconds(800);
  else
    delayMicroseconds(400);

  digitalWrite(RF_PIN, LOW);

  delayMicroseconds(400);
}

// ----------------------------
// Ein Byte senden
// MSB zuerst
// ----------------------------

void sendByte(uint8_t value) {

  for (uint8_t i = 0; i < 8; i++) {
    sendBit(value & 0x80);
    value <<= 1;
  }
}

// ----------------------------
// Datenpaket senden
// ----------------------------

void sendPacket(int16_t temp,
                uint16_t hum) {

  uint8_t packet[8];

  packet[0] = SENSOR_ID;

  packet[1] = ((uint16_t)temp >> 8);
  packet[2] = temp & 0xFF;

  packet[3] = hum >> 8;
  packet[4] = hum & 0xFF;

  // Batteriespannung in Millivolt
  uint16_t battery = readBatteryMillivolts();

  packet[5] = battery >> 8;
  packet[6] = battery & 0xFF;

  // CRC über die ersten 7 Bytes
  packet[7] = crc8(packet, 7);

  // Drei Wiederholungen
  for (uint8_t repeat = 0; repeat < 3; repeat++) {

    // Synchronisationssignal
    digitalWrite(RF_PIN, HIGH);
    delayMicroseconds(2000);

    digitalWrite(RF_PIN, LOW);
    delayMicroseconds(4000);

    // Alle acht Datenbytes senden
    for (uint8_t i = 0; i < 8; i++) {
      sendByte(packet[i]);
    }

    digitalWrite(RF_PIN, LOW);
    delay(10);
  }
}

// ----------------------------
// Initialisierung
// ----------------------------

void setup() {

  pinMode(RF_PIN, OUTPUT);
  digitalWrite(RF_PIN, LOW);

  TinyWireM.begin();

  delay(100);
}

// ----------------------------
// Hauptprogramm
// ----------------------------

void loop() {

  int16_t temperature = 0;
  uint16_t humidity = 0;

  uint8_t status = readSHT31(temperature, humidity);

  if (status == 1) {
    sendPacket(temperature, humidity);
  }
  else {
    // Bei Sensorfehler keine falschen
    // Temperatur- und Feuchtigkeitswerte senden.
    // Batteriespannung wird trotzdem übertragen.
    sendPacket(0, 0);
  }

  //delay(SEND_INTERVAL);
  sleepFor60Seconds();
}

// void loop() {
//   float temperature = 0;
//   float humidity = 0;

//   uint8_t status = readSHT31(temperature, humidity);

//   if (status == 1) {
//     sendPacket(temperature, humidity);
//   } else {
//     sendPacket(0, 0);
//   }

//   sleepFor60Seconds();
// }