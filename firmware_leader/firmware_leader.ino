// Прошивка ведущей руки (AS5600 x6 + TCA9548A) для ESP32-WROOM-32 (обычный ESP32).
//
// Основа — firmware/firmware.ino из проекта open-source-leader-arm
// (https://github.com/Matheshwaranpitchai/open-source-leader-arm, лицензия Apache 2.0).
// Изменения в этой копии:
//   * I2C на GPIO26 (SDA) и GPIO27 (SCL) — так подключён мультиплексор на нашей плате
//     (в оригинале GPIO18/19);
//   * проверку каналов можно повторить, отправив в порт букву 's';
//   * при старте плата ждёт открытия порта не дольше 3 с (нужно только платам со встроенным
//     USB, например ESP32-C3; на ESP32-WROOM-32 с CP2102 ожидание проходит сразу).
// Формат данных не изменён: строки диагностики начинаются с '#', затем 100 раз в секунду
// строка из 6 чисел 0–4095 (или -1, если канал не прочитан) через запятую.
//
// Arduino IDE: плата «ESP32 Dev Module», скорость 115200. Драйвер USB: Silicon Labs CP210x.
// Для ESP32-C3 те же выводы нельзя: GPIO18/19 у него заняты USB — поставьте SDA 4, SCL 5,
// плату «ESP32C3 Dev Module» и Tools → USB CDC On Boot → Enabled.

#include <Wire.h>

#define MUX_ADDR     0x70
#define AS5600_ADDR  0x36
#define N_CH         6
#define SDA_PIN      26
#define SCL_PIN      27
#define SAMPLE_HZ    100
#define WAIT_FOR_PORT_MS 3000

#define REG_STATUS    0x0B
#define REG_RAW_ANGLE 0x0C

bool muxSelect(uint8_t ch) {
  if (ch >= 8) return false;
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << ch);
  return Wire.endTransmission() == 0;
}

void muxDisableAll() {
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(0x00);
  Wire.endTransmission();
}

int16_t readRawAngle() {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(REG_RAW_ANGLE);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(AS5600_ADDR, 2) != 2) return -1;
  uint8_t hi = Wire.read(), lo = Wire.read();
  return ((hi << 8) | lo) & 0x0FFF;
}

uint8_t readStatus() {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(REG_STATUS);
  if (Wire.endTransmission(false) != 0) return 0;
  if (Wire.requestFrom(AS5600_ADDR, 1) != 1) return 0;
  return Wire.read();
}

void diagnose() {
  Serial.println("# channel scan");
  for (uint8_t ch = 0; ch < N_CH; ch++) {
    if (!muxSelect(ch)) {
      Serial.printf("# ch%u: mux not responding at 0x%02X\n", ch, MUX_ADDR);
      continue;
    }
    Wire.beginTransmission(AS5600_ADDR);
    if (Wire.endTransmission() != 0) {
      Serial.printf("# ch%u: no device at 0x36 -- check SDn/SCn and power\n", ch);
      continue;
    }
    uint8_t st = readStatus();
    const char *magnet = (st & 0x20) ? "ok"
                       : (st & 0x10) ? "too weak / too far"
                       : (st & 0x08) ? "too strong / too close"
                                     : "not detected";
    Serial.printf("# ch%u: AS5600 found, magnet %s, raw %d\n",
                  ch, magnet, readRawAngle());
  }
  muxDisableAll();
  Serial.println("# scan done");
}

void setup() {
  Serial.begin(115200);
  // Платы со встроенным USB (ESP32-C3) печатают раньше, чем компьютер откроет порт:
  // ждём не дольше 3 с. На ESP32-WROOM-32 с CP2102 ожидание проходит сразу.
  uint32_t start = millis();
  while (!Serial && millis() - start < WAIT_FOR_PORT_MS) {
    delay(10);
  }
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  delay(300);
  diagnose();
}

void loop() {
  // 's' из Serial Monitor — повторить проверку каналов.
  while (Serial.available() > 0) {
    if (Serial.read() == 's') diagnose();
  }

  static uint32_t next = 0;
  const uint32_t period = 1000 / SAMPLE_HZ;
  if (millis() < next) return;
  next = millis() + period;

  int16_t angle[N_CH];
  for (uint8_t ch = 0; ch < N_CH; ch++) {
    angle[ch] = muxSelect(ch) ? readRawAngle() : -1;
  }

  for (uint8_t ch = 0; ch < N_CH; ch++) {
    Serial.print(angle[ch]);
    Serial.print(ch == N_CH - 1 ? '\n' : ',');
  }
}
