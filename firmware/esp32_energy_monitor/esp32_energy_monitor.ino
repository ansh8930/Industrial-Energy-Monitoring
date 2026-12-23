#include <Arduino.h>
#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

// ESP32-S3 Modbus RTU master demonstration.
// Requires an external 3.3V-compatible RS-485 transceiver and
// a meter configured for slave address 1, 9600 baud, 8N1.
// The illustrative register map below must be adapted to the actual meter.

constexpr int RS485_RX_PIN = 18;
constexpr int RS485_TX_PIN = 17;
constexpr int RS485_DE_RE_PIN = 16; // DE and /RE connected together
constexpr uint32_t MODBUS_BAUD = 9600;
constexpr uint8_t SLAVE_ID = 1;
constexpr uint16_t START_REGISTER = 0;
constexpr uint16_t REGISTER_COUNT = 4;
constexpr uint32_t POLL_INTERVAL_MS = 1000;
constexpr uint32_t RESPONSE_TIMEOUT_MS = 300;

HardwareSerial meterSerial(1);

struct MeterReading {
  float voltage;
  float current;
  float power;
  float energy;
  uint32_t timestampMs;
};

QueueHandle_t readingQueue = nullptr;

uint16_t modbusCRC(const uint8_t *data, size_t length) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < length; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 1) ? uint16_t((crc >> 1) ^ 0xA001) : uint16_t(crc >> 1);
    }
  }
  return crc;
}

void appendCRC(uint8_t *frame, size_t dataLength) {
  const uint16_t crc = modbusCRC(frame, dataLength);
  frame[dataLength] = uint8_t(crc & 0xFF);
  frame[dataLength + 1] = uint8_t(crc >> 8);
}

uint16_t readU16(const uint8_t *data) {
  return (uint16_t(data[0]) << 8) | uint16_t(data[1]);
}

bool readMeter(MeterReading &reading) {
  // Function 03: Read four holding registers beginning at address zero.
  uint8_t request[8] = {
    SLAVE_ID, 0x03,
    uint8_t(START_REGISTER >> 8), uint8_t(START_REGISTER & 0xFF),
    uint8_t(REGISTER_COUNT >> 8), uint8_t(REGISTER_COUNT & 0xFF),
    0, 0
  };
  appendCRC(request, 6);

  // Discard bytes left over from any previous incomplete transaction.
  while (meterSerial.available() > 0) meterSerial.read();

  digitalWrite(RS485_DE_RE_PIN, HIGH); // transmit mode
  delayMicroseconds(100);
  meterSerial.write(request, sizeof(request));
  meterSerial.flush(); // wait until UART TX is complete
  delayMicroseconds(100);
  digitalWrite(RS485_DE_RE_PIN, LOW);  // receive mode

  // Expected normal response: address + function + byte count + 8 data + CRC.
  // An exception response is 5 bytes and will be rejected below.
  uint8_t response[13] = {0};
  size_t received = 0;
  const uint32_t start = millis();
  while (received < sizeof(response) &&
         (uint32_t)(millis() - start) < RESPONSE_TIMEOUT_MS) {
    if (meterSerial.available() > 0) {
      int value = meterSerial.read();
      if (value >= 0) response[received++] = uint8_t(value);
    } else {
      vTaskDelay(pdMS_TO_TICKS(1));
    }
  }

  if (received != sizeof(response)) {
    Serial.printf("Modbus timeout/length error: %u bytes\n", (unsigned)received);
    return false;
  }
  if (response[0] != SLAVE_ID || response[1] != 0x03 || response[2] != 8) {
    Serial.println("Modbus address/function/byte-count error");
    return false;
  }
  const uint16_t receivedCRC = uint16_t(response[11]) | (uint16_t(response[12]) << 8);
  if (receivedCRC != modbusCRC(response, 11)) {
    Serial.println("Modbus CRC mismatch; frame discarded");
    return false;
  }

  // EXAMPLE ONLY: four 16-bit holding registers and scaling factors.
  // Actual meter registers, byte order, data types and scaling vary by model.
  reading.voltage = readU16(&response[3]) / 10.0f;
  reading.current = readU16(&response[5]) / 100.0f;
  reading.power = readU16(&response[7]) * 10.0f;
  reading.energy = readU16(&response[9]) / 100.0f;
  reading.timestampMs = millis();
  return true;
}

void acquisitionTask(void *parameter) {
  (void)parameter;
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    MeterReading reading{};
    if (readMeter(reading)) {
      // Queue length 1: keep only the most recent valid sample.
      xQueueOverwrite(readingQueue, &reading);
    }
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(POLL_INTERVAL_MS));
  }
}

void processingTask(void *parameter) {
  (void)parameter;
  MeterReading reading{};
  for (;;) {
    if (xQueueReceive(readingQueue, &reading, portMAX_DELAY) == pdTRUE) {
      Serial.printf("t=%lu ms | Voltage=%.2f V | Current=%.2f A | Power=%.2f W | Energy=%.2f kWh\n",
                    (unsigned long)reading.timestampMs,
                    reading.voltage, reading.current, reading.power, reading.energy);
      if (reading.voltage < 200.0f || reading.voltage > 250.0f) {
        Serial.println("WARNING: Voltage outside example monitoring range");
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("ESP32-S3 Industrial Energy Monitor - Modbus RTU Master");

  pinMode(RS485_DE_RE_PIN, OUTPUT);
  digitalWrite(RS485_DE_RE_PIN, LOW);
  meterSerial.begin(MODBUS_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);

  readingQueue = xQueueCreate(1, sizeof(MeterReading));
  if (readingQueue == nullptr) {
    Serial.println("ERROR: Failed to create FreeRTOS queue");
    return;
  }

  BaseType_t a = xTaskCreate(acquisitionTask, "Acquisition", 4096, nullptr, 2, nullptr);
  BaseType_t p = xTaskCreate(processingTask, "Processing", 4096, nullptr, 1, nullptr);
  if (a != pdPASS || p != pdPASS) {
    Serial.println("ERROR: Failed to create FreeRTOS tasks");
  }
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}
