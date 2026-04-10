/*
 * Revere firmware
 * Target: Particle Boron 404X
 */

#include "Particle.h"

#include <cmath>
#include <cstdint>
#include <cstdio>

#include "SdFat.h"
#include "SparkFun_ADXL345.h"

SYSTEM_MODE(AUTOMATIC);

static const char *const SENSOR_ID = "revere_01";
static const unsigned long SAMPLE_INTERVAL_MS = 5000;
static const unsigned long PUBLISH_INTERVAL_MS = 60000;
static const pin_t PIN_VIBRATION = A0;
static const pin_t PIN_CURRENT = A1;
static const pin_t PIN_TEMP = D2;
static const pin_t PIN_SD_CS = D5;
// ADXL345 I2C: SDA=D0, SCL=D1 (Boron default Wire), address 0x53
static const int ACCEL_GRAVITY_OFFSET = 256;
static const size_t ACCEL_SAMPLE_COUNT = 200;
static const unsigned int ACCEL_SAMPLE_SPACING_US = 1250;
// analogRead() on Boron (Device OS 6.x): 12-bit, 0-4095 typical; no analogReadResolution API.
static const int VIBRATION_BASELINE = 2048;
static const size_t VIBRATION_SAMPLE_COUNT = 500;
static const int CURRENT_BASELINE = 2048;
static const size_t CURRENT_SAMPLE_COUNT = 1000;

struct SensorReading {
    float vibrationRms;
    float accelRms;
    float temperatureF;
    bool currentAttached;
    float currentA;
    unsigned long timestampMs;
};

static SensorReading g_lastReading;
static unsigned long g_lastSampleMs = 0;
static unsigned long g_lastPublishMs = 0;

static ADXL345 g_adxl;
static SdFat sdFat;
static bool sdAvailable = false;

static bool temperatureReadingValid(float tempF) {
    return std::isfinite(tempF);
}

static void owDriveLow() {
    pinMode(PIN_TEMP, OUTPUT);
    digitalWrite(PIN_TEMP, LOW);
}

static void owRelease() {
    pinMode(PIN_TEMP, INPUT);
}

static bool owReset() {
    owDriveLow();
    delayMicroseconds(500);
    owRelease();
    delayMicroseconds(70);
    bool present = (digitalRead(PIN_TEMP) == LOW);
    delayMicroseconds(410);
    return present;
}

static void owWriteBit(bool one) {
    if (one) {
        owDriveLow();
        delayMicroseconds(6);
        owRelease();
        delayMicroseconds(64);
    } else {
        owDriveLow();
        delayMicroseconds(60);
        owRelease();
        delayMicroseconds(10);
    }
}

static void owWriteByte(uint8_t v) {
    for (uint8_t i = 0; i < 8; i++) {
        owWriteBit(v & 0x01);
        v >>= 1;
    }
}

static bool owReadBit() {
    owDriveLow();
    delayMicroseconds(3);
    owRelease();
    delayMicroseconds(10);
    bool bitOne = (digitalRead(PIN_TEMP) != LOW);
    delayMicroseconds(53);
    return bitOne;
}

static uint8_t owReadByte() {
    uint8_t v = 0;
    for (uint8_t i = 0; i < 8; i++) {
        if (owReadBit()) {
            v |= static_cast<uint8_t>(1 << i);
        }
    }
    return v;
}

static uint8_t ds18b20_crc8(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0;
    for (uint8_t j = 0; j < len; j++) {
        uint8_t inb = data[j];
        for (uint8_t i = 8; i; i--) {
            uint8_t mix = static_cast<uint8_t>((crc ^ inb) & 0x01);
            crc >>= 1;
            if (mix) {
                crc ^= 0x8C;
            }
            inb >>= 1;
        }
    }
    return crc;
}

// Single DS18B20 on PIN_TEMP (skip ROM). Returns Celsius or NAN on failure.
static float readDs18b20Celsius() {
    if (!owReset()) {
        return NAN;
    }
    owWriteByte(0xCC);
    owWriteByte(0x44);
    delay(750);

    if (!owReset()) {
        return NAN;
    }
    owWriteByte(0xCC);
    owWriteByte(0xBE);

    uint8_t data[9];
    for (uint8_t i = 0; i < 9; i++) {
        data[i] = owReadByte();
    }

    if (ds18b20_crc8(data, 8) != data[8]) {
        return NAN;
    }

    int16_t raw =
        static_cast<int16_t>(data[0] | (static_cast<uint16_t>(data[1]) << 8));
    return static_cast<float>(raw) / 16.0f;
}

float readVibrationRms();
float readAccelRms();
float readTemperatureF();
float readCurrentAmps(bool &attached);
void sampleSensors();
void publishReading();
void logToSd(const SensorReading& reading);
String buildJsonPayload(const SensorReading& reading);

void setup() {
    Serial.begin(115200);

    g_adxl.powerOn();
    g_adxl.set_bw(ADXL345_BW_800);
    g_adxl.setRangeSetting(16);
    g_adxl.setFullResBit(true);

    if (sdFat.begin(PIN_SD_CS)) {
        sdAvailable = true;
    } else {
        sdAvailable = false;
        Serial.println("[sd] init failed - logging disabled");
    }

    g_lastSampleMs = millis();
    g_lastPublishMs = millis();
}

void loop() {
    unsigned long now = millis();

    if (now - g_lastSampleMs >= SAMPLE_INTERVAL_MS) {
        g_lastSampleMs = now;
        sampleSensors();
    }

    if (now - g_lastPublishMs >= PUBLISH_INTERVAL_MS) {
        g_lastPublishMs = now;
        publishReading();
    }
}

float readVibrationRms() {
    uint64_t sumSquares = 0;

    for (size_t i = 0; i < VIBRATION_SAMPLE_COUNT; i++) {
        int raw = analogRead(PIN_VIBRATION);
        int centered = raw - VIBRATION_BASELINE;
        int32_t c32 = static_cast<int32_t>(centered);
        sumSquares += static_cast<uint64_t>(c32 * c32);
    }

    float meanSquares = static_cast<float>(sumSquares) /
                        static_cast<float>(VIBRATION_SAMPLE_COUNT);
    return sqrtf(meanSquares);
}

float readAccelRms() {
    double sumSq = 0.0;

    for (size_t i = 0; i < ACCEL_SAMPLE_COUNT; i++) {
        int x = 0;
        int y = 0;
        int z = 0;
        g_adxl.readAccel(&x, &y, &z);

        double centered = static_cast<double>(z) -
                          static_cast<double>(ACCEL_GRAVITY_OFFSET);
        sumSq += centered * centered;

        if (i + 1 < ACCEL_SAMPLE_COUNT) {
            delayMicroseconds(ACCEL_SAMPLE_SPACING_US);
        }
    }

    return sqrtf(static_cast<float>(sumSq /
                  static_cast<double>(ACCEL_SAMPLE_COUNT)));
}

float readTemperatureF() {
    float celsius = readDs18b20Celsius();
    if (!std::isfinite(celsius)) {
        return NAN;
    }
    float fahrenheit = celsius * 9.0f / 5.0f + 32.0f;
    return std::isfinite(fahrenheit) ? fahrenheit : NAN;
}

float readCurrentAmps(bool &attached) {
    uint64_t sumSquares = 0;

    for (size_t i = 0; i < CURRENT_SAMPLE_COUNT; i++) {
        int raw = analogRead(PIN_CURRENT);
        int centered = raw - CURRENT_BASELINE;
        int32_t c32 = static_cast<int32_t>(centered);
        sumSquares += static_cast<uint64_t>(c32 * c32);
    }

    float meanSquares = static_cast<float>(sumSquares) /
                        static_cast<float>(CURRENT_SAMPLE_COUNT);
    float adcRms = sqrtf(meanSquares);
    float currentAmps = (adcRms / 1241.0f) * 30.0f;

    if (currentAmps < 0.3f) {
        attached = false;
        return 0.0f;
    }

    attached = true;
    return currentAmps;
}

void sampleSensors() {
    g_lastReading.vibrationRms = readVibrationRms();
    g_lastReading.accelRms = readAccelRms();
    g_lastReading.temperatureF = readTemperatureF();
    g_lastReading.currentA = readCurrentAmps(g_lastReading.currentAttached);
    g_lastReading.timestampMs = millis();

    Serial.printlnf("[vibration] rms=%.3f", g_lastReading.vibrationRms);
    Serial.printlnf("[accel] rms=%.3f", g_lastReading.accelRms);

    if (temperatureReadingValid(g_lastReading.temperatureF)) {
        Serial.printlnf("[temperature] temperature_f=%.2f",
                          g_lastReading.temperatureF);
    } else {
        Serial.printlnf("[temperature] temperature_f: null");
    }

    if (g_lastReading.currentAttached) {
        if (temperatureReadingValid(g_lastReading.temperatureF)) {
            Serial.printlnf(
                "[sample] id=%s ts=%lu vib=%.3f accel=%.3f temperature_f=%.2f "
                "current_a=%.3f",
                SENSOR_ID,
                g_lastReading.timestampMs,
                g_lastReading.vibrationRms,
                g_lastReading.accelRms,
                g_lastReading.temperatureF,
                g_lastReading.currentA);
        } else {
            Serial.printlnf(
                "[sample] id=%s ts=%lu vib=%.3f accel=%.3f temperature_f: null "
                "current_a=%.3f",
                SENSOR_ID,
                g_lastReading.timestampMs,
                g_lastReading.vibrationRms,
                g_lastReading.accelRms,
                g_lastReading.currentA);
        }
    } else {
        if (temperatureReadingValid(g_lastReading.temperatureF)) {
            Serial.printlnf(
                "[sample] id=%s ts=%lu vib=%.3f accel=%.3f temperature_f=%.2f "
                "current_a: null",
                SENSOR_ID,
                g_lastReading.timestampMs,
                g_lastReading.vibrationRms,
                g_lastReading.accelRms,
                g_lastReading.temperatureF);
        } else {
            Serial.printlnf(
                "[sample] id=%s ts=%lu vib=%.3f accel=%.3f temperature_f: null "
                "current_a: null",
                SENSOR_ID,
                g_lastReading.timestampMs,
                g_lastReading.vibrationRms,
                g_lastReading.accelRms);
        }
    }

    logToSd(g_lastReading);
}

void logToSd(const SensorReading& reading) {
    if (!sdAvailable) {
        return;
    }

    static const char kCsvPath[] = "readings.csv";

    bool writeHeader = false;
    if (!sdFat.exists(kCsvPath)) {
        writeHeader = true;
    } else {
        File probe = sdFat.open(kCsvPath, O_READ);
        if (!probe) {
            Serial.println("[sd] header check open failed");
            return;
        }
        writeHeader = (probe.fileSize() == 0);
        probe.close();
    }

    File out = sdFat.open(kCsvPath, FILE_WRITE);
    if (!out) {
        Serial.println("[sd] log open failed");
        return;
    }

    if (writeHeader) {
        out.println(
            "timestamp_ms,vibration_rms,accel_rms,temperature_f,current_rms_a");
    }

    char tempField[24];
    if (temperatureReadingValid(reading.temperatureF)) {
        snprintf(tempField, sizeof(tempField), "%.2f", reading.temperatureF);
    } else {
        snprintf(tempField, sizeof(tempField), "null");
    }

    char currField[24];
    if (reading.currentAttached) {
        snprintf(currField, sizeof(currField), "%.6f", reading.currentA);
    } else {
        snprintf(currField, sizeof(currField), "null");
    }

    char line[160];
    snprintf(line, sizeof(line), "%lu,%.6f,%.6f,%s,%s\n",
             reading.timestampMs,
             reading.vibrationRms,
             reading.accelRms,
             tempField,
             currField);

    out.print(line);
    out.close();
}

String buildJsonPayload(const SensorReading& reading) {
    String json = "{";
    json += "\"vibration_rms\":";
    json += String(reading.vibrationRms, 6);
    json += ",\"accel_rms\":";
    json += String(reading.accelRms, 6);
    json += ",\"temperature_f\":";
    if (temperatureReadingValid(reading.temperatureF)) {
        json += String(reading.temperatureF, 2);
    } else {
        json += "null";
    }
    json += ",\"current_a\":";
    if (reading.currentAttached) {
        json += String(reading.currentA, 6);
    } else {
        json += "null";
    }
    json += ",\"sensor_id\":\"";
    json += SENSOR_ID;
    json += "\",\"timestamp_ms\":";
    json += String(reading.timestampMs);
    json += "}";
    return json;
}

void publishReading() {
    if (!Particle.connected()) {
        Serial.println("[publish] skipped (not connected)");
        return;
    }

    String payload = buildJsonPayload(g_lastReading);
    if (!Particle.publish("revere/reading", payload, PRIVATE)) {
        Serial.println("[publish] Particle.publish failed");
    }
}
