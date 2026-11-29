#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include "esp32-hal-cpu.h"

#define SENSOR_HALL 32
#define SDA_PIN 21
#define SCL_PIN 19

#define MOTOR_IN1 22
#define MOTOR_IN2 23
#define ENA 25

const float DISTANCIA_ZERO = 5.159f;
const unsigned long INTERVALO_PRINT = 30;

Adafruit_VL53L0X sensor = Adafruit_VL53L0X();

unsigned long ultimoPrint = 0;

void setup() {
    Serial.begin(115200);
    setCpuFrequencyMhz(240);

    analogReadResolution(12);
    analogSetPinAttenuation(SENSOR_HALL, ADC_11db);
    pinMode(SENSOR_HALL, INPUT);

    pinMode(MOTOR_IN1, OUTPUT);
    pinMode(MOTOR_IN2, OUTPUT);
    pinMode(ENA, OUTPUT);

    digitalWrite(MOTOR_IN1, LOW);
    digitalWrite(MOTOR_IN2, LOW);
    analogWrite(ENA, 0);

    Wire.begin(SDA_PIN, SCL_PIN, 400000);
    Wire.setTimeOut(25);

    if (!sensor.begin(0x29, false, &Wire, Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_SPEED)) {
        Serial.println("Erro ao inicializar VL53L0X");
        while (true) delay(1000);
    }

    sensor.setMeasurementTimingBudgetMicroSeconds(30000);
    sensor.setDeviceMode(VL53L0X_DEVICEMODE_CONTINUOUS_RANGING);
    sensor.startMeasurement();

    Serial.println("Calibracao Hall + VL53L0X");
    Serial.println("Tempo_ms,ADC_Hall,Distancia_cm,Altura_cm,PWM");
}

void loop() {
    if (!sensor.isRangeComplete()) {
        delay(1);
        return;
    }

    uint16_t distanciaMM = sensor.readRangeResult();

    if (sensor.readRangeStatus() != 0 || sensor.Status != VL53L0X_ERROR_NONE) {
        return;
    }

    unsigned long agora = millis();

    if (agora - ultimoPrint < INTERVALO_PRINT) return;

    ultimoPrint = agora;

    int adcHall = analogRead(SENSOR_HALL);

    float distanciaCM = distanciaMM / 10.0f;
    float alturaCM = DISTANCIA_ZERO - distanciaCM;

    Serial.printf("%lu,%d,%.3f,%.3f,0\n", agora, adcHall, distanciaCM, alturaCM);
}