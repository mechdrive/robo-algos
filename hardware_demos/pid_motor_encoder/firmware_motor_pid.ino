// ESP32 / Arduino sketch for quadrature encoder PID motor speed control.
#include "motor_pid.hpp"

constexpr int PIN_ENC_A = 34;
constexpr int PIN_ENC_B = 35;
constexpr int PIN_PWM = 25;
constexpr int PIN_DIR1 = 26;
constexpr int PIN_DIR2 = 27;

volatile long encoder_ticks = 0;
rfs::hardware::MotorSpeedController motor_ctrl(360, 12.0, 25.0, 0.5, 0.02, 255.0);
unsigned long last_ms = 0;

void IRAM_ATTR on_encoder_a() {
    if (digitalRead(PIN_ENC_B) == HIGH) {
        encoder_ticks++;
    } else {
        encoder_ticks--;
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(PIN_ENC_A, INPUT_PULLUP);
    pinMode(PIN_ENC_B, INPUT_PULLUP);
    pinMode(PIN_PWM, OUTPUT);
    pinMode(PIN_DIR1, OUTPUT);
    pinMode(PIN_DIR2, OUTPUT);
    digitalWrite(PIN_DIR1, HIGH);
    digitalWrite(PIN_DIR2, LOW);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), on_encoder_a, RISING);
    last_ms = millis();
}

void loop() {
    const unsigned long now = millis();
    if (now - last_ms < 20) return;
    last_ms = now;

    noInterrupts();
    const long ticks = encoder_ticks;
    encoder_ticks = 0;
    interrupts();

    const double target_rad_s = 10.0;
    const double pwm = motor_ctrl.step(target_rad_s, ticks, 0.02);
    analogWrite(PIN_PWM, static_cast<int>(pwm));
    Serial.println(motor_ctrl.last_speed_rad_s(), 3);
}
