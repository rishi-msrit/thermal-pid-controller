/**
 * @file    thermal_pid_controller.ino
 * @brief   Closed-loop temperature controller using PID and PWM-driven heater
 *
 * Hardware:
 *   - Arduino Uno (ATmega328P)
 *   - LM35 temperature sensor on analog pin A0
 *   - N-channel MOSFET (e.g. IRLZ44N) driving heater element on PWM pin 3
 *   - 5V regulated supply; LM35 Vout = 10 mV/°C
 *
 * PID tuning (empirically determined):
 *   Kp = 0.8  — proportional gain
 *   Ki = 0.20 — integral gain
 *   Kd = 0.001— derivative gain
 *
 * Serial output (9600 baud): "setpoint,actual_temp" CSV — paste into
 * Serial Plotter or Python for transient response analysis.
 */

const int SENSOR_PIN  = A0;   // LM35 analog input
const int HEATER_PIN  = 3;    // PWM output to MOSFET gate

// ── PID Gains ─────────────────────────────────────────────────────────────
double Kp = 0.8;
double Ki = 0.20;
double Kd = 0.001;

// ── Setpoint (°C) ─────────────────────────────────────────────────────────
double setpoint = 75.0;

// ── Controller state ──────────────────────────────────────────────────────
double last_time  = 0;
double integral   = 0;
double prev_error = 0;
double output     = 0;

// ── Sampling interval ─────────────────────────────────────────────────────
const unsigned long SAMPLE_MS = 300;  // 300 ms control loop period

void setup() {
  Serial.begin(9600);
  pinMode(HEATER_PIN, OUTPUT);
  analogWrite(HEATER_PIN, 0);   // heater off at startup
  last_time = millis();

  // Emit 5 s of baseline data so the Serial Plotter starts cleanly
  for (int i = 0; i < 17; i++) {
    Serial.print(setpoint);
    Serial.print(",");
    Serial.println(readTemperature());
    delay(300);
  }
}

void loop() {
  double now  = millis();
  double dt   = (now - last_time) / 1000.0;   // seconds
  last_time   = now;

  double actual = readTemperature();           // °C
  double error  = setpoint - actual;

  output = computePID(error, dt);
  output = constrain(output, 0, 255);         // clamp to valid PWM range

  analogWrite(HEATER_PIN, (int)output);

  // CSV: setpoint,actual — compatible with Arduino Serial Plotter
  Serial.print(setpoint);
  Serial.print(",");
  Serial.println(actual, 2);

  delay(SAMPLE_MS);
}

/**
 * @brief  Read LM35 temperature in degrees Celsius.
 *         LM35: 10 mV/°C, linear from 2°C–150°C.
 *         With 5 V Vref: temp_C = ADC_count × (500.0 / 1023)
 */
double readTemperature() {
  int raw = analogRead(SENSOR_PIN);
  return raw * (500.0 / 1023.0);   // °C (correct LM35 conversion)
}

/**
 * @brief  Discrete-time PID with anti-windup integral clamp.
 * @param  error  Current error (setpoint - measurement) in °C
 * @param  dt     Elapsed time since last call in seconds
 * @return Control output (0–255 PWM counts)
 */
double computePID(double error, double dt) {
  double proportional = Kp * error;

  integral += Ki * error * dt;
  integral  = constrain(integral, -100, 100);   // integral anti-windup

  double derivative = (dt > 0) ? Kd * (error - prev_error) / dt : 0;
  prev_error = error;

  return proportional + integral + derivative;
}
