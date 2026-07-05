/*
 * Motor driver hardware test.
 *
 * After a two-second delay, run the motor at PWM 150 for two seconds,
 * then stop. No serial command is required.
 */

const int enA = 9;
const int in1 = 8;
const int in2 = 7;

void setup() {
  pinMode(enA, OUTPUT);
  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);

  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  analogWrite(enA, 0);

  delay(2000);
  analogWrite(enA, 150);
  delay(2000);
  analogWrite(enA, 0);
}

void loop() {
}
