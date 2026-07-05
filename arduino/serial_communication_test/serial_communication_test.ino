/*
 * ROS 2 -> Arduino motor PWM control.
 *
 * ROS sends one integer per line:
 *   0     Stop motor
 *   150   Run motor at PWM 150
 *   255   Maximum PWM
 */

const int enA = 9;
const int in1 = 8;
const int in2 = 7;

int motorPwm = 0;

void setup() {
  Serial.begin(9600);
  Serial.setTimeout(100);

  pinMode(enA, OUTPUT);
  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);

  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  analogWrite(enA, 0);

  Serial.println("READY");
}

void loop() {
  if (Serial.available() <= 0) {
    return;
  }

  const int receivedPwm = Serial.parseInt();

  // Remove newline and any remaining characters from this command.
  while (Serial.available() > 0) {
    Serial.read();
  }

  if (receivedPwm < 0 || receivedPwm > 255) {
    Serial.print("ERROR:PWM_OUT_OF_RANGE:");
    Serial.println(receivedPwm);
    return;
  }

  motorPwm = receivedPwm;
  analogWrite(enA, motorPwm);

  Serial.print("ACK:M:");
  Serial.println(motorPwm);
}
