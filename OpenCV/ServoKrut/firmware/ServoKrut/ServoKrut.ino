#include <Servo.h>

Servo pan, tilt;
String line;
bool overflow = false;
unsigned long lastByte;

// Разрешаем только целые числа от 0 до 180.
bool validAngle(String s) {
  if (s.length() == 0 || s.length() > 3) return false;
  for (int i = 0; i < s.length(); i++) {
    if (s[i] < '0' || s[i] > '9') return false;
  }
  return s.toInt() <= 180;
}

void execute(String command) {
  command.trim();
  if (command == "PING") {
    Serial.println("I am servokrut");
    return;
  }
  int divider = command.indexOf('|', 6);
  if (!command.startsWith("SERVO|") || divider < 0) {
    Serial.println("ERR");
    return;
  }
  String x = command.substring(6, divider);
  String y = command.substring(divider + 1);
  if (!validAngle(x) || !validAngle(y)) {
    Serial.println("ERR");
    return;
  }
  pan.write(x.toInt());
  tilt.write(y.toInt());
  Serial.println("OK");
}

void setup() {
  Serial.begin(9600);
  line.reserve(32);
  pan.attach(9, 1000, 2000);
  tilt.attach(10, 1000, 2000);
  pan.write(90);
  tilt.write(90);
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    lastByte = millis();
    if (c == ';' || c == '\n' || c == '\r') {
      if (overflow) Serial.println("ERR");
      else if (line.length()) execute(line);
      line = "";
      overflow = false;
    } else if (line.length() < 32) line += c;
    else overflow = true;
  }
  // Поддерживаем также PING без символа конца строки.
  if (line.length() && millis() - lastByte > 250) {
    if (!overflow && line == "PING") execute(line);
    line = "";
    overflow = false;
  }
}
