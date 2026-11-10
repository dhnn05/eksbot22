/*
  Uji terpisah empat servo MG996R untuk ESP32 robot.

  Board target: ESP32 receiver pada robot, Arduino-ESP32 3.x.
  Pin roda dari robot_receiver.ino tidak digunakan di sini.
  Buka Serial Monitor 115200 baud, Newline, lalu kirim:
    G 90  -> gripper
    A 90  -> rotasi arm gripper
    C 90  -> sudut kamera
    D 90  -> pintu
    HELP  -> daftar perintah

  Sebelum dipasang ke mekanisme, lepaskan horn/linkage atau pastikan gerak
  bebas. Batas sudut awal sengaja dibatasi 30..150 derajat. Sesuaikan
  MIN/MAX setelah arah dan rentang aman tiap mekanisme diketahui.

  Catatan daya: jangan memberi daya empat MG996R dari pin 5V/3V3 ESP32.
  Pakai catu servo eksternal yang sesuai, satukan GND catu servo dengan GND
  ESP32, dan sambungkan kabel sinyal ke GPIO yang tercantum di bawah.
*/
#include <Arduino.h>
#include <ESP32Servo.h>

enum ServoId : uint8_t { GRIPPER, ARM_ROTATION, CAMERA_TILT, DOOR, SERVO_COUNT };

// GPIO ini tidak dipakai oleh pin motor pada robot_receiver.ino.
// Pastikan lagi dengan tipe board/wiring robot sebelum menghubungkan servo.
const uint8_t SERVO_PINS[SERVO_COUNT] = {13, 18, 19, 21};
const char* SERVO_NAMES[SERVO_COUNT] = {
  "Gripper", "Arm rotation", "Camera tilt", "Door"
};

// Batas awal konservatif. Kalibrasikan per mekanisme agar tidak menekan stop.
const int SERVO_MIN_DEG[SERVO_COUNT] = {30, 30, 30, 30};
const int SERVO_MAX_DEG[SERVO_COUNT] = {150, 150, 150, 150};
const int SERVO_START_DEG[SERVO_COUNT] = {90, 90, 90, 90};

// Rentang pulsa awal umum; bila servo bergetar atau rentang gerak tidak sesuai,
// sesuaikan berdasarkan spesifikasi servo dan hasil kalibrasi aman.
const int SERVO_MIN_US = 1000;
const int SERVO_MAX_US = 2000;

Servo servos[SERVO_COUNT];
int currentDeg[SERVO_COUNT];
char inputLine[48];
size_t inputLength = 0;
bool inputOverflow = false;

int servoIndex(char code) {
  switch (toupper((unsigned char)code)) {
    case 'G': return GRIPPER;
    case 'A': return ARM_ROTATION;
    case 'C': return CAMERA_TILT;
    case 'D': return DOOR;
    default: return -1;
  }
}

void printHelp() {
  Serial.println("Perintah: G <0..180> | A <0..180> | C <0..180> | D <0..180> | HELP");
  Serial.println("G=gripper, A=rotasi arm, C=tilt kamera, D=pintu. Batas aktual tiap servo 30..150 derajat.");
}

void moveServo(uint8_t id, int requestedDeg) {
  int target = constrain(requestedDeg, SERVO_MIN_DEG[id], SERVO_MAX_DEG[id]);
  servos[id].write(target);
  currentDeg[id] = target;
  Serial.printf("%s: %d derajat%s\n", SERVO_NAMES[id], target,
                target == requestedDeg ? "" : " (dibatasi ke rentang aman)");
}

void handleLine(char* line) {
  while (*line == ' ' || *line == '\t') ++line;
  if (*line == '\0') return;
  if (strcasecmp(line, "HELP") == 0 || strcmp(line, "?") == 0) {
    printHelp();
    return;
  }

  char code = '\0';
  int angle = 0;
  char extra = '\0';
  if (sscanf(line, " %c %d %c", &code, &angle, &extra) != 2) {
    Serial.println("ERR format. Contoh: G 90. Ketik HELP.");
    return;
  }
  int id = servoIndex(code);
  if (id < 0) {
    Serial.println("ERR servo. Gunakan G, A, C, atau D.");
    return;
  }
  if (angle < 0 || angle > 180) {
    Serial.println("ERR sudut harus 0..180 derajat.");
    return;
  }
  moveServo((uint8_t)id, angle);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("Uji empat MG996R - firmware mandiri");
  Serial.println("Pastikan catu servo eksternal dan GND bersama ESP32.");

  // Alokasi timer eksplisit untuk empat kanal servo ESP32.
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    servos[i].setPeriodHertz(50);
    servos[i].attach(SERVO_PINS[i], SERVO_MIN_US, SERVO_MAX_US);
    moveServo(i, SERVO_START_DEG[i]);
    delay(250);  // Gerakkan kanal satu per satu untuk mengurangi lonjakan awal.
  }
  printHelp();
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (inputOverflow) {
        Serial.println("ERR baris terlalu panjang.");
      } else {
        inputLine[inputLength] = '\0';
        handleLine(inputLine);
      }
      inputLength = 0;
      inputOverflow = false;
    } else if (inputLength < sizeof(inputLine) - 1 && !inputOverflow) {
      inputLine[inputLength++] = c;
    } else {
      inputOverflow = true;
    }
  }
}
