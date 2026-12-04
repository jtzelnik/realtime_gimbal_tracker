// laser_esp32: switches the pan/tilt robot's laser on and off for laser_driver (ROS), over the
// ESP32 board's USB cable. The Orin's own header pin couldn't drive the MOSFET's gate; an
// ESP32 output pin can (ros2_ws/README.md, "Laser").
//
// Board: ESP32 DevKit (30 pins, CP2102 USB chip). Flash from the Arduino IDE: open this file,
// board "ESP32 Dev Module", Upload (ros2_ws/README.md, "Laser").
//
// Wiring: D25 (GPIO 25) -> 100 ohm -> IRLB8721 gate; board GND -> breadboard ground. The
// pull-down resistor on the breadboard (gate to ground) keeps the laser off whenever this pin
// isn't driving: while the board boots, while it's being flashed, and when it's unplugged.
//
// Protocol, 115200 baud. The computer sends single characters:
//   '1'  laser on for TIMEOUT_MS; keep sending '1' to keep it on (laser_driver sends one every
//        20 ms while the laser should be on)
//   '0'  laser off now
//   '?'  reply with the current state
// Anything else (Enter from a terminal, line noise) is ignored. This board replies in lines:
//   laser_esp32 ready           it just started (laser off)
//   laser_esp32 on              the laser went on, or the answer to '?'
//   laser_esp32 off             the laser went off on '0', or the answer to '?'
//   laser_esp32 off: timeout    no '1' for TIMEOUT_MS, so it switched off by itself
//
// TIMEOUT_MS is this board's own dead-man: if the computer, laser_driver or the USB cable
// stops, the laser goes off within TIMEOUT_MS whatever the computer is doing.

constexpr int LASER_PIN = 25;                // D25 on the board
constexpr int LED_PIN = 2;                   // D2: the board's blue LED (if it has one) shows
                                             // what the laser pin does, even with no laser
constexpr unsigned long TIMEOUT_MS = 200;

bool laser_on = false;
unsigned long last_on_ms = 0;  // when the last '1' arrived (milliseconds since start)

// Sends one line, but only if it fits into the send buffer right now. Waiting for room would
// stall loop(), and loop() is what turns the laser off at the timeout; a lost status line
// costs nothing.
void report(const char *line) {
  const int needed = strlen(line) + 2;  // println adds "\r\n"
  if (Serial.availableForWrite() >= needed) {
    Serial.println(line);
  }
}

void set_laser(bool on, const char *message) {
  digitalWrite(LASER_PIN, on ? HIGH : LOW);
  digitalWrite(LED_PIN, on ? HIGH : LOW);
  if (on != laser_on) {
    laser_on = on;
    report(message);
  }
}

void setup() {
  // After a reset the pin is an input (the pull-down holds the gate low); as an output it
  // starts LOW. The write makes that explicit.
  pinMode(LASER_PIN, OUTPUT);
  digitalWrite(LASER_PIN, LOW);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  Serial.begin(115200);
  report("laser_esp32 ready");
}

void loop() {
  while (Serial.available() > 0) {
    switch (Serial.read()) {
      case '1':
        last_on_ms = millis();
        set_laser(true, "laser_esp32 on");
        break;
      case '0':
        set_laser(false, "laser_esp32 off");
        break;
      case '?':
        report(laser_on ? "laser_esp32 on" : "laser_esp32 off");
        break;
      default:
        break;
    }
  }
  // Unsigned subtraction stays right when millis() wraps around to 0 (after ~49 days).
  if (laser_on && millis() - last_on_ms > TIMEOUT_MS) {
    set_laser(false, "laser_esp32 off: timeout");
  }
}
