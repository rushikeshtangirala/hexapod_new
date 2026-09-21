/* ===========================================================================
 * hexapod_servo_driver.ino : serial line in, 18 servo pulses out.
 *
 * HARDWARE
 *   Arduino Mega (or Uno) + two PCA9685 16-channel PWM boards on I2C
 *       board A at 0x40 : legs LF, LM, LR   (channels 0..8)
 *       board B at 0x41 : legs RF, RM, RR   (channels 0..8)
 *   Servo power comes from the buck converters, NOT from the Arduino's 5 V
 *   pin. Grounds must be common or the pulses are noise.
 *
 * PROTOCOL
 *   One line, 18 integers in microseconds, in this order:
 *       S,<lf_coxa>,<lf_femur>,<lf_tibia>,<lm_...>, ... ,<rr_tibia>\n
 *   Anything malformed is dropped silently and the last good pose is held.
 *   Nothing is echoed: at 50 Hz an echo just fills the Pi's input buffer.
 *
 * THE WATCHDOG, AND WHY IT HOLDS RATHER THAN RELAXES
 *   If no valid line arrives for WATCHDOG_MS the robot is standing on legs
 *   whose commands have stopped. Cutting the pulses would drop it on its
 *   belly from stance height; holding the last pose keeps it standing until
 *   a human decides. So the watchdog only reports, on the LED, and the pulses
 *   continue. Kill power to stop the robot, not the serial link.
 *
 * FIRST BRING-UP, IN THIS ORDER
 *   1. Upload with SERVO_ENABLE false. Confirm "ready" on the serial monitor.
 *   2. Power ONE leg only. Set SERVO_ENABLE true, upload again.
 *   3. Send a centred line by hand and watch that one leg:
 *        S,1500,1500,1500,1500,...,1500
 *   4. Only then connect the rest.
 * ======================================================================== */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

static const bool SERVO_ENABLE = true;   // false = parse only, no pulses
static const uint8_t  N_JOINTS   = 18;
static const uint16_t SERVO_HZ   = 50;   // analog-safe; digital servos allow more
static const uint16_t US_MIN     = 500;  // hard floor, whatever the Pi sends
static const uint16_t US_MAX     = 2500; // hard ceiling
static const uint32_t WATCHDOG_MS = 500;

Adafruit_PWMServoDriver boardA = Adafruit_PWMServoDriver(0x40);
Adafruit_PWMServoDriver boardB = Adafruit_PWMServoDriver(0x41);

uint16_t pulse[N_JOINTS];        // last good command, microseconds
uint32_t lastGoodMs = 0;
char     line[160];
uint8_t  lineLen = 0;

/* Joint index -> (board, channel). Index order is the same as the Pi's
 * JOINT_ORDER: lf, lm, lr on board A; rf, rm, rr on board B, three channels
 * per leg in coxa, femur, tibia order. Keep this table and servo_bridge.py's
 * JOINT_ORDER in step: they are one decision written in two places, which is
 * exactly the kind of duplication that bites, so change both or neither. */
Adafruit_PWMServoDriver& boardFor(uint8_t i) { return (i < 9) ? boardA : boardB; }
uint8_t channelFor(uint8_t i)                { return (i < 9) ? i : (i - 9); }

void writeAll() {
  if (!SERVO_ENABLE) return;
  for (uint8_t i = 0; i < N_JOINTS; i++) {
    boardFor(i).writeMicroseconds(channelFor(i), pulse[i]);
  }
}

/* Parse "S,1500,...,1520". Returns true only if all 18 values are present
 * and inside the hard limits: a partially applied pose is worse than none,
 * because half the legs move and the robot twists. */
bool parseLine(char* s) {
  if (s[0] != 'S' || s[1] != ',') return false;
  uint16_t tmp[N_JOINTS];
  char* tok = strtok(s + 2, ",");
  for (uint8_t i = 0; i < N_JOINTS; i++) {
    if (!tok) return false;
    long v = atol(tok);
    if (v < US_MIN || v > US_MAX) return false;
    tmp[i] = (uint16_t)v;
    tok = strtok(NULL, ",");
  }
  memcpy(pulse, tmp, sizeof(pulse));
  return true;
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);           // 100 kHz is too slow for 18 channels at 50 Hz

  boardA.begin();  boardA.setPWMFreq(SERVO_HZ);
  boardB.begin();  boardB.setPWMFreq(SERVO_HZ);

  for (uint8_t i = 0; i < N_JOINTS; i++) pulse[i] = 1500;
  writeAll();                       // centred, so nothing jumps on reset
  pinMode(LED_BUILTIN, OUTPUT);
  lastGoodMs = millis();
  Serial.println("ready");
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      line[lineLen] = '\0';
      if (parseLine(line)) {
        writeAll();
        lastGoodMs = millis();
      }
      lineLen = 0;
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = c;
    } else {
      lineLen = 0;                  // overlong garbage, start again
    }
  }

  // LED on = commands are flowing. LED blinking = nothing for WATCHDOG_MS,
  // and the robot is holding its last pose.
  bool stale = (millis() - lastGoodMs) > WATCHDOG_MS;
  digitalWrite(LED_BUILTIN, stale ? ((millis() / 250) % 2) : HIGH);
}
