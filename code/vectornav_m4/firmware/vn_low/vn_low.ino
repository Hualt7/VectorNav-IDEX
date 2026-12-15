// vn_low.ino : the three low obstacle sensors of VectorNav (HC-SR04) on an Arduino Nano Every.
//
// Fires left, centre, right in turn, each in its own slot, and sends one line per round at 115200 baud:
//   mmL,mmC,mmR     distance in mm. 0 = no echo within about 2 m. -1 = the sensor did not answer (dead wire).
// Lines that start with # are comments: the node on the Jetson skips them.
// Raw mode for the desk test: type r in the Serial Monitor (r again = back). One "# raw" line per sensor.
// Raw mode is slow (a round can take 0.75 s), so the node on the robot then says "no data": desk test only.
// Pins: left TRIG D2 ECHO D3, centre TRIG D4 ECHO D5, right TRIG D6 ECHO D7. 5 V and GND from the Nano.
// Board: Arduino Nano Every (Arduino megaAVR Boards). Nothing on the Jetson ever writes to this port.

const unsigned long SLOT_MS = 30;          // one sensor per slot, a round is 3 slots. 50 if the desk test asks
const unsigned long ECHO_MAX_US = 12000;   // about 2 m. A longer echo is sent as 0 (no echo)
const unsigned long RISE_MAX_US = 3000;    // ECHO goes high after the burst (about 0.5 ms, some newer boards 2 ms). Not high by then = dead wire
const unsigned long RAW_MAX_US = 250000;   // raw mode waits this long for ECHO to go low again

const byte TRIG[3] = {2, 4, 6};
const byte ECHO[3] = {3, 5, 7};
const char NAME[3] = {'L', 'C', 'R'};

const long DEAD = -1;   // ECHO never went high after the pulse
const long BUSY = -2;   // ECHO still high from the last ping, so no new ping. Sent as -1 too

bool raw = false;


void setup() {
  for (byte i = 0; i < 3; i++) {
    pinMode(TRIG[i], OUTPUT);
    digitalWrite(TRIG[i], LOW);
    pinMode(ECHO[i], INPUT_PULLUP);   // a loose ECHO wire then reads high all the time: -1, never a range
  }
  Serial.begin(115200);
  Serial.print(F("# vn_low v3, slot ms "));
  Serial.println(SLOT_MS);
}


// One ping of sensor i. rise: us from the end of the pulse to ECHO high, or DEAD or BUSY.
// high: us that ECHO stayed high, maxUs when it was still high at the time out.
void ping(byte i, unsigned long maxUs, long &rise, unsigned long &high) {
  high = 0;
  if (digitalRead(ECHO[i]) == HIGH) {
    rise = BUSY;
    return;
  }
  digitalWrite(TRIG[i], HIGH);        // 10 us trigger pulse
  delayMicroseconds(10);
  digitalWrite(TRIG[i], LOW);
  unsigned long t0 = micros();
  while (digitalRead(ECHO[i]) == LOW) {
    if (micros() - t0 > RISE_MAX_US) {
      rise = DEAD;
      return;
    }
  }
  unsigned long t1 = micros();
  rise = t1 - t0;
  while (digitalRead(ECHO[i]) == HIGH) {
    if (micros() - t1 >= maxUs) {
      high = maxUs;
      return;
    }
  }
  high = micros() - t1;
}


// Raw mode line, for example "# raw C rise_us 460 high_us 1203 mm 207".
// no_echo: nothing within 2 m, and high_us is then how long ECHO stayed high ("250000+" = longer than 250 ms).
void printRaw(byte i, long rise, unsigned long high, long mm) {
  Serial.print(F("# raw "));
  Serial.print(NAME[i]);
  if (rise == DEAD) {
    Serial.print(F(" dead: ECHO never went high"));
  } else if (rise == BUSY) {
    Serial.print(F(" busy: ECHO still high from the last ping"));
  } else {
    Serial.print(F(" rise_us "));
    Serial.print(rise);
    Serial.print(F(" high_us "));
    Serial.print(high);
    if (high >= RAW_MAX_US) Serial.print(F("+ no_echo"));
    else if (high >= ECHO_MAX_US) Serial.print(F(" no_echo"));
  }
  Serial.print(F(" mm "));
  Serial.println(mm);
}


// Ping sensor i and turn it into the number for the line.
long measure(byte i) {
  long rise;
  unsigned long high;
  ping(i, raw ? RAW_MAX_US : ECHO_MAX_US, rise, high);
  long mm;
  if (rise < 0) mm = -1;
  else if (high >= ECHO_MAX_US) mm = 0;
  else mm = high * 10UL / 58;         // sound needs 58 us per cm, there and back
  if (raw) printRaw(i, rise, high, mm);
  return mm;
}


// r toggles raw mode. Only an r at the start of a typed line counts, so an echo of our own lines never does.
void readKey() {
  static char prev = '\n';
  static unsigned long lastMs = 0;
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    bool lineStart = prev == '\n' || prev == '\r' || millis() - lastMs > 50;
    if ((c == 'r' || c == 'R') && lineStart) {
      raw = !raw;
      if (raw) Serial.println(F("# raw mode on, one line per sensor. r again to stop it"));
      else Serial.println(F("# raw mode off"));
    }
    prev = c;
    lastMs = millis();
  }
}


void loop() {
  long mm[3];
  for (byte i = 0; i < 3; i++) {
    unsigned long t0 = millis();
    mm[i] = measure(i);
    if (i == 2) {                      // the round is complete: send it at once
      Serial.print(mm[0]);
      Serial.print(',');
      Serial.print(mm[1]);
      Serial.print(',');
      Serial.println(mm[2]);
    }
    do {
      readKey();
    } while (millis() - t0 < SLOT_MS); // wait out the slot, so late echoes die away before the next ping
  }
}
