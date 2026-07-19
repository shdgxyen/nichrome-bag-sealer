// ESP32-S3 Pico nichrome wire bag sealer controller.
//
// Hardware:
// - MOS module input: GPIO4
// - Momentary push button: GPIO5 to GND
// - Button uses internal pull-up, so pressed = LOW
//
// Safety behavior:
// - One press triggers one heat pulse only.
// - Holding the button does not retrigger.
// - After heating, cooldown lockout is enforced.
// - If button is held during boot, heating is blocked until release.
// - HARD_MAX_ON_MS is an absolute software cutoff.

const uint8_t PIN_MOS = 4;//mos管连接4号引脚控制加热
const uint8_t PIN_BUTTON = 5;

// Most MOS modules turn on with HIGH input.
// Change to false if your module is active-low.
const bool MOS_ACTIVE_HIGH = true;

// Start conservatively. Increase gradually after real sealing tests.
const uint16_t HEAT_MS = 250;
const uint8_t HEAT_POWER_PERCENT = 35;
const uint16_t COOLDOWN_MS = 4000;
const uint16_t HARD_MAX_ON_MS = 600;

const uint16_t DEBOUNCE_MS = 35;
const uint16_t PWM_PERIOD_MS = 50; // 20 Hz software PWM

enum State {
  READY,
  HEATING,
  COOLDOWN,
  WAIT_RELEASE
};

State state = READY;

bool rawLast = false;
bool buttonStable = false;
bool buttonLastStable = false;
uint32_t rawChangedAt = 0;

uint32_t heatStartAt = 0;
uint32_t cooldownStartAt = 0;

void heaterWrite(bool on) {
  if (MOS_ACTIVE_HIGH) {
    digitalWrite(PIN_MOS, on ? HIGH : LOW);
  } else {
    digitalWrite(PIN_MOS, on ? LOW : HIGH);
  }
}

void heaterOff() {
  heaterWrite(false);
}

void updateButton() {
  bool rawPressed = digitalRead(PIN_BUTTON) == LOW;
  uint32_t now = millis();

  if (rawPressed != rawLast) {
    rawLast = rawPressed;
    rawChangedAt = now;
  }

  if (now - rawChangedAt >= DEBOUNCE_MS) {
    buttonStable = rawLast;
  }
}

void startHeating() {
  heatStartAt = millis();
  state = HEATING;
}

void stopHeatingAndCooldown() {
  heaterOff();
  cooldownStartAt = millis();
  state = COOLDOWN;
}

void setup() {
  pinMode(PIN_MOS, OUTPUT);
  heaterOff();

  pinMode(PIN_BUTTON, INPUT_PULLUP);

  delay(50);
  bool pressedAtBoot = digitalRead(PIN_BUTTON) == LOW;

  rawLast = pressedAtBoot;
  buttonStable = pressedAtBoot;
  buttonLastStable = pressedAtBoot;
  rawChangedAt = millis();

  state = pressedAtBoot ? WAIT_RELEASE : READY;
}

void loop() {
  uint32_t now = millis();

  updateButton();

  bool pressEdge = buttonStable && !buttonLastStable;

  switch (state) {
    case READY:
      heaterOff();

      if (pressEdge) {
        startHeating();
      }
      break;

    case HEATING: {
      uint32_t elapsed = now - heatStartAt;

      if (elapsed >= HEAT_MS || elapsed >= HARD_MAX_ON_MS) {
        stopHeatingAndCooldown();
        break;
      }

      uint16_t onTime = (PWM_PERIOD_MS * HEAT_POWER_PERCENT) / 100;
      uint16_t phase = elapsed % PWM_PERIOD_MS;

      heaterWrite(phase < onTime);
      break;
    }

    case COOLDOWN:
      heaterOff();

      if (now - cooldownStartAt >= COOLDOWN_MS) {
        state = buttonStable ? WAIT_RELEASE : READY;
      }
      break;

    case WAIT_RELEASE:
      heaterOff();

      if (!buttonStable) {
        state = READY;
      }
      break;
  }

  buttonLastStable = buttonStable;
}
