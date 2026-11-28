#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <Servo.h>

// =====================================================
// NRF24
// =====================================================

RF24 radio(8, 10); // CE, CSN

const byte address[6] = "00001";

// =====================================================
// DATA
// =====================================================

struct Data {

  uint16_t throttle;
  uint16_t yaw;
  uint16_t pitch;
  uint16_t roll;

  bool sw1;
  bool sw2;
};

Data data;

// =====================================================
// ESC
// =====================================================

Servo escThrottle;
Servo escYaw;
Servo escPitch;
Servo escRoll;

// =====================================================
// LED PINS
// =====================================================

#define FRONT_LED 2
#define BACK_LED 4
#define AUX_LED 7

// =====================================================
// LED MODES
// =====================================================

enum LedMode {

  MODE_OFF,

  MODE_FRONT_ON,
  MODE_FRONT_BLINK,

  MODE_ALL_ON,
  MODE_ALL_BLINK,

  MODE_AUX_BLINK,
  MODE_AUX_ON
};

LedMode currentMode = MODE_OFF;

// =====================================================
// FAILSAFE
// =====================================================

unsigned long lastReceiveTime = 0;

// =====================================================
// SWITCH STATE
// =====================================================

bool prevSW1 = false;
bool prevSW2 = false;

unsigned long sw1PressStart = 0;
unsigned long sw2PressStart = 0;

byte sw1Clicks = 0;
byte sw2Clicks = 0;

unsigned long sw1LastRelease = 0;
unsigned long sw2LastRelease = 0;

// =====================================================
// RESET DATA
// =====================================================

void resetData() {

  data.throttle = 1000;

  data.yaw   = 1500;
  data.pitch = 1500;
  data.roll  = 1500;

  data.sw1 = 0;
  data.sw2 = 0;
}

// =====================================================
// CLEAR LEDS
// =====================================================

void clearLEDs() {

  digitalWrite(FRONT_LED, LOW);
  digitalWrite(BACK_LED, LOW);
  digitalWrite(AUX_LED, LOW);
}

// =====================================================
// DRONE STYLE BLINK
// =====================================================

void droneBlink(bool frontEnable, bool backEnable) {

  static unsigned long timer = 0;
  static byte state = 0;

  unsigned long now = millis();

  switch (state) {

    // ================= FRONT FLASH 1 =================

    case 0:

      if (frontEnable)
        digitalWrite(FRONT_LED, HIGH);

      timer = now;
      state = 1;

      break;

    case 1:

      if (now - timer >= 60) {

        if (frontEnable)
          digitalWrite(FRONT_LED, LOW);

        timer = now;
        state = 2;
      }

      break;

    // ================= FRONT FLASH 2 =================

    case 2:

      if (now - timer >= 80) {

        if (frontEnable)
          digitalWrite(FRONT_LED, HIGH);

        timer = now;
        state = 3;
      }

      break;

    case 3:

      if (now - timer >= 60) {

        if (frontEnable)
          digitalWrite(FRONT_LED, LOW);

        timer = now;
        state = 4;
      }

      break;

    // ================= BACK FLASH 1 =================

    case 4:

      if (now - timer >= 120) {

        if (backEnable)
          digitalWrite(BACK_LED, HIGH);

        timer = now;
        state = 5;
      }

      break;

    case 5:

      if (now - timer >= 60) {

        if (backEnable)
          digitalWrite(BACK_LED, LOW);

        timer = now;
        state = 6;
      }

      break;

    // ================= BACK FLASH 2 =================

    case 6:

      if (now - timer >= 80) {

        if (backEnable)
          digitalWrite(BACK_LED, HIGH);

        timer = now;
        state = 7;
      }

      break;

    case 7:

      if (now - timer >= 60) {

        if (backEnable)
          digitalWrite(BACK_LED, LOW);

        timer = now;
        state = 8;
      }

      break;

    // ================= LONG PAUSE =================

    case 8:

      if (now - timer >= 2000) {

        timer = now;
        state = 0;
      }

      break;
  }
}

// =====================================================
// AUX BLINK
// =====================================================

void auxBlink() {

  static unsigned long timer = 0;
  static bool state = false;

  if (millis() - timer >= 250) {

    state = !state;

    digitalWrite(AUX_LED, state);

    timer = millis();
  }
}

// =====================================================
// HANDLE LED MODES
// =====================================================

void updateLEDMode() {

  switch (currentMode) {

    case MODE_OFF:

      clearLEDs();
      break;

    case MODE_FRONT_ON:

      digitalWrite(FRONT_LED, HIGH);
      digitalWrite(BACK_LED, LOW);
      digitalWrite(AUX_LED, LOW);
      break;

    case MODE_FRONT_BLINK:

      digitalWrite(AUX_LED, LOW);

      droneBlink(true, false);
      break;

    case MODE_ALL_ON:

      digitalWrite(FRONT_LED, HIGH);
      digitalWrite(BACK_LED, HIGH);
      digitalWrite(AUX_LED, LOW);
      break;

    case MODE_ALL_BLINK:

      digitalWrite(AUX_LED, LOW);

      droneBlink(true, true);
      break;

    case MODE_AUX_BLINK:

      digitalWrite(FRONT_LED, LOW);
      digitalWrite(BACK_LED, LOW);

      auxBlink();
      break;

    case MODE_AUX_ON:

      digitalWrite(FRONT_LED, LOW);
      digitalWrite(BACK_LED, LOW);

      digitalWrite(AUX_LED, HIGH);
      break;
  }
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  // ================= ESC =================

  escThrottle.attach(6); // THROTTLE
  escYaw.attach(9);      // YAW
  escPitch.attach(5);    // PITCH
  escRoll.attach(3);     // ROLL

  escThrottle.writeMicroseconds(1000);

  escYaw.writeMicroseconds(1500);
  escPitch.writeMicroseconds(1500);
  escRoll.writeMicroseconds(1500);

  // ================= LEDs =================

  pinMode(FRONT_LED, OUTPUT);
  pinMode(BACK_LED, OUTPUT);
  pinMode(AUX_LED, OUTPUT);

  clearLEDs();

  // ================= NRF24 =================

  resetData();

  radio.begin();

  radio.openReadingPipe(0, address);

  radio.setPALevel(RF24_PA_LOW);

  radio.setDataRate(RF24_250KBPS);

  radio.setAutoAck(false);

  radio.startListening();
}

// =====================================================
// LOOP
// =====================================================

void loop() {

  // =================================================
  // RECEIVE
  // =================================================

  if (radio.available()) {

    radio.read(&data, sizeof(data));

    lastReceiveTime = millis();
  }

  // =================================================
  // FAILSAFE
  // =================================================

  if (millis() - lastReceiveTime > 1000) {

    resetData();
  }

  // =================================================
  // ESC OUTPUT
  // =================================================

  escThrottle.writeMicroseconds(data.throttle);

  escYaw.writeMicroseconds(data.yaw);

  escPitch.writeMicroseconds(data.pitch);

  escRoll.writeMicroseconds(data.roll);

  // =================================================
  // SW1 PRESS DETECT
  // =================================================

  if (data.sw1 && !prevSW1) {

    sw1PressStart = millis();
  }

  if (!data.sw1 && prevSW1) {

    unsigned long pressTime = millis() - sw1PressStart;

    // HOLD
    if (pressTime >= 2000) {

      currentMode = MODE_AUX_BLINK;
    }

    // NORMAL CLICK
    else {

      sw1Clicks++;

      sw1LastRelease = millis();
    }
  }

  prevSW1 = data.sw1;

  // =================================================
  // SW2 PRESS DETECT
  // =================================================

  if (data.sw2 && !prevSW2) {

    sw2PressStart = millis();
  }

  if (!data.sw2 && prevSW2) {

    unsigned long pressTime = millis() - sw2PressStart;

    // HOLD
    if (pressTime >= 2000) {

      currentMode = MODE_AUX_ON;
    }

    // NORMAL CLICK
    else {

      sw2Clicks++;

      sw2LastRelease = millis();
    }
  }

  prevSW2 = data.sw2;

  // =================================================
  // APPLY SW1 ACTION
  // =================================================

  if (sw1Clicks > 0 && millis() - sw1LastRelease > 400) {

    if (sw1Clicks == 1) {

      currentMode = MODE_OFF;
    }

    else if (sw1Clicks == 2) {

      currentMode = MODE_FRONT_ON;
    }

    else if (sw1Clicks >= 3) {

      currentMode = MODE_FRONT_BLINK;
    }

    sw1Clicks = 0;
  }

  // =================================================
  // APPLY SW2 ACTION
  // =================================================

  if (sw2Clicks > 0 && millis() - sw2LastRelease > 400) {

    if (sw2Clicks == 1) {

      currentMode = MODE_OFF;
    }

    else if (sw2Clicks == 2) {

      currentMode = MODE_ALL_ON;
    }

    else if (sw2Clicks >= 3) {

      currentMode = MODE_ALL_BLINK;
    }

    sw2Clicks = 0;
  }

  // =================================================
  // UPDATE LEDS
  // =================================================

  updateLEDMode();
}