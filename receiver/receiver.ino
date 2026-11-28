#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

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
const int pinThrottle = 6;
const int pinYaw      = 9;
const int pinPitch    = 5;
const int pinRoll     = 3;

// =====================================================
// LED PINS
// =====================================================
#define FRONT_LED 2
#define BACK_LED 4
#define AUX_LED 7

// =====================================================
// MODES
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

LedMode lightMode = MODE_OFF;
LedMode auxMode   = MODE_OFF;
LedMode prevLightMode = MODE_OFF; // মোড চেঞ্জ ডিটেক্ট করার জন্য

// ব্লিঙ্কিং স্টেট রিসেট করার গ্লোবাল ফ্ল্যাগ
bool resetBlinkStates = false;

// =====================================================
// FAILSAFE
// =====================================================
unsigned long lastReceiveTime = 0;
bool inFailsafe = false;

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
}

// =====================================================
// DRONE STYLE BLINK
// =====================================================
void droneBlink(bool frontEnable, bool backEnable) {
  static unsigned long timer = 0;
  static byte state = 0;

  if (resetBlinkStates) { state = 0; timer = millis(); }

  unsigned long now = millis();

  switch (state) {
    case 0:
      if (frontEnable) digitalWrite(FRONT_LED, HIGH);
      timer = now;
      state = 1;
      break;
    case 1:
      if (now - timer >= 70) {
        if (frontEnable) digitalWrite(FRONT_LED, LOW);
        timer = now;
        state = 2;
      }
      break;
    case 2:
      if (now - timer >= 500) {
        if (frontEnable) digitalWrite(FRONT_LED, HIGH);
        timer = now;
        state = 3;
      }
      break;
    case 3:
      if (now - timer >= 1500) {
        if (frontEnable) digitalWrite(FRONT_LED, LOW);
        timer = now;
        state = 4;
      }
      break;
    case 4:
      if (now - timer >= 60) {
        if (frontEnable) digitalWrite(FRONT_LED, HIGH);
        timer = now;
        state = 5;
      }
      break;
    case 5:
      if (now - timer >= 60) {
        if (frontEnable) digitalWrite(FRONT_LED, LOW);
        timer = now;
        state = 6;
      }
      break;
    case 6:
      if (now - timer >= 80) {
        if (frontEnable) digitalWrite(FRONT_LED, HIGH);
        timer = now;
        state = 7;
      }
      break;
    case 7:
      if (now - timer >= 60) {
        if (frontEnable) digitalWrite(FRONT_LED, LOW);
        timer = now;
        state = 8;
      }
      break;
    case 8:
      if (now - timer >= 100) {
        if (backEnable) digitalWrite(BACK_LED, HIGH);
        timer = now;
        state = 9;
      }
      break;
    case 9:
      if (now - timer >= 60) {
        if (backEnable) digitalWrite(BACK_LED, LOW);
        timer = now;
        state = 10;
      }
      break;
    case 10:
      if (now - timer >= 80) {
        if (backEnable) digitalWrite(BACK_LED, HIGH);
        timer = now;
        state = 11;
      }
      break;
    case 11:
      if (now - timer >= 60) {
        if (backEnable) digitalWrite(BACK_LED, LOW);
        timer = now;
        state = 0;
      }
      break;
  }
}

// =====================================================
// FRONT BLINK ONLY
// =====================================================
void frontBlinkOnly() {
  static unsigned long timer = 0;
  static byte state = 0;

  if (resetBlinkStates) { state = 0; timer = millis(); }

  unsigned long now = millis();

  switch (state) {
    case 0:
      digitalWrite(FRONT_LED, HIGH);
      timer = now;
      state = 1;
      break;
    case 1:
      if (now - timer >= 60) {
        digitalWrite(FRONT_LED, LOW);
        timer = now;
        state = 2;
      }
      break;
    case 2:
      if (now - timer >= 80) {
        digitalWrite(FRONT_LED, HIGH);
        timer = now;
        state = 3;
      }
      break;
    case 3:
      if (now - timer >= 60) {
        digitalWrite(FRONT_LED, LOW);
        timer = now;
        state = 4;
      }
      break;
    case 4:
      if (now - timer >= 500) {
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

  if (resetBlinkStates) { state = false; timer = millis(); }

  if (millis() - timer >= 250) {
    state = !state;
    digitalWrite(AUX_LED, state);
    timer = millis();
  }
}

// =====================================================
// HANDLE MODES
// =====================================================
void updateLEDMode() {
  // যদি লাইট মোড চেঞ্জ হয়, ব্লিঙ্কার ফাংশনগুলোর স্টেট রিসেট ফ্ল্যাগ ট্রু হবে
  if (lightMode != prevLightMode) {
    resetBlinkStates = true;
    prevLightMode = lightMode;
  } else {
    resetBlinkStates = false;
  }

  // =================================================
  // LIGHT MODES
  // =================================================
  switch (lightMode) {
    case MODE_OFF:
      digitalWrite(FRONT_LED, LOW);
      digitalWrite(BACK_LED, LOW);
      break;
    case MODE_FRONT_ON:
      digitalWrite(FRONT_LED, HIGH);
      digitalWrite(BACK_LED, LOW);
      break;
    case MODE_FRONT_BLINK:
      frontBlinkOnly();
      break;
    case MODE_ALL_ON:
      digitalWrite(FRONT_LED, HIGH);
      digitalWrite(BACK_LED, HIGH);
      break;
    case MODE_ALL_BLINK:
      droneBlink(true, true);
      break;
  }

  // =================================================
  // AUX MODES
  // =================================================
  switch (auxMode) {
    case MODE_OFF:
      digitalWrite(AUX_LED, LOW);
      break;
    case MODE_AUX_BLINK:
      auxBlink();
      break;
    case MODE_AUX_ON:
      digitalWrite(AUX_LED, HIGH);
      break;
  }
}

// =====================================================
// SETUP
// =====================================================
void setup() {
  Serial.begin(115200); 
  Serial.println(F("--- Drone Receiver Initialized ---"));
  // ================= ESC =================
  pinMode(pinThrottle, OUTPUT);
  pinMode(pinYaw, OUTPUT);
  pinMode(pinPitch, OUTPUT);
  pinMode(pinRoll, OUTPUT);

  // প্রথমবার আর্ম/স্টার্ট করার জন্য প্রাথমিক সিগন্যাল (0-255 স্কেলে)
  analogWrite(pinThrottle, map(1000, 1000, 2000, 13, 26)); 
  analogWrite(pinYaw,      map(1500, 1000, 2000, 13, 26));
  analogWrite(pinPitch,    map(1500, 1000, 2000, 13, 26));
  analogWrite(pinRoll,     map(1500, 1000, 2000, 13, 26));

  // ================= LEDs =================
  pinMode(FRONT_LED, OUTPUT);
  pinMode(BACK_LED, OUTPUT);
  pinMode(AUX_LED, OUTPUT);

  clearLEDs();
  digitalWrite(AUX_LED, LOW);

  // ================= NRF24 =================
  resetData();
  radio.begin();
  radio.openReadingPipe(1, address); // পাইপ ১ এ চেঞ্জ করা হলো (সেফটি)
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
  // RECEIVE & SERIAL PRINT
  // =================================================
  if (radio.available()) {
    // একবারে সম্পূর্ণ ডাটা স্ট্রাকচার রিড করা হলো
    radio.read(&data, sizeof(data));
    lastReceiveTime = millis();

    // সিরিয়াল মনিটরে লাইভ ডাটা প্রিন্ট (১১৫২০০ বাউড রেটে ফাস্ট কাজ করবে)
    Serial.print(F("[RCV] T: "));   Serial.print(data.throttle);
    Serial.print(F(" | Y: "));     Serial.print(data.yaw);
    Serial.print(F(" | P: "));     Serial.print(data.pitch);
    Serial.print(F(" | R: "));     Serial.print(data.roll);
    Serial.print(F(" | SW1: "));   Serial.print(data.sw1);
    Serial.print(F(" | SW2: "));   Serial.println(data.sw2);
    
    // ফেইলসেফ থেকে বের হলে লাইট মোড রিসেট করা
    if (inFailsafe) {
      inFailsafe = false;
      lightMode = MODE_OFF;
      auxMode = MODE_OFF;
      Serial.println(F("[RCV] Signal Restored. Connected!"));
    }
  }

  // =================================================
  // FAILSAFE
  // =================================================
  if (millis() - lastReceiveTime > 1000) {
    resetData();
    
    // ফেইলসেফ মোডে প্রথমবার ঢুকলে সিরিয়ালে ১ বার অ্যালার্ট দেবে
    if (!inFailsafe) {
      Serial.println(F("!!! WARNING: Failsafe Triggered! Signal Lost !!!"));
    }
    
    inFailsafe = true;
    lightMode = MODE_ALL_BLINK;
    auxMode = MODE_AUX_BLINK;
  }

  // =================================================
  // ESC OUTPUT
  // =================================================
  analogWrite(pinThrottle, map(data.throttle, 1000, 2000, 13, 26));
  analogWrite(pinYaw,      map(data.yaw,      1000, 2000, 13, 26));
  analogWrite(pinPitch,    map(data.pitch,    1000, 2000, 13, 26));
  analogWrite(pinRoll,     map(data.roll,     1000, 2000, 13, 26));

  // ফেইলসেফ মোডে থাকলে সুইচের ক্যালকুলেশন বাইপাস করা হবে
  if (!inFailsafe) {
    // =================================================
    // SW1 PRESS DETECT
    // =================================================
    if (data.sw1 && !prevSW1) {
      sw1PressStart = millis();
    }

    if (!data.sw1 && prevSW1) {
      unsigned long pressTime = millis() - sw1PressStart;
      if (pressTime >= 2000) {
        if (auxMode == MODE_AUX_BLINK) auxMode = MODE_OFF;
        else auxMode = MODE_AUX_BLINK;
      } else {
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
      if (pressTime >= 2000) {
        if (auxMode == MODE_AUX_ON) auxMode = MODE_OFF;
        else auxMode = MODE_AUX_ON;
      } else {
        sw2Clicks++;
        sw2LastRelease = millis();
      }
    }
    prevSW2 = data.sw2;

    // =================================================
    // APPLY SW1 ACTION
    // =================================================
    if (sw1Clicks > 0 && millis() - sw1LastRelease > 400) {
      if (sw1Clicks == 1)       lightMode = MODE_OFF;
      else if (sw1Clicks == 2)  lightMode = MODE_FRONT_ON;
      else if (sw1Clicks >= 3)  lightMode = MODE_FRONT_BLINK;
      sw1Clicks = 0;
    }

    // =================================================
    // APPLY SW2 ACTION
    // =================================================
    if (sw2Clicks > 0 && millis() - sw2LastRelease > 400) {
      if (sw2Clicks == 1)       lightMode = MODE_OFF;
      else if (sw2Clicks == 2)  lightMode = MODE_ALL_ON;
      else if (sw2Clicks >= 3)  lightMode = MODE_ALL_BLINK;
      sw2Clicks = 0;
    }
  }

  // =================================================
  // UPDATE LEDS
  // =================================================
  updateLEDMode();
}
