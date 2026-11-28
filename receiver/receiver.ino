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
// ESC PINS (PWM)
// =====================================================
const int pinThrottle = 6;
const int pinYaw      = 9;
const int pinPitch    = 5;
const int pinRoll     = 3;

// =====================================================
// AUXILIARY CHANNELS (Pure Binary Output)
// =====================================================
// আগে যেগুলো LED পিন ছিল, এখন সেগুলো রিসিভারের চ্যানেল আউটপুট পিন
#define CH5_PIN 2  // SW1 এর ডিরেক্ট বাইনারি আউটপুট
#define CH6_PIN 4  // SW2 এর ডিরেক্ট বাইনারি আউটপুট
#define CH7_PIN 7  // হোল্ড ফাংশন দিয়ে কন্ট্রোল হবে

// =====================================================
// FAILSAFE & STATE
// =====================================================
unsigned long lastReceiveTime = 0;
bool inFailsafe = false;

// হোল্ড ফাংশনের জন্য ভেরিয়েবল
bool prevSW1 = false;
bool prevSW2 = false;

unsigned long sw1PressStart = 0;
unsigned long sw2PressStart = 0;

bool sw1HoldTriggered = false;
bool sw2HoldTriggered = false;

// CH7 এর পার্মানেন্ট অন/অফ স্টেট ধরে রাখার জন্য
bool ch7State = false; 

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
// SETUP
// =====================================================
void setup() {
  Serial.begin(115200); 
  Serial.println(F("--- Drone Receiver V5 (Pure Data Mode) Initialized ---"));
  
  // ================= ESC =================
  pinMode(pinThrottle, OUTPUT);
  pinMode(pinYaw, OUTPUT);
  pinMode(pinPitch, OUTPUT);
  pinMode(pinRoll, OUTPUT);

  // প্রথমবার আর্ম/স্টার্ট করার জন্য প্রাথমিক সিগন্যাল
  analogWrite(pinThrottle, map(1000, 1000, 2000, 13, 26)); 
  analogWrite(pinYaw,      map(1500, 1000, 2000, 13, 26));
  analogWrite(pinPitch,    map(1500, 1000, 2000, 13, 26));
  analogWrite(pinRoll,     map(1500, 1000, 2000, 13, 26));

  // ================= AUX PINS =================
  pinMode(CH5_PIN, OUTPUT);
  pinMode(CH6_PIN, OUTPUT);
  pinMode(CH7_PIN, OUTPUT);

  // শুরুতে সব লো থাকবে
  digitalWrite(CH5_PIN, LOW);
  digitalWrite(CH6_PIN, LOW);
  digitalWrite(CH7_PIN, LOW);

  // ================= NRF24 =================
  resetData();
  radio.begin();
  radio.openReadingPipe(1, address); 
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
    radio.read(&data, sizeof(data));
    lastReceiveTime = millis();

    // সিরিয়াল মনিটরে লাইভ ডাটা প্রিন্ট (ফ্লাইট কন্ট্রোলারের মতো দেখার জন্য)
    Serial.print(F("[RCV] T:")); Serial.print(data.throttle);
    Serial.print(F(" | Y:"));    Serial.print(data.yaw);
    Serial.print(F(" | P:"));    Serial.print(data.pitch);
    Serial.print(F(" | R:"));    Serial.print(data.roll);
    Serial.print(F(" | CH5:"));  Serial.print(data.sw1);
    Serial.print(F(" | CH6:"));  Serial.print(data.sw2);
    Serial.print(F(" | CH7:"));  Serial.println(ch7State);
    
    if (inFailsafe) {
      inFailsafe = false;
      Serial.println(F("[RCV] Signal Restored. Connected!"));
    }
  }

  // =================================================
  // FAILSAFE
  // =================================================
  if (millis() - lastReceiveTime > 1000) {
    resetData(); // ডাটা জিরো করে দেবে, ফলে CH5 ও CH6 অটোমেটিক LOW হয়ে যাবে
    
    if (!inFailsafe) {
      Serial.println(F("!!! WARNING: Failsafe Triggered! Signal Lost !!!"));
    }
    inFailsafe = true;
  }

  // =================================================
  // ESC OUTPUT
  // =================================================
  analogWrite(pinThrottle, map(data.throttle, 1000, 2000, 13, 26));
  analogWrite(pinYaw,      map(data.yaw,      1000, 2000, 13, 26));
  analogWrite(pinPitch,    map(data.pitch,    1000, 2000, 13, 26));
  analogWrite(pinRoll,     map(data.roll,     1000, 2000, 13, 26));

  // ফেইলসেফ মোডে না থাকলে সুইচ ক্যালকুলেশন হবে
  if (!inFailsafe) {
    // =================================================
    // AUXILIARY CHANNELS OUTPUT (Direct Binary Mapping)
    // =================================================
    // সুইচ অন থাকলে হাই, অফ থাকলে ডিরেক্ট লো হবে
    digitalWrite(CH5_PIN, data.sw1 ? HIGH : LOW);
    digitalWrite(CH6_PIN, data.sw2 ? HIGH : LOW);

    // =================================================
    // HOLD FUNCTION (CH7)
    // =================================================
    
    // ----- SW1 Hold Logic -----
    if (data.sw1 && !prevSW1) {
      sw1PressStart = millis();
      sw1HoldTriggered = false;
    }
    
    if (data.sw1 && !sw1HoldTriggered) {
      if (millis() - sw1PressStart >= 2000) {
        ch7State = !ch7State; // স্টেট টগল হবে
        digitalWrite(CH7_PIN, ch7State ? HIGH : LOW); // সিম্পল ডিজিটাল হাই/লো
        sw1HoldTriggered = true; 
        
        Serial.print(F("[RCV] CH7 Toggled by SW1 Hold. New State: "));
        Serial.println(ch7State);
      }
    }
    prevSW1 = data.sw1;

    // ----- SW2 Hold Logic -----
    if (data.sw2 && !prevSW2) {
      sw2PressStart = millis();
      sw2HoldTriggered = false;
    }
    
    if (data.sw2 && !sw2HoldTriggered) {
      if (millis() - sw2PressStart >= 2000) {
        ch7State = !ch7State; // স্টেট টগল হবে
        digitalWrite(CH7_PIN, ch7State ? HIGH : LOW); // সিম্পল ডিজিটাল হাই/লো
        sw2HoldTriggered = true; 
        
        Serial.print(F("[RCV] CH7 Toggled by SW2 Hold. New State: "));
        Serial.println(ch7State);
      }
    }
    prevSW2 = data.sw2;
  }
}
