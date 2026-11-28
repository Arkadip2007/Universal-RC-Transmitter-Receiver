// ==============================================================================
//                    UNIVERSAL RC RECEIVER FIRMWARE - V2
// ==============================================================================
// Hardware Architecture: Arduino Nano / Uno (ATmega328P)
// Radio: NRF24L01+ 2.4GHz Transceiver (SPI) with AMS1117 3.3V Regulator
// Actuator Outputs: 4x ESC/Servo 50Hz PWM via Servo.h
// Auxiliary Outputs: 3x Digital Channels (CH5, CH6, CH7 Toggle)
// ==============================================================================

#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <Servo.h>

// ==============================================================================
// 1. HARDWARE PIN DEFINITIONS
// ==============================================================================
#define PIN_RADIO_CE         8    // NRF24 Chip Enable
#define PIN_RADIO_CSN        10   // NRF24 Chip Select Not

#define PIN_ESC_THROTTLE     6    // ESC Throttle Signal Pin (PWM)
#define PIN_ESC_YAW          9    // ESC Yaw Signal Pin (PWM)
#define PIN_ESC_PITCH        5    // ESC Pitch Signal Pin (PWM)
#define PIN_ESC_ROLL         3    // ESC Roll Signal Pin (PWM)

#define PIN_AUX_CH5          2    // Auxiliary Output 1 (Controlled by SW1)
#define PIN_AUX_CH6          4    // Auxiliary Output 2 (Controlled by SW2)
#define PIN_AUX_CH7          7    // Auxiliary Output 3 (Toggled by SW1/SW2 2-sec hold)

// ==============================================================================
// 2. TIMING & FAILSAFE CONFIGURATION
// ==============================================================================
#define FAILSAFE_TIMEOUT_MS  1000 // Disconnection threshold to activate failsafe (ms)
#define HOLD_TOGGLE_TIME_MS  2000 // Switch hold duration to toggle CH7 state (ms)

// ==============================================================================
// 3. RADIO PROTOCOL & DATA STRUCTURE
// ==============================================================================
RF24 radio(PIN_RADIO_CE, PIN_RADIO_CSN);
const byte RADIO_PIPE_ADDRESS[6] = "00001";

struct __attribute__((packed)) RadioPacket {
  uint16_t throttle;  // 1000 - 2000 us
  uint16_t yaw;       // 1000 - 2000 us
  uint16_t pitch;     // 1000 - 2000 us
  uint16_t roll;      // 1000 - 2000 us
  bool sw1;           // 0 or 1
  bool sw2;           // 0 or 1
};
RadioPacket rxData;

// ESC / Servo Actuators
Servo escThrottle;
Servo escYaw;
Servo escPitch;
Servo escRoll;

// Failsafe & Switch Tracking Variables
unsigned long lastReceiveTime = 0;
bool inFailsafe               = false;

bool prevSW1                  = false;
bool prevSW2                  = false;
unsigned long sw1PressStart   = 0;
unsigned long sw2PressStart   = 0;
bool sw1HoldTriggered         = false;
bool sw2HoldTriggered         = false;

bool ch7State                 = false;

// ==============================================================================
// 4. FAILSAFE DEFAULT VALUES
// ==============================================================================
void resetToFailsafeDefaults() {
  rxData.throttle = 1000; // Zero throttle (Motor cutoff)
  rxData.yaw      = 1500; // Center neutral
  rxData.pitch    = 1500; // Center neutral
  rxData.roll     = 1500; // Center neutral
  rxData.sw1      = false;
  rxData.sw2      = false;
}

// ==============================================================================
// 5. SETUP ROUTINE
// ==============================================================================
void setup() {
  Serial.begin(115200);
  Serial.println(F("--- Universal RC Receiver V2 Initializing ---"));

  // Attach ESCs with precise 1000us - 2000us limits (Standard 50Hz RC pulse)
  escThrottle.attach(PIN_ESC_THROTTLE, 1000, 2000);
  escYaw.attach(PIN_ESC_YAW,           1000, 2000);
  escPitch.attach(PIN_ESC_PITCH,       1000, 2000);
  escRoll.attach(PIN_ESC_ROLL,         1000, 2000);

  // Initialize motor arming positions
  resetToFailsafeDefaults();
  escThrottle.writeMicroseconds(rxData.throttle);
  escYaw.writeMicroseconds(rxData.yaw);
  escPitch.writeMicroseconds(rxData.pitch);
  escRoll.writeMicroseconds(rxData.roll);

  // Configure Auxiliary Output Pins
  pinMode(PIN_AUX_CH5, OUTPUT);
  pinMode(PIN_AUX_CH6, OUTPUT);
  pinMode(PIN_AUX_CH7, OUTPUT);

  digitalWrite(PIN_AUX_CH5, LOW);
  digitalWrite(PIN_AUX_CH6, LOW);
  digitalWrite(PIN_AUX_CH7, LOW);

  // Initialize NRF24 Radio
  radio.begin();
  radio.openReadingPipe(1, RADIO_PIPE_ADDRESS);
  
  // RF24_PA_HIGH provides optimal range while keeping 3.3V power rail ultra-stable
  radio.setPALevel(RF24_PA_HIGH);
  radio.setDataRate(RF24_250KBPS);
  radio.setAutoAck(true); // Mandatory for hardware acknowledgement
  radio.startListening();

  Serial.println(F("--- Receiver Ready: Listening for Transmitter Packets ---"));
}

// ==============================================================================
// 6. MAIN EXECUTION LOOP
// ==============================================================================
void loop() {
  unsigned long now = millis();

  // Check for newly arrived radio packets
  if (radio.available()) {
    radio.read(&rxData, sizeof(rxData));
    lastReceiveTime = now;

    if (inFailsafe) {
      inFailsafe = false;
      Serial.println(F("[RCV] Signal Restored: Connected!"));
    }

    // Telemetry output to Serial Monitor
    Serial.print(F("[RCV] T:")); Serial.print(rxData.throttle);
    Serial.print(F(" | Y:"));   Serial.print(rxData.yaw);
    Serial.print(F(" | P:"));   Serial.print(rxData.pitch);
    Serial.print(F(" | R:"));   Serial.print(rxData.roll);
    Serial.print(F(" | CH5:")); Serial.print(rxData.sw1);
    Serial.print(F(" | CH6:")); Serial.print(rxData.sw2);
    Serial.print(F(" | CH7:")); Serial.println(ch7State);
  }

  // Failsafe watchdog timer
  if (now - lastReceiveTime > FAILSAFE_TIMEOUT_MS) {
    if (!inFailsafe) {
      Serial.println(F("!!! WARNING: Signal Lost! Failsafe Activated !!!"));
      inFailsafe = true;
    }
    resetToFailsafeDefaults();

    // Turn off auxiliary outputs in failsafe for safety
    digitalWrite(PIN_AUX_CH5, LOW);
    digitalWrite(PIN_AUX_CH6, LOW);
  }

  // Write verified pulse width to ESCs
  escThrottle.writeMicroseconds(rxData.throttle);
  escYaw.writeMicroseconds(rxData.yaw);
  escPitch.writeMicroseconds(rxData.pitch);
  escRoll.writeMicroseconds(rxData.roll);

  // Update auxiliary channels when connection is healthy
  if (!inFailsafe) {
    digitalWrite(PIN_AUX_CH5, rxData.sw1 ? HIGH : LOW);
    digitalWrite(PIN_AUX_CH6, rxData.sw2 ? HIGH : LOW);

    // CH7 2-second hold-to-toggle logic for SW1
    if (rxData.sw1 && !prevSW1) {
      sw1PressStart = now;
      sw1HoldTriggered = false;
    }
    if (rxData.sw1 && !sw1HoldTriggered) {
      if (now - sw1PressStart >= HOLD_TOGGLE_TIME_MS) {
        ch7State = !ch7State;
        digitalWrite(PIN_AUX_CH7, ch7State ? HIGH : LOW);
        sw1HoldTriggered = true;
        Serial.print(F("[RCV] CH7 Toggled via SW1. New State: ")); 
        Serial.println(ch7State);
      }
    }
    prevSW1 = rxData.sw1;

    // CH7 2-second hold-to-toggle logic for SW2
    if (rxData.sw2 && !prevSW2) {
      sw2PressStart = now;
      sw2HoldTriggered = false;
    }
    if (rxData.sw2 && !sw2HoldTriggered) {
      if (now - sw2PressStart >= HOLD_TOGGLE_TIME_MS) {
        ch7State = !ch7State;
        digitalWrite(PIN_AUX_CH7, ch7State ? HIGH : LOW);
        sw2HoldTriggered = true;
        Serial.print(F("[RCV] CH7 Toggled via SW2. New State: ")); 
        Serial.println(ch7State);
      }
    }
    prevSW2 = rxData.sw2;
  }
}
