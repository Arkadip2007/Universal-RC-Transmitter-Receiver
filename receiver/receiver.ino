// ==============================================================================
//                    UNIVERSAL RC RECEIVER FIRMWARE - V5
// ==============================================================================
// Hardware Architecture: Arduino Nano / Uno (ATmega328P)
// Radio: NRF24L01+ 2.4GHz Transceiver (SPI) with AMS1117 3.3V Regulator
// Actuator Outputs: 4x ESC/Servo 50Hz PWM via Servo.h
// Auxiliary Outputs: 3x Digital Channels (CH5=D2, CH6=D4, CH7=D7)
// Features in V5:
//   1. Dual-Switch Momentary CH7 Activation: Pin D7 is HIGH only when BOTH SW1
//      and SW2 are active simultaneously; drops to LOW when either/both released.
//   2. Remote Serial Monitor Toggle: Serial telemetry is muted by default and
//      can be toggled ON/OFF remotely from Transmitter via D5 6-click command.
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
#define PIN_AUX_CH7          7    // Auxiliary Output 3 (Active ONLY when SW1 && SW2 both active)

// ==============================================================================
// 2. TIMING & FAILSAFE CONFIGURATION
// ==============================================================================
#define FAILSAFE_TIMEOUT_MS        1000 // Disconnection threshold to activate failsafe (ms)
#define SERIAL_STREAM_INTERVAL_MS  100  // Throttle serial stream to 10Hz to save CPU cycles

// ==============================================================================
// 3. RADIO PROTOCOL & DATA STRUCTURE
// ==============================================================================
RF24 radio(PIN_RADIO_CE, PIN_RADIO_CSN);
const byte RADIO_PIPE_ADDRESS[6] = "00001";

struct __attribute__((packed)) RadioPacket {
  uint16_t throttle;      // 1000 - 2000 us
  uint16_t yaw;           // 1000 - 2000 us
  uint16_t pitch;         // 1000 - 2000 us
  uint16_t roll;          // 1000 - 2000 us
  bool sw1;               // 0 or 1
  bool sw2;               // 0 or 1
  bool rxSerialActive;    // 0 or 1: controls receiver serial monitor output
};
RadioPacket rxData;

// ESC / Servo Actuators
Servo escThrottle;
Servo escYaw;
Servo escPitch;
Servo escRoll;

// Failsafe & Tracking Variables
unsigned long lastReceiveTime     = 0;
bool inFailsafe                   = false;
bool ch7State                     = false;
bool prevRxSerialState            = false;
unsigned long lastSerialPrintTime = 0;

// ==============================================================================
// 4. FAILSAFE DEFAULT VALUES
// ==============================================================================
void resetToFailsafeDefaults() {
  rxData.throttle       = 1000; // Zero throttle (Motor cutoff)
  rxData.yaw            = 1500; // Center neutral
  rxData.pitch          = 1500; // Center neutral
  rxData.roll           = 1500; // Center neutral
  rxData.sw1            = false;
  rxData.sw2            = false;
  rxData.rxSerialActive = false;
  ch7State              = false;
}

// ==============================================================================
// 5. SETUP ROUTINE
// ==============================================================================
void setup() {
  Serial.begin(115200);
  Serial.println(F("--- Universal RC Receiver V5 Initializing ---"));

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
  Serial.println(F("--- Note: Serial Telemetry stream is MUTED by default. ---"));
  Serial.println(F("--- Click D5 6-times on Transmitter to Toggle Remote Serial. ---"));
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

    // Detect toggle transition of remote serial flag
    if (rxData.rxSerialActive != prevRxSerialState) {
      prevRxSerialState = rxData.rxSerialActive;
      if (rxData.rxSerialActive) {
        Serial.println(F("\n>>> [RCV] TELEMETRY STREAM ENABLED VIA TRANSMITTER (D5 x 6) <<<"));
      } else {
        Serial.println(F("\n>>> [RCV] TELEMETRY STREAM MUTED VIA TRANSMITTER (D5 x 6) <<<"));
      }
    }

    if (inFailsafe) {
      inFailsafe = false;
      if (rxData.rxSerialActive) {
        Serial.println(F("[RCV] Signal Restored: Connected!"));
      }
    }

    // Telemetry output to Serial Monitor - ONLY IF ENABLED BY TRANSMITTER
    if (rxData.rxSerialActive) {
      if (now - lastSerialPrintTime >= SERIAL_STREAM_INTERVAL_MS) {
        lastSerialPrintTime = now;
        Serial.print(F("[RCV] T:")); Serial.print(rxData.throttle);
        Serial.print(F(" | Y:"));   Serial.print(rxData.yaw);
        Serial.print(F(" | P:"));   Serial.print(rxData.pitch);
        Serial.print(F(" | R:"));   Serial.print(rxData.roll);
        Serial.print(F(" | CH5:")); Serial.print(rxData.sw1 ? 1 : 0);
        Serial.print(F(" | CH6:")); Serial.print(rxData.sw2 ? 1 : 0);
        Serial.print(F(" | CH7:")); Serial.println(ch7State ? 1 : 0);
      }
    }
  }

  // Failsafe watchdog timer
  if (now - lastReceiveTime > FAILSAFE_TIMEOUT_MS) {
    if (!inFailsafe) {
      if (rxData.rxSerialActive) {
        Serial.println(F("!!! WARNING: Signal Lost! Failsafe Activated !!!"));
      }
      inFailsafe = true;
    }
    resetToFailsafeDefaults();

    // Turn off all auxiliary outputs in failsafe for safety
    digitalWrite(PIN_AUX_CH5, LOW);
    digitalWrite(PIN_AUX_CH6, LOW);
    digitalWrite(PIN_AUX_CH7, LOW);
    ch7State = false;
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

    // Channel 7 (Pin D7): Active (HIGH) ONLY when BOTH SW1 and SW2 are active simultaneously.
    // If either switch is released or both are released, CH7 immediately drops to 0 (LOW).
    if (rxData.sw1 && rxData.sw2) {
      ch7State = true;
      digitalWrite(PIN_AUX_CH7, HIGH);
    } else {
      ch7State = false;
      digitalWrite(PIN_AUX_CH7, LOW);
    }
  }
}
