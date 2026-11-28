// ==============================================================================
//                    UNIVERSAL RC TRANSMITTER FIRMWARE - V7
// ==============================================================================
// Features in V7:
//   1. 4-Submenu Radio Configuration System:
//      - Submenu 0: "LUC0" (Live Connection Signal Quality Meter with dynamic || bars)
//      - Submenu 1: "rAn9" (Range Presets 1 to 4 with Master-Slave binding & Custom fallback)
//      - Submenu 2: "5PE0" (RF Data Rate: 1=250Kbps, 2=1Mbps, 3=2Mbps)
//      - Submenu 3: "Pour" (RF Output Power: 1=PA_1, 2=PA_2, 3=PA_3, 4=PA_4)
//   2. Bidirectional Preset Binding ("Master-Slave with Custom Fallback"):
//      - Range 1: Speed 3 (2M),   Power 1 (PA_1 / MIN)
//      - Range 2: Speed 2 (1M),   Power 2 (PA_2 / LOW)
//      - Range 3: Speed 1 (250k), Power 3 (PA_3 / HIGH)
//      - Range 4: Speed 1 (250k), Power 4 (PA_4 / MAX)
//      - If Speed or Power is tuned independently to a non-preset combo, Range shows "rn_C"
//   3. Direct Receiver Remote Configuration Sync & EEPROM Handshake:
//      - When changing Range, Speed, or Power, Transmitter sends the new settings
//        to Receiver at the CURRENT operating speed first.
//      - Receiver receives the packet, writes to its EEPROM, ACKs, and switches speed.
//      - Transmitter then writes to its EEPROM and switches speed. Both are always in sync!
//   4. Retains all V6 Sound & Navigation optimizations:
//      - Sound 7 set to 85ms crisp tone with zero-latency trigger after button evaluation
//      - D4 double/triple-click channel navigation in Curves and Deadzone menus
//      - Remote Receiver Serial Stream Toggle (D5 6-clicks)
//      - Dual auxiliary switch CH7 activation (SW1 + SW2 held together)
// ==============================================================================
// Hardware Architecture: Arduino Nano / Uno (ATmega328P)
// Display: TM1637 4-Digit 7-Segment Display Module
// Radio: NRF24L01+ 2.4GHz Transceiver (SPI) with Auto-Ack
// Audio: Passive / Active Buzzer with User-Calibrated Resonant Melodies
// Features: Real-time Signal Quality Monitor (0-99%), Throttle Lockout Safety,
//           Segment Blinking, Throttle Scroller, Dedicated Factory Reset Engine.
// ==============================================================================

#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <TM1637Display.h>
#include <EEPROM.h>

// ==============================================================================
// 1. HARDWARE PIN DEFINITIONS
// ==============================================================================
#define PIN_DISPLAY_CLK     6       // TM1637 Display Clock line
#define PIN_DISPLAY_DIO     7       // TM1637 Display Data line
#define PIN_BTN_D4          4       // D4 Pushbutton: Menu navigation & edit mode
#define PIN_BTN_D5          5       // D5 Pushbutton: Universal Home, channel select, brightness
#define PIN_SWITCH_1        2       // SW1: Auxiliary 2-Position Toggle Switch
#define PIN_SWITCH_2        3       // SW2: Auxiliary 2-Position Toggle Switch
#define PIN_BUZZER          8       // Buzzer output pin (Tone generation)

#define PIN_ANALOG_THROTTLE A3      // Throttle Stick Potentiometer (Self-centering)
#define PIN_ANALOG_YAW      A2      // Yaw Stick Potentiometer (Self-centering)
#define PIN_ANALOG_PITCH    A1      // Pitch Stick Potentiometer (Self-centering)
#define PIN_ANALOG_ROLL     A0      // Roll Stick Potentiometer (Self-centering)

#define PIN_RADIO_CE        9       // NRF24 Chip Enable
#define PIN_RADIO_CSN       10      // NRF24 Chip Select Not

// ==============================================================================
// 2. TIMING & BUTTON CONFIGURATION
// ==============================================================================
#define BTN_HOLD_TIME_MS            650    // Time required for Back Hold action (ms)
#define BTN_MULTI_CLICK_WINDOW_MS   350    // Window to detect Double / Triple Clicks (ms)

#define MENU_LOST_ALERT_CYCLES      5      // Number of times L05t blinks when signal lost in menus
#define MENU_LOST_ALERT_CYCLE_MS    500    // Duration per blink cycle (250ms ON / 250ms OFF)
#define STICK_IDLE_TIMEOUT_MS       15000  // 15-Second inactivity timeout to restore Lost / Search display (ms)

#define STICK_SCROLL_INTERVAL_MS    220    // Auto-scroll rate when throttle is pushed up/down (ms)
#define STICK_WAKEUP_THRESHOLD      60     // ADC deflection from center (512) to register wake-up
#define VALUE_BLINK_INTERVAL_MS     400    // Blinking period for active editing digits (ms)
#define SERIAL_PRINT_INTERVAL_MS    100    // Telemetry output rate (ms)
#define LQI_SAMPLE_WINDOW           30     // Number of packet transmissions per Signal Quality calculation

// Factory Default System Values
#define DEFAULT_DEADZONE            25     // Factory default deadzone for all channels
#define DEFAULT_CURVE               4      // Factory default curve (Linear 1:1)
#define DEFAULT_PA_LEVEL            4      // Factory default RF power (4: MAX / PA_4)
#define DEFAULT_SPEED_LEVEL         1      // Factory default RF speed (1: 250Kbps / 5P_1)
#define DEFAULT_BRIGHTNESS          3      // Factory default display brightness (Medium)

// ==============================================================================
// 3. UI DISPLAY STRINGS CONFIGURATION
// ==============================================================================
const char STR_BOOT_LOGO[]       = "0__0"; // Splash screen displayed on power on
const char STR_STATUS_SEARCH[]   = "----"; // Cold boot search screen (no prior connection)
const char STR_STATUS_LOST[]     = "L05t"; // Flashing alert when receiver disconnects

const char STR_MENU_CHANNELS[]   = "CH5E"; // Main Menu 1: Channel Calibration & Curves
const char STR_MENU_RADIO[]      = "rAd1"; // Main Menu 2: Radio RF Output, Range & Speed
const char STR_MENU_ESC_CALIB[]  = "E5CC"; // Main Menu 3: Automatic ESC Calibration
const char STR_MENU_FACTORY[]    = "FAct"; // Main Menu 4: Factory Reset to defaults

// Channel Submenus
const char STR_SUB_LIVE_VIEW[]   = "L1UE"; // Submenu 1-1: Real-time Live Stick/Switch Monitor
const char STR_SUB_CURVES[]      = "CUrU"; // Submenu 1-2: Exponential Response Curves (1 to 7)
const char STR_SUB_DEADZONE[]    = "dEAd"; // Submenu 1-3: Center Stick Deadzones (0 to 99)

// Radio Submenus (4 Submenus in V7)
const char STR_SUB_LIVE_CONN[]   = "LUC0"; // Submenu 2-1: Live Connection (Signal Quality meter)
const char STR_SUB_RANGE[]       = "rAn9"; // Submenu 2-2: Range Presets (1 to 4, or Custom)
const char STR_SUB_SPEED[]       = "5PE0"; // Submenu 2-3: Data Rate Speed (1 to 3)
const char STR_SUB_POWER[]       = "Pour"; // Submenu 2-4: RF Output Power (1 to 4)

const char STR_ACTION_DONE[]     = "d0nE"; // Action successfully completed message

// ==============================================================================
// 4. EEPROM MEMORY MAP
// ==============================================================================
#define EE_ADDR_CURVE_BASE  1   // Addresses 1, 2, 3, 4: Curve settings for 4 channels
#define EE_ADDR_DEAD_BASE   5   // Addresses 5, 6, 7, 8: Deadzone settings for 4 channels
#define EE_ADDR_BRIGHT      9   // Address 9: TM1637 display brightness (0 to 7)
#define EE_ADDR_PALEVEL     10  // Address 10: NRF24 Power Amplifier Level (1 to 4)
#define EE_ADDR_SPEED       11  // Address 11: NRF24 Data Rate Speed (1 to 3)

// ==============================================================================
// 5. DATA STRUCTURES & RADIO PROTOCOL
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
  bool rxSerialActive;    // 0 or 1: controls receiver serial monitor output (toggled via D5 x 6)
  byte speedSetting;      // 1: 250k, 2: 1M, 3: 2M
  byte paLevelSetting;    // 1: MIN, 2: LOW, 3: HIGH, 4: MAX
  byte rangeSetting;      // 1 to 4, 0=Custom
  byte configSeq;         // Incremented whenever settings are changed/saved
};
RadioPacket txData;

TM1637Display display(PIN_DISPLAY_CLK, PIN_DISPLAY_DIO);

// ==============================================================================
// 6. GLOBAL STATE ENGINE
// ==============================================================================
enum SystemState { 
  STATE_BOOT, 
  STATE_HOME_LOOP, 
  STATE_SUB_MENU, 
  STATE_VALUE_EDIT 
};
SystemState currentState = STATE_BOOT;

int currentMainMenu    = 0;  // 0:INFO, 1:CH5E, 2:rAd1, 3:E5CC, 4:FAct
int currentSubMenu     = 0;  // Submenu index within current main menu
int currentEditChannel = 0;  // Selected channel (0:TH, 1:YA, 2:PI, 3:RO)
bool isInsideEditing   = false; 
bool isRawDataMode     = false;

byte curveSettings[4]    = {DEFAULT_CURVE, DEFAULT_CURVE, DEFAULT_CURVE, DEFAULT_CURVE};
byte deadzoneSettings[4] = {DEFAULT_DEADZONE, DEFAULT_DEADZONE, DEFAULT_DEADZONE, DEFAULT_DEADZONE};
byte displayBrightness   = DEFAULT_BRIGHTNESS;

// Radio Parameters (1-based indexing for UI)
byte paLevelSetting      = DEFAULT_PA_LEVEL;    // 1 to 4 -> 1: MIN, 2: LOW, 3: HIGH, 4: MAX
byte speedSetting        = DEFAULT_SPEED_LEVEL; // 1 to 3 -> 1: 250Kbps, 2: 1Mbps, 3: 2Mbps
byte selectedRangePreset = 4;                   // 1 to 4
byte currentConfigSeq    = 0;                   // Remote Configuration Sequence Counter

// Connection State Tracking
bool isConnected              = false;
bool hasEverConnected         = false;
unsigned long lastTxSuccessTime = 0;
bool connectionLostBeepPlayed = false;

// Signal Quality (LQI) Calculator
byte lqiSampleCount           = 0;
byte lqiSuccessCount          = 0;
byte signalQualityPercent     = 0; // 0 to 99 %

// Universal 5-Blink Temporary Lost Alert in Menus
bool isMenuLostAlertActive    = false;
unsigned long menuLostAlertStartTime = 0;

// Home Screen Stick Activity Override (15-Second Inactivity Timeout)
bool liveStickOverrideActive  = false;
unsigned long lastStickActivityTime = 0;

// Throttle Stick Auto-Scroll Tracking
unsigned long lastStickScrollTime = 0;

// Timing variables
unsigned long bootTimer       = 0;
bool isSerialActive           = false;      
bool remoteRxSerialActive     = false; // Remote receiver serial output state      
unsigned long lastSerialPrint = 0; 

// Button State Machine Tracking
bool d4Pressed                = false;
unsigned long d4PressTime     = 0;
int d4ClickCount              = 0;
unsigned long lastD4Check     = 0;

bool d5Pressed                = false;
unsigned long d5PressTime     = 0;
int d5ClickCount              = 0;
unsigned long lastD5Check     = 0;

// Audio Engine Tracking
int currentSoundType          = 0;
unsigned long soundStartTime  = 0;

// Function Prototypes
void triggerSound(int soundType);
void updateBuzzer();
void checkButtons();
void handleD4Action(int clicks, bool isHold);
void handleD5Action(int clicks, bool isHold);
uint16_t processChannel(uint16_t rawVal, byte chIndex);
void displayString(const char* str, bool showColon = false);
void renderLiveChannelView(bool showColon);
void updateDisplay();
void applyRadioSettings();
byte getEffectiveRangeLevel();
void syncAndApplyRadioSettings(byte newSpeed, byte newPALevel, byte newRange);
void loadSettingsFromEEPROM();
void saveCurrentStateToEEPROM();
void factoryResetDefaults();
void runAutoEscCalibration();
void triggerFactoryResetMode();

// ==============================================================================
// 7. AUDIO & BUZZER SYSTEM (ORIGINAL USER CALIBRATED SOUNDS)
// ==============================================================================
void triggerSound(int soundType) {
  currentSoundType = soundType;
  soundStartTime = millis();
}

void updateBuzzer() {
  unsigned long now = millis();
  unsigned long elapsed = now - soundStartTime;

  switch(currentSoundType) {
    case 0: // No sound
      noTone(PIN_BUZZER); 
      break;

    case 1: // D4 Single Click (3-step rising resonance tone)
      if (elapsed < 30) { tone(PIN_BUZZER, 2000); }
      else if (elapsed < 70) { tone(PIN_BUZZER, 2500); } 
      else if (elapsed < 110) { tone(PIN_BUZZER, 3000); } 
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 2: // Value & Brightness DECREASE (High to Low: 4000Hz -> Gap -> 600Hz)
      if (elapsed < 50) { tone(PIN_BUZZER, 4000); }
      else if (elapsed < 100) { noTone(PIN_BUZZER); } 
      else if (elapsed < 150) { tone(PIN_BUZZER, 600); }
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 3: // Value & Brightness INCREASE (Low to High: 600Hz -> Gap -> 4000Hz)
      if (elapsed < 50) { tone(PIN_BUZZER, 600); }
      else if (elapsed < 100) { noTone(PIN_BUZZER); } 
      else if (elapsed < 150) { tone(PIN_BUZZER, 4000); }
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 4: // D4 Hold Click / Long Press Back (Heavy to Sharp Alert)
      if (elapsed < 200) { tone(PIN_BUZZER, 900); }
      else if (elapsed < 400) { tone(PIN_BUZZER, 2500); }
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 5: // PREMIUM STARTING BOOT THEME (Original 5-Step Masterpiece)
      if (elapsed < 100) { tone(PIN_BUZZER, 1047); }      // Note C6
      else if (elapsed < 200) { tone(PIN_BUZZER, 1319); } // Note E6
      else if (elapsed < 300) { tone(PIN_BUZZER, 1568); } // Note G6
      else if (elapsed < 450) { tone(PIN_BUZZER, 2093); } // Note C7 (High Peak)
      else if (elapsed < 650) { tone(PIN_BUZZER, 2637); } // Note E7 Sustained
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 6: // D5 Single Click (Double Beep Style)
      if (elapsed < 30) { tone(PIN_BUZZER, 2400); }
      else if (elapsed < 60) { noTone(PIN_BUZZER); }     
      else if (elapsed < 90) { tone(PIN_BUZZER, 2400); }  
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 7: // Menu Navigation Sharp Click (85ms Solid & Crisp Tone)
      if (elapsed < 85) { tone(PIN_BUZZER, 2800); } 
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 8: // Settings Save Successful (User-praised 3-step EEPROM chime)
      if (elapsed < 70) { tone(PIN_BUZZER, 1300); }      
      else if (elapsed < 120) { noTone(PIN_BUZZER); }    
      else if (elapsed < 200) { tone(PIN_BUZZER, 2600); }
      else if (elapsed < 250) { noTone(PIN_BUZZER); }
      else if (elapsed < 350) { tone(PIN_BUZZER, 3500); }
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 9: // Serial Port Activated (3-Step Boost Sound)
      if (elapsed < 40) { tone(PIN_BUZZER, 1200); }
      else if (elapsed < 60) { noTone(PIN_BUZZER); }
      else if (elapsed < 100) { tone(PIN_BUZZER, 2200); }
      else if (elapsed < 120) { noTone(PIN_BUZZER); }
      else if (elapsed < 180) { tone(PIN_BUZZER, 3500); }
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 10: // Serial Port Deactivated (Downward Sound)
      if (elapsed < 60) { tone(PIN_BUZZER, 3200); }
      else if (elapsed < 100) { noTone(PIN_BUZZER); }
      else if (elapsed < 250) { tone(PIN_BUZZER, 1000); } 
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 11: // Signal Lost Warning Alarm
      if (elapsed < 150) { tone(PIN_BUZZER, 800); }
      else if (elapsed < 300) { tone(PIN_BUZZER, 600); }
      else if (elapsed < 450) { tone(PIN_BUZZER, 400); }
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 12: // Receiver Connected Chime (Ascending Arpeggio)
      if (elapsed < 80) { tone(PIN_BUZZER, 1319); }       // E6
      else if (elapsed < 160) { tone(PIN_BUZZER, 1760); } // A6
      else if (elapsed < 280) { tone(PIN_BUZZER, 2637); } // E7
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 13: // Throttle Auto-Scroll Tick
      if (elapsed < 25) { tone(PIN_BUZZER, 2200); }
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;
  }
}

// ==============================================================================
// 8. BUTTON CONTROLLER (MULTI-CLICK & REAL-TIME HOLD ENGINE)
// ==============================================================================
void checkButtons() {
  unsigned long currentTime = millis();
  bool d4State = !digitalRead(PIN_BTN_D4);
  bool d5State = !digitalRead(PIN_BTN_D5);

  // ---------- BUTTON D4 PROCESSING ----------
  if (d4State && !d4Pressed) { 
    d4Pressed = true; 
    d4PressTime = currentTime; 
  } 
  else if (!d4State && d4Pressed) {
    d4Pressed = false;
    unsigned long pressDuration = currentTime - d4PressTime;
    if (pressDuration >= BTN_HOLD_TIME_MS) { 
      handleD4Action(0, true); 
      d4ClickCount = 0; 
    } 
    else { 
      d4ClickCount++; 
      lastD4Check = currentTime; 
    }
  }

  if (d4ClickCount > 0 && (currentTime - lastD4Check >= BTN_MULTI_CLICK_WINDOW_MS) && !d4Pressed) {
    handleD4Action(d4ClickCount, false);
    d4ClickCount = 0;
  }

  // ---------- BUTTON D5 PROCESSING ----------
  if (d5State && !d5Pressed) { 
    d5Pressed = true; 
    d5PressTime = currentTime; 
  } 
  else if (!d5State && d5Pressed) {
    d5Pressed = false;
    unsigned long pressDuration = currentTime - d5PressTime;
    if (pressDuration >= BTN_HOLD_TIME_MS) { 
      handleD5Action(0, true); 
      d5ClickCount = 0; 
    } 
    else { 
      d5ClickCount++; 
      lastD5Check = currentTime; 
    }
  }

  if (d5ClickCount > 0 && (currentTime - lastD5Check >= BTN_MULTI_CLICK_WINDOW_MS) && !d5Pressed) {
    handleD5Action(d5ClickCount, false);
    d5ClickCount = 0;
  }
}

// ==============================================================================
// 9. SIGNAL PROCESSING (DEADZONE & EXPONENTIAL CURVES)
// ==============================================================================
uint16_t processChannel(uint16_t rawVal, byte chIndex) {
  byte curveMode = curveSettings[chIndex];
  byte dz        = deadzoneSettings[chIndex];
  
  int filteredRaw = rawVal;
  if (abs((int)rawVal - 512) <= (int)dz) {
    filteredRaw = 512;
  }

  float k = 1.0;
  switch (curveMode) {
    case 1: k = 3.3; break; // Highly aggressive
    case 2: k = 2.8; break;
    case 3: k = 2.3; break;
    case 4: k = 1.0; break; // Linear 1:1
    case 5: k = 0.6; break;
    case 6: k = 0.4; break;
    case 7: k = 0.3; break; // Smooth cinematic
  }

  float normX = (float)filteredRaw / 1023.0;
  float y = 1023.0 * pow(normX, k);
  if (y < 0.0)    y = 0.0;
  if (y > 1023.0) y = 1023.0;

  return map((int)y, 0, 1023, 1000, 2000);
}

// ==============================================================================
// 10. DISPLAY DRIVER & UI SCREENS
// ==============================================================================
void displayString(const char* str, bool showColon) {
  uint8_t data_segments[4] = {0, 0, 0, 0};
  for (int i = 0; i < 4; i++) {
    char c = str[i];
    if (c == '\0') break;

    if (c >= '0' && c <= '9') {
      data_segments[i] = display.encodeDigit(c - '0');
    } 
    else if (c >= 'A' && c <= 'Z') {
      switch(c) {
        case 'A': data_segments[i] = 0x77; break; 
        case 'C': data_segments[i] = 0x39; break;
        case 'E': data_segments[i] = 0x79; break; 
        case 'F': data_segments[i] = 0x71; break;
        case 'H': data_segments[i] = 0x76; break; 
        case 'L': data_segments[i] = 0x38; break;
        case 'P': data_segments[i] = 0x73; break; 
        case 'S': data_segments[i] = 0x6D; break;
        case 'U': data_segments[i] = 0x3E; break;
        default:  data_segments[i] = 0x00;
      }
    } 
    else if (c >= 'a' && c <= 'z') {
      switch(c) {
        case 'c': data_segments[i] = 0x58; break; 
        case 'd': data_segments[i] = 0x5E; break;
        case 'h': data_segments[i] = 0x74; break; 
        case 'n': data_segments[i] = 0x54; break;
        case 'o': data_segments[i] = 0x5C; break; 
        case 'q': data_segments[i] = 0x67; break;
        case 'r': data_segments[i] = 0x50; break;
        case 't': data_segments[i] = 0x78; break;
        case 'u': data_segments[i] = 0x1C; break;
        default:  data_segments[i] = 0x00;
      }
    } 
    else if (c == '-') data_segments[i] = 0x40;
    else if (c == '_') data_segments[i] = 0x08;
    else if (c == ' ') data_segments[i] = 0x00;
    else               data_segments[i] = 0x00;
  }

  if (showColon) data_segments[1] |= 0x80;
  display.setSegments(data_segments);
}

// Render live 4-channel percentages
void renderLiveChannelView(bool showColon) {
  unsigned long now = millis();
  uint16_t pValue = txData.pitch;
  uint16_t rValue = txData.roll;
  uint16_t tValue = txData.throttle;
  uint16_t yValue = txData.yaw;

  int pPct = map(pValue, 1000, 2000, 0, 99);
  int rPct = map(rValue, 1000, 2000, 0, 99);
  int tPct = map(tValue, 1000, 2000, 0, 99);
  int yPct = map(yValue, 1000, 2000, 0, 99);

  uint8_t infoSegments[4];
  infoSegments[0] = display.encodeDigit(pPct / 10);
  infoSegments[1] = display.encodeDigit(rPct / 10);
  infoSegments[2] = display.encodeDigit(tPct / 10);
  infoSegments[3] = display.encodeDigit(yPct / 10);

  bool blinkOn = (now % 500) < 250;
  if (!digitalRead(PIN_SWITCH_1) && blinkOn) { infoSegments[2] = 0x00; infoSegments[3] = 0x00; }
  if (!digitalRead(PIN_SWITCH_2) && blinkOn) { infoSegments[0] = 0x00; infoSegments[1] = 0x00; }

  if (showColon) infoSegments[1] |= 0x80;

  display.setSegments(infoSegments);
}

// Calculate active effective range preset level (1-4, or 0 if Custom)
byte getEffectiveRangeLevel() {
  if (speedSetting == 3 && paLevelSetting == 1) return 1;
  if (speedSetting == 2 && paLevelSetting == 2) return 2;
  if (speedSetting == 1 && paLevelSetting == 3) return 3;
  if (speedSetting == 1 && paLevelSetting == 4) return 4;
  return 0; // 0 indicates Custom ("rn_C")
}

// Two-way Remote Configuration Sync & EEPROM Handshake:
// Sends configuration parameters to Receiver at CURRENT active speed.
// Receiver writes to its EEPROM, ACKs, and switches speed.
// Transmitter then writes to its EEPROM and switches speed.
void syncAndApplyRadioSettings(byte newSpeed, byte newPALevel, byte newRange) {
  speedSetting        = newSpeed;
  paLevelSetting      = newPALevel;
  selectedRangePreset = (newRange != 0) ? newRange : 4;

  // Increment config sequence counter to notify Receiver of change
  currentConfigSeq++;
  txData.speedSetting   = newSpeed;
  txData.paLevelSetting = newPALevel;
  txData.rangeSetting   = newRange;
  txData.configSeq      = currentConfigSeq;

  // 1. Transmit configuration packet to Receiver at the CURRENT operating speed
  if (isConnected) {
    for (int retry = 0; retry < 5; retry++) {
      if (radio.write(&txData, sizeof(txData))) {
        break; // Receiver acknowledged receipt!
      }
      delay(5);
    }
  }

  // 2. Allow 20ms for Receiver Auto-Ack to finish transmitting and Receiver to apply new settings
  delay(20);

  // 3. Save new settings to Transmitter EEPROM
  saveCurrentStateToEEPROM();

  // 4. Apply new settings to Transmitter radio hardware
  applyRadioSettings();

  if (isSerialActive) {
    Serial.print(F("[TX] Remote Config Synced: Speed="));
    Serial.print(newSpeed == 1 ? F("250K") : (newSpeed == 2 ? F("1M") : F("2M")));
    Serial.print(F(" | PA="));
    Serial.print(newPALevel);
    Serial.print(F(" | Range="));
    Serial.println(newRange != 0 ? String(newRange) : F("Custom"));
  }
}

void updateDisplay() {
  unsigned long now = millis();
  char buf[5];

  if (currentState == STATE_BOOT) {
    displayString(STR_BOOT_LOGO, true);
    return;
  }

  // 1. UNIVERSAL 5-BLINK TEMPORARY LOST ALERT (Shown everywhere when signal drops)
  if (isMenuLostAlertActive) {
    unsigned long alertElapsed = now - menuLostAlertStartTime;
    unsigned long totalAlertDuration = (unsigned long)MENU_LOST_ALERT_CYCLES * MENU_LOST_ALERT_CYCLE_MS;

    if (alertElapsed < totalAlertDuration) {
      bool blinkOn = (alertElapsed % MENU_LOST_ALERT_CYCLE_MS) < (MENU_LOST_ALERT_CYCLE_MS / 2);
      if (blinkOn) displayString(STR_STATUS_LOST);
      else         displayString("    ");
      return; 
    } else {
      isMenuLostAlertActive = false; // 5 Blinks completed: seamlessly restores previous view!
    }
  }

  // 2. DISCONNECTED BEHAVIOR ON MAIN HOME SCREEN (currentMainMenu == 0)
  if (!isConnected && (currentState == STATE_HOME_LOOP && currentMainMenu == 0)) {
    // If user is actively moving sticks: show Live Values view!
    if (liveStickOverrideActive) {
      renderLiveChannelView(false); // Colon OFF because receiver is disconnected
      return;
    }

    // After 15 seconds of stick inactivity:
    if (hasEverConnected) {
      // Connected before and now lost: Blinks L05t continuously!
      bool blinkOn = (now % 1000) < 500;
      if (blinkOn) displayString(STR_STATUS_LOST);
      else         displayString("    ");
      return;
    } else {
      // Never connected since boot: Shows ---- (Search view, NOT L05t!)
      displayString(STR_STATUS_SEARCH, false);
      return;
    }
  }

  // 3. STANDARD UI STATE RENDERING
  switch (currentState) {
    case STATE_BOOT:
      break;

    case STATE_HOME_LOOP:
      if (currentMainMenu == 0) {
        // Connected Live View: Colon blinks like a heartbeat!
        bool colonBlink = (now % 1000) < 500;
        renderLiveChannelView(colonBlink);
      }
      else if (currentMainMenu == 1) displayString(STR_MENU_CHANNELS);
      else if (currentMainMenu == 2) displayString(STR_MENU_RADIO); 
      else if (currentMainMenu == 3) displayString(STR_MENU_ESC_CALIB); 
      else if (currentMainMenu == 4) displayString(STR_MENU_FACTORY); 
      break;

    case STATE_SUB_MENU:
      if (currentMainMenu == 1) { 
             if (currentSubMenu == 0) displayString(STR_SUB_LIVE_VIEW);
        else if (currentSubMenu == 1) displayString(STR_SUB_CURVES); 
        else if (currentSubMenu == 2) displayString(STR_SUB_DEADZONE); 
      }
      else if (currentMainMenu == 2) {
             if (currentSubMenu == 0) displayString(STR_SUB_LIVE_CONN); // LUC0 (Live Connection)
        else if (currentSubMenu == 1) displayString(STR_SUB_RANGE);     // rAn9 (Range Presets)
        else if (currentSubMenu == 2) displayString(STR_SUB_SPEED);     // 5PE0 (Speed / Data Rate)
        else if (currentSubMenu == 3) displayString(STR_SUB_POWER);     // Pour (RF Output Power)
      }
      break;

    case STATE_VALUE_EDIT: {
      bool editBlinkPhase = (now % VALUE_BLINK_INTERVAL_MS) < (VALUE_BLINK_INTERVAL_MS / 2);

      // --- CHANNEL SUBMENUS ---
      if (currentMainMenu == 1 && currentSubMenu == 0) { 
        // Live raw/percentage channel view
        int rawVal = 0;
        int processedValue = 0;
        int percentage = 0;
        
        if (currentEditChannel == 0)      rawVal = analogRead(PIN_ANALOG_THROTTLE);
        else if (currentEditChannel == 1) rawVal = 1023 - analogRead(PIN_ANALOG_YAW);
        else if (currentEditChannel == 2) rawVal = 1023 - analogRead(PIN_ANALOG_PITCH);
        else if (currentEditChannel == 3) rawVal = analogRead(PIN_ANALOG_ROLL);

        processedValue = processChannel(rawVal, currentEditChannel);
        uint16_t finalDisplayRaw = map(processedValue, 1000, 2000, 0, 1023);
        percentage = map(processedValue, 1000, 2000, 0, 99);

        if (isRawDataMode && currentEditChannel <= 3) {
          sprintf(buf, "%04d", finalDisplayRaw);
          displayString(buf);
        } else {
               if (currentEditChannel == 0) { sprintf(buf, "th%02d", percentage); displayString(buf, true); }
          else if (currentEditChannel == 1) { sprintf(buf, "4A%02d", percentage); displayString(buf, true); }
          else if (currentEditChannel == 2) { sprintf(buf, "P1%02d", percentage); displayString(buf, true); }
          else if (currentEditChannel == 3) { sprintf(buf, "ro%02d", percentage); displayString(buf, true); }
          else if (currentEditChannel == 4) displayString(!digitalRead(PIN_SWITCH_1) ? "d21h" : "d20L");
          else if (currentEditChannel == 5) displayString(!digitalRead(PIN_SWITCH_2) ? "d31h" : "d30L");
        }
      }
      else if (currentMainMenu == 1 && currentSubMenu == 1) { 
        // Exponential Curves view: e.g. "c1 4"
        uint8_t segs[4];
        segs[0] = 0x58; // 'c'
        segs[1] = display.encodeDigit(currentEditChannel + 1);
        segs[2] = 0x00; // blank
        segs[3] = (isInsideEditing && editBlinkPhase) ? 0x00 : display.encodeDigit(curveSettings[currentEditChannel]);
        segs[1] |= 0x80; // colon separator
        display.setSegments(segs);
      }
      else if (currentMainMenu == 1 && currentSubMenu == 2) { 
        // Deadzone view: e.g. "d125"
        uint8_t segs[4];
        segs[0] = 0x5E; // 'd'
        segs[1] = display.encodeDigit(currentEditChannel + 1);
        
        byte dzVal = deadzoneSettings[currentEditChannel];
        if (isInsideEditing && editBlinkPhase) {
          segs[2] = 0x00; // blink active value digits
          segs[3] = 0x00;
        } else {
          segs[2] = display.encodeDigit(dzVal / 10);
          segs[3] = display.encodeDigit(dzVal % 10);
        }
        segs[1] |= 0x80; // colon separator
        display.setSegments(segs);
      }

      // --- RADIO SUBMENUS ---
      else if (currentMainMenu == 2 && currentSubMenu == 0) { 
        // Submenu 0: Live Connection (LUC0)
        // Dynamic Antenna Signal Meter:
        // Strong (> -64 dBm / High Quality): Two bars '||' (0x36)
        // Weak (< -64 dBm / Range dropping): Single bar ' |' (0x06)
        // Lost / Disconnected: Zero bars '  ' (0x00)
        uint8_t segs[4];
        segs[0] = 0x6D; // 'S'

        byte sqVal = isConnected ? signalQualityPercent : 0;
        
        if (!isConnected || sqVal == 0) {
          segs[1] = 0x00; // 0 Bars: Disconnected / Lost
        } else {
          bool isStrong = radio.testRPD() || (sqVal >= 65);
          if (isStrong) {
            segs[1] = 0x36; // 2 Bars: Strong signal (||)
          } else {
            segs[1] = 0x06; // 1 Bar: Weak signal ( | )
          }
        }

        segs[2] = display.encodeDigit(sqVal / 10);
        segs[3] = display.encodeDigit(sqVal % 10);
        display.setSegments(segs);
      }
      else if (currentMainMenu == 2 && currentSubMenu == 1) { 
        // Submenu 1: Range Presets (rAn9) -> "rn_1".."rn_4" or "rn_C" (Custom)
        uint8_t segs[4];
        segs[0] = 0x50; // 'r'
        segs[1] = 0x54; // 'n'
        segs[2] = 0x08; // '_'
        
        byte effRange = getEffectiveRangeLevel();
        if (effRange == 0) {
          // Custom configuration!
          segs[3] = (isInsideEditing && editBlinkPhase) ? 0x00 : 0x39; // 'C'
        } else {
          segs[3] = (isInsideEditing && editBlinkPhase) ? 0x00 : display.encodeDigit(effRange);
        }
        display.setSegments(segs);
      }
      else if (currentMainMenu == 2 && currentSubMenu == 2) { 
        // Submenu 2: Speed / Data Rate (5PE0) -> "5P_1", "5P_2", "5P_3"
        uint8_t segs[4];
        segs[0] = 0x6D; // '5'
        segs[1] = 0x73; // 'P'
        segs[2] = 0x08; // '_'
        segs[3] = (isInsideEditing && editBlinkPhase) ? 0x00 : display.encodeDigit(speedSetting);
        display.setSegments(segs);
      }
      else if (currentMainMenu == 2 && currentSubMenu == 3) { 
        // Submenu 3: RF Power (Pour) -> "PA_1", "PA_2", "PA_3", "PA_4"
        uint8_t segs[4];
        segs[0] = 0x73; // 'P'
        segs[1] = 0x77; // 'A'
        segs[2] = 0x08; // '_'
        segs[3] = (isInsideEditing && editBlinkPhase) ? 0x00 : display.encodeDigit(paLevelSetting);
        display.setSegments(segs);
      }
      break;
    }
  }
}

// ==============================================================================
// 11. NAVIGATION & ACTION HANDLERS
// ==============================================================================
void handleD4Action(int clicks, bool isHold) {
  if (isMenuLostAlertActive) {
    isMenuLostAlertActive = false;
  }

  if (currentState == STATE_HOME_LOOP) {
    if (isHold) return;

    if (clicks == 1) {
      if (currentMainMenu == 0) return; // Keep home loop stable
      else if (currentMainMenu == 1) { currentState = STATE_SUB_MENU; currentSubMenu = 0; triggerSound(1); }
      else if (currentMainMenu == 2) { currentState = STATE_SUB_MENU; currentSubMenu = 0; triggerSound(1); }
      else if (currentMainMenu == 3) { triggerSound(1); runAutoEscCalibration(); } 
      else if (currentMainMenu == 4) { triggerSound(1); triggerFactoryResetMode(); } 
    }
    // Main Menu Double Click: Advance to next menu with Sound 7
    else if (clicks == 2) { 
      currentMainMenu = (currentMainMenu + 1) % 5; 
      triggerSound(7); 
    } 
    // Main Menu Triple Click: Return to previous menu with Sound 7
    else if (clicks == 3) { 
      currentMainMenu = (currentMainMenu - 1 + 5) % 5; 
      triggerSound(7); 
    }
  } 
  else if (currentState == STATE_SUB_MENU) {
    if (isHold) { 
      currentState = STATE_HOME_LOOP; 
      triggerSound(4); 
    } 
    else if (clicks == 1) { 
      currentState = STATE_VALUE_EDIT; 
      currentEditChannel = 0;
      isInsideEditing = false; 
      isRawDataMode = false; 
      triggerSound(1); 
    }
    else if (currentMainMenu == 1) { // 3 Submenus for Channels: L1UE, CUrU, dEAd
      if (clicks == 2) { currentSubMenu = (currentSubMenu + 1) % 3; triggerSound(7); } 
      else if (clicks == 3) { currentSubMenu = (currentSubMenu - 1 + 3) % 3; triggerSound(7); } 
    }
    else if (currentMainMenu == 2) { // 4 Submenus for Radio: LUC0, rAn9, 5PE0, Pour
      if (clicks == 2) { currentSubMenu = (currentSubMenu + 1) % 4; triggerSound(7); } 
      else if (clicks == 3) { currentSubMenu = (currentSubMenu - 1 + 4) % 4; triggerSound(7); } 
    }
  } 
  else if (currentState == STATE_VALUE_EDIT) {
    if (isHold) {
      if (isInsideEditing) { 
        isInsideEditing = false;
        loadSettingsFromEEPROM(); 
        triggerSound(4); 
      } 
      else { 
        currentState = STATE_SUB_MENU; 
        triggerSound(4); 
      }
      return;
    }

    if (clicks == 1) { 
      // Channels Live View toggle
      if (currentMainMenu == 1 && currentSubMenu == 0) {
        if (currentEditChannel <= 3) { 
          isRawDataMode = !isRawDataMode; 
          triggerSound(1); 
        } 
      } 
      // Radio Live Connection view (LUC0) is read-only
      else if (currentMainMenu == 2 && currentSubMenu == 0) {
        triggerSound(7);
      }
      // Settings Edit Mode Toggle
      else { 
        if (!isInsideEditing) { 
          isInsideEditing = true; 
          // If entering edit mode on Range, initialize selected preset if not already bound
          if (currentMainMenu == 2 && currentSubMenu == 1) {
            byte eff = getEffectiveRangeLevel();
            if (eff != 0) selectedRangePreset = eff;
            else          selectedRangePreset = 4; // Default to Level 4 if starting from Custom
          }
          triggerSound(1); // Enter edit mode (blinking starts)
        } 
        else { 
          // Save and exit edit mode (blinking stops)
          if (currentMainMenu == 2) {
            if (currentSubMenu == 1) {
              byte spd = (selectedRangePreset == 1) ? 3 : ((selectedRangePreset == 2) ? 2 : 1);
              byte pa  = selectedRangePreset;
              syncAndApplyRadioSettings(spd, pa, selectedRangePreset);
            }
            else if (currentSubMenu == 2) {
              syncAndApplyRadioSettings(speedSetting, paLevelSetting, getEffectiveRangeLevel());
            }
            else if (currentSubMenu == 3) {
              syncAndApplyRadioSettings(speedSetting, paLevelSetting, getEffectiveRangeLevel());
            }
          } else {
            saveCurrentStateToEEPROM(); 
          }
          isInsideEditing = false;
          triggerSound(8); // Saved successfully!
        }
      }
    }
    // Double Click: Value Decrement (Sound 2: High to Low pitch)
    else if (clicks == 2) { 
      if (currentMainMenu == 1 && currentSubMenu == 0) { 
        currentEditChannel = (currentEditChannel + 1) % 6;
        isRawDataMode = false; 
        triggerSound(7);
      } 
      else if (isInsideEditing) { 
        triggerSound(2); // High to Low Decrement Sound
        if (currentMainMenu == 1 && currentSubMenu == 1) { 
          if (curveSettings[currentEditChannel] > 1) curveSettings[currentEditChannel]--;
          else curveSettings[currentEditChannel] = 7;
        }
        else if (currentMainMenu == 1 && currentSubMenu == 2) { 
          if (deadzoneSettings[currentEditChannel] > 0) deadzoneSettings[currentEditChannel]--;
        }
        else if (currentMainMenu == 2 && currentSubMenu == 1) { // Range Preset Decrement (4..1)
          if (selectedRangePreset > 1) selectedRangePreset--;
          else selectedRangePreset = 4;
          byte spd = (selectedRangePreset == 1) ? 3 : ((selectedRangePreset == 2) ? 2 : 1);
          byte pa  = selectedRangePreset;
          syncAndApplyRadioSettings(spd, pa, selectedRangePreset);
        }
        else if (currentMainMenu == 2 && currentSubMenu == 2) { // Speed Decrement (3..1)
          if (speedSetting > 1) speedSetting--;
          else speedSetting = 3;
          syncAndApplyRadioSettings(speedSetting, paLevelSetting, getEffectiveRangeLevel());
        }
        else if (currentMainMenu == 2 && currentSubMenu == 3) { // PA Level Decrement (4..1)
          if (paLevelSetting > 1) paLevelSetting--;
          else paLevelSetting = 4;
          syncAndApplyRadioSettings(speedSetting, paLevelSetting, getEffectiveRangeLevel());
        }
      }
      else if (currentMainMenu == 1 && currentSubMenu > 0 && !isInsideEditing) {
        // Double Click: Advance to next channel while viewing Curves / Deadzones
        currentEditChannel = (currentEditChannel + 1) % 4;
        triggerSound(7);
      }
    }
    // Triple Click: Value Increment (Sound 3: Low to High pitch)
    else if (clicks == 3) { 
      if (currentMainMenu == 1 && currentSubMenu == 0) { 
        currentEditChannel = (currentEditChannel - 1 + 6) % 6;
        isRawDataMode = false; 
        triggerSound(7);
      } 
      else if (isInsideEditing) { 
        triggerSound(3); // Low to High Increment Sound
        if (currentMainMenu == 1 && currentSubMenu == 1) { 
          if (curveSettings[currentEditChannel] < 7) curveSettings[currentEditChannel]++;
          else curveSettings[currentEditChannel] = 1;
        }
        else if (currentMainMenu == 1 && currentSubMenu == 2) { 
          if (deadzoneSettings[currentEditChannel] < 99) deadzoneSettings[currentEditChannel]++;
        }
        else if (currentMainMenu == 2 && currentSubMenu == 1) { // Range Preset Increment (1..4)
          if (selectedRangePreset < 4) selectedRangePreset++;
          else selectedRangePreset = 1;
          byte spd = (selectedRangePreset == 1) ? 3 : ((selectedRangePreset == 2) ? 2 : 1);
          byte pa  = selectedRangePreset;
          syncAndApplyRadioSettings(spd, pa, selectedRangePreset);
        }
        else if (currentMainMenu == 2 && currentSubMenu == 2) { // Speed Increment (1..3)
          if (speedSetting < 3) speedSetting++;
          else speedSetting = 1;
          syncAndApplyRadioSettings(speedSetting, paLevelSetting, getEffectiveRangeLevel());
        }
        else if (currentMainMenu == 2 && currentSubMenu == 3) { // PA Level Increment (1..4)
          if (paLevelSetting < 4) paLevelSetting++;
          else paLevelSetting = 1;
          syncAndApplyRadioSettings(speedSetting, paLevelSetting, getEffectiveRangeLevel());
        }
      }
      else if (currentMainMenu == 1 && currentSubMenu > 0 && !isInsideEditing) {
        // Triple Click: Return to previous channel while viewing Curves / Deadzones
        currentEditChannel = (currentEditChannel - 1 + 4) % 4;
        triggerSound(7);
      }
    }
  }
}

void handleD5Action(int clicks, bool isHold) {
  (void)isHold; // Maintained for button handler interface consistency
  if (isMenuLostAlertActive) {
    isMenuLostAlertActive = false;
  }

  // Value Edit Channel Switching
  if (currentState == STATE_VALUE_EDIT && clicks == 1 && currentMainMenu == 1 && currentSubMenu > 0 && !isInsideEditing) {
    currentEditChannel = (currentEditChannel + 1) % 4;
    triggerSound(6); 
    return; 
  }
  
  if (currentState == STATE_VALUE_EDIT && clicks == 1) { 
    isInsideEditing = false; 
    loadSettingsFromEEPROM();
    currentState = STATE_HOME_LOOP; 
    triggerSound(4); 
    return; 
  }

  // Universal Single Click Home
  if (clicks == 1) {
    if (currentState != STATE_BOOT) { 
      currentState = STATE_HOME_LOOP; 
      currentMainMenu = 0; 
      triggerSound(6); 
    } 
  }
  else if (clicks == 2) { 
    if (displayBrightness > 0) displayBrightness--;
    display.setBrightness(displayBrightness); 
    EEPROM.update(EE_ADDR_BRIGHT, displayBrightness); 
    triggerSound(2); // High to low sound
  }
  else if (clicks == 3) { 
    if (displayBrightness < 7) displayBrightness++;
    display.setBrightness(displayBrightness); 
    EEPROM.update(EE_ADDR_BRIGHT, displayBrightness); 
    triggerSound(3); // Low to high sound
  }
  else if (clicks == 5) {
    if (!isSerialActive) { 
      isSerialActive = true;
      Serial.begin(115200);
      triggerSound(9); 
    } else {
      isSerialActive = false;
      Serial.end();
      triggerSound(10); 
    }
  }
  else if (clicks == 6) {
    // Remote Receiver Serial Telemetry Toggle
    remoteRxSerialActive = !remoteRxSerialActive;
    txData.rxSerialActive = remoteRxSerialActive;
    if (isSerialActive) {
      Serial.print(F("[TX] Remote Receiver Serial Monitor: "));
      Serial.println(remoteRxSerialActive ? F("ENABLED (ON)") : F("MUTED (OFF)"));
    }
    if (remoteRxSerialActive) {
      triggerSound(9); // 3-step ascending sound for activation
    } else {
      triggerSound(10); // Downward sound for deactivation
    }
  }
}

// ==============================================================================
// 12. SPECIAL MODES (ESC CALIBRATION, FACTORY RESET)
// ==============================================================================
void runAutoEscCalibration() {
  for (int i = 5; i > 0; i--) {
    char frame[5];
    sprintf(frame, "H--%d", i); 
    displayString(frame);

    txData.throttle = 2000; 
    txData.yaw = 1500; 
    txData.pitch = 1500; 
    txData.roll = 1500;
    txData.rxSerialActive = remoteRxSerialActive;
    radio.write(&txData, sizeof(txData)); 
    triggerSound(1);

    unsigned long stepStart = millis();
    while (millis() - stepStart < 1000) {
      if (!digitalRead(PIN_BTN_D5)) { // Emergency Abort
        txData.throttle = 1000;
        radio.write(&txData, sizeof(txData));
        triggerSound(4);
        currentState = STATE_HOME_LOOP;
        return;
      }
      updateBuzzer();
      delay(10);
    }
  }

  for (int i = 2; i > 0; i--) {
    char frame[5]; 
    sprintf(frame, "L--%d", i);
    displayString(frame);

    txData.throttle = 1000; 
    txData.yaw = 1500; 
    txData.pitch = 1500; 
    txData.roll = 1500;
    txData.rxSerialActive = remoteRxSerialActive;
    radio.write(&txData, sizeof(txData)); 
    triggerSound(4);

    unsigned long stepStart = millis();
    while (millis() - stepStart < 1000) {
      updateBuzzer();
      delay(10);
    }
  }

  currentState = STATE_HOME_LOOP;
}

// Explicit Factory Defaults Restorer
void factoryResetDefaults() {
  for (int i = 0; i < 4; i++) {
    curveSettings[i]    = DEFAULT_CURVE;      // Linear (4)
    deadzoneSettings[i] = DEFAULT_DEADZONE;   // 25
  }
  displayBrightness     = DEFAULT_BRIGHTNESS; // 3
  display.setBrightness(displayBrightness);
  syncAndApplyRadioSettings(DEFAULT_SPEED_LEVEL, DEFAULT_PA_LEVEL, 4);
}

void triggerFactoryResetMode() {
  unsigned long start = millis();
  while(millis() - start < 5000) {
    int remaining = 5 - ((millis() - start) / 1000);
    char f[5]; 
    sprintf(f, "%d__t", remaining); 
    displayString(f);

    if ((millis() - start) % 1000 < 50) { 
      triggerSound(1); 
    }

    if (!digitalRead(PIN_BTN_D4)) { // Confirm Reset
      factoryResetDefaults();
      displayString(STR_ACTION_DONE);
      triggerSound(8); // Success sound
      delay(1000); 
      break;
    }

    if (!digitalRead(PIN_BTN_D5)) { // Cancel Reset
      triggerSound(4); 
      break; 
    } 

    updateBuzzer(); 
    delay(10);
  }
  currentState = STATE_HOME_LOOP;
}

// ==============================================================================
// 13. CORE SETUP & ARDUINO MAIN LOOP
// ==============================================================================
void applyRadioSettings() {
  // Apply PA Level (1: MIN, 2: LOW, 3: HIGH, 4: MAX)
  switch (paLevelSetting) {
    case 1: radio.setPALevel(RF24_PA_MIN);  break;
    case 2: radio.setPALevel(RF24_PA_LOW);  break;
    case 3: radio.setPALevel(RF24_PA_HIGH); break;
    case 4: 
    default: radio.setPALevel(RF24_PA_MAX); break;
  }

  // Apply Data Rate (1: 250Kbps, 2: 1Mbps, 3: 2Mbps)
  switch (speedSetting) {
    case 1: radio.setDataRate(RF24_250KBPS); break;
    case 2: radio.setDataRate(RF24_1MBPS);   break;
    case 3: radio.setDataRate(RF24_2MBPS);   break;
    default: radio.setDataRate(RF24_250KBPS); break;
  }

  radio.setRetries(10, 3); // 2750us delay, 3 retries
}

void loadSettingsFromEEPROM() {
  for(int i = 0; i < 4; i++) {
    curveSettings[i] = EEPROM.read(EE_ADDR_CURVE_BASE + i);
    if (curveSettings[i] > 7 || curveSettings[i] == 0) curveSettings[i] = DEFAULT_CURVE;

    deadzoneSettings[i] = EEPROM.read(EE_ADDR_DEAD_BASE + i);
    if (deadzoneSettings[i] > 99 || deadzoneSettings[i] == 0) deadzoneSettings[i] = DEFAULT_DEADZONE;
  }

  displayBrightness = EEPROM.read(EE_ADDR_BRIGHT);
  if (displayBrightness > 7) displayBrightness = DEFAULT_BRIGHTNESS;
  display.setBrightness(displayBrightness);
  
  paLevelSetting = EEPROM.read(EE_ADDR_PALEVEL);
  if (paLevelSetting < 1 || paLevelSetting > 4) paLevelSetting = DEFAULT_PA_LEVEL; 

  speedSetting = EEPROM.read(EE_ADDR_SPEED);
  if (speedSetting < 1 || speedSetting > 3) speedSetting = DEFAULT_SPEED_LEVEL;

  byte eff = getEffectiveRangeLevel();
  selectedRangePreset = (eff != 0) ? eff : 4;

  applyRadioSettings();
}

void saveCurrentStateToEEPROM() {
  for(int i = 0; i < 4; i++) {
    EEPROM.update(EE_ADDR_CURVE_BASE + i, curveSettings[i]);
    EEPROM.update(EE_ADDR_DEAD_BASE + i, deadzoneSettings[i]);
  }
  EEPROM.update(EE_ADDR_BRIGHT, displayBrightness);
  EEPROM.update(EE_ADDR_PALEVEL, paLevelSetting);
  EEPROM.update(EE_ADDR_SPEED, speedSetting);
}

void setup() {
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_SWITCH_1, INPUT_PULLUP);
  pinMode(PIN_SWITCH_2, INPUT_PULLUP);
  pinMode(PIN_BTN_D4, INPUT_PULLUP);
  pinMode(PIN_BTN_D5, INPUT_PULLUP);

  display.setBrightness(DEFAULT_BRIGHTNESS);
  displayString(STR_BOOT_LOGO, true);
  
  radio.begin();
  radio.openWritingPipe(RADIO_PIPE_ADDRESS);
  radio.setAutoAck(true);  
  radio.stopListening();

  loadSettingsFromEEPROM(); 
  bootTimer = millis();
  currentState = STATE_BOOT;

  // Initialize radio packet payload
  txData.rxSerialActive = false;
  txData.speedSetting   = speedSetting;
  txData.paLevelSetting = paLevelSetting;
  txData.rangeSetting   = getEffectiveRangeLevel();
  txData.configSeq      = 0;

  triggerSound(5); // Original 5-Step Boot Melody starts playing!
}

void loop() {
  unsigned long currentMillis = millis();

  // --- BOOT SEQUENCE PROTECTION ---
  if (currentState == STATE_BOOT) {
    if (currentMillis - bootTimer >= 1000) {
      currentState = STATE_HOME_LOOP;
      lastStickActivityTime = currentMillis;
    }
    updateDisplay();
    updateBuzzer();
    return;
  }

  // Read analog self-centering joysticks
  uint16_t rawTH = analogRead(PIN_ANALOG_THROTTLE);
  uint16_t rawYA = 1023 - analogRead(PIN_ANALOG_YAW);
  uint16_t rawPI = 1023 - analogRead(PIN_ANALOG_PITCH);
  uint16_t rawRO = analogRead(PIN_ANALOG_ROLL);
  bool curSW1    = !digitalRead(PIN_SWITCH_1);
  bool curSW2    = !digitalRead(PIN_SWITCH_2);

  // Safety protection: In menu modes, lock throttle to 1000 so motors never spin
  if (currentState == STATE_HOME_LOOP && currentMainMenu == 0) {
    txData.throttle = processChannel(rawTH, 0);
  } else {
    txData.throttle = 1000; // Safe disarm value during settings navigation
  }

  txData.yaw   = processChannel(rawYA, 1);
  txData.pitch = processChannel(rawPI, 2);
  txData.roll  = processChannel(rawRO, 3);
  txData.sw1   = curSW1;
  txData.sw2   = curSW2;
  txData.rxSerialActive = remoteRxSerialActive;
  txData.speedSetting   = speedSetting;
  txData.paLevelSetting = paLevelSetting;
  txData.rangeSetting   = getEffectiveRangeLevel();
  txData.configSeq      = currentConfigSeq;

  // Process non-blocking buttons
  checkButtons();
  updateBuzzer(); // Instant audio trigger: starts buzzer immediately with 0ms latency

  // --- SMART THROTTLE STICK SCROLLER FOR VALUE EDITING ---
  if (currentState == STATE_VALUE_EDIT && isInsideEditing) {
    if (currentMillis - lastStickScrollTime >= STICK_SCROLL_INTERVAL_MS) {
      if (rawTH > 750) { // Throttle pushed UP (Increment)
        lastStickScrollTime = currentMillis;
        triggerSound(13); // Soft tick

        if (currentMainMenu == 1 && currentSubMenu == 1) { // Curves (1 to 7)
          if (curveSettings[currentEditChannel] < 7) curveSettings[currentEditChannel]++;
        }
        else if (currentMainMenu == 1 && currentSubMenu == 2) { // Deadzones (0 to 99)
          if (deadzoneSettings[currentEditChannel] < 99) deadzoneSettings[currentEditChannel]++;
        }
        else if (currentMainMenu == 2 && currentSubMenu == 1) { // Range Preset (1 to 4)
          if (selectedRangePreset < 4) {
            selectedRangePreset++;
            byte spd = (selectedRangePreset == 1) ? 3 : ((selectedRangePreset == 2) ? 2 : 1);
            byte pa  = selectedRangePreset;
            syncAndApplyRadioSettings(spd, pa, selectedRangePreset);
          }
        }
        else if (currentMainMenu == 2 && currentSubMenu == 2) { // Speed (1 to 3)
          if (speedSetting < 3) {
            speedSetting++;
            syncAndApplyRadioSettings(speedSetting, paLevelSetting, getEffectiveRangeLevel());
          }
        }
        else if (currentMainMenu == 2 && currentSubMenu == 3) { // PA Level (1 to 4)
          if (paLevelSetting < 4) {
            paLevelSetting++;
            syncAndApplyRadioSettings(speedSetting, paLevelSetting, getEffectiveRangeLevel());
          }
        }
      }
      else if (rawTH < 270) { // Throttle pushed DOWN (Decrement)
        lastStickScrollTime = currentMillis;
        triggerSound(13); // Soft tick

        if (currentMainMenu == 1 && currentSubMenu == 1) { // Curves (1 to 7)
          if (curveSettings[currentEditChannel] > 1) curveSettings[currentEditChannel]--;
        }
        else if (currentMainMenu == 1 && currentSubMenu == 2) { // Deadzones (0 to 99)
          if (deadzoneSettings[currentEditChannel] > 0) deadzoneSettings[currentEditChannel]--;
        }
        else if (currentMainMenu == 2 && currentSubMenu == 1) { // Range Preset (1 to 4)
          if (selectedRangePreset > 1) {
            selectedRangePreset--;
            byte spd = (selectedRangePreset == 1) ? 3 : ((selectedRangePreset == 2) ? 2 : 1);
            byte pa  = selectedRangePreset;
            syncAndApplyRadioSettings(spd, pa, selectedRangePreset);
          }
        }
        else if (currentMainMenu == 2 && currentSubMenu == 2) { // Speed (1 to 3)
          if (speedSetting > 1) {
            speedSetting--;
            syncAndApplyRadioSettings(speedSetting, paLevelSetting, getEffectiveRangeLevel());
          }
        }
        else if (currentMainMenu == 2 && currentSubMenu == 3) { // PA Level (1 to 4)
          if (paLevelSetting > 1) {
            paLevelSetting--;
            syncAndApplyRadioSettings(speedSetting, paLevelSetting, getEffectiveRangeLevel());
          }
        }
      }
    }
  }

  // --- STICK ACTIVITY DETECTION FOR HOME SCREEN OVERRIDE (15-SECOND INACTIVITY) ---
  bool stickActive = (abs((int)rawYA - 512) > STICK_WAKEUP_THRESHOLD) ||
                     (abs((int)rawPI - 512) > STICK_WAKEUP_THRESHOLD) ||
                     (abs((int)rawRO - 512) > STICK_WAKEUP_THRESHOLD) ||
                     (abs((int)rawTH - 512) > STICK_WAKEUP_THRESHOLD);

  if (stickActive || curSW1 || curSW2) {
    lastStickActivityTime = currentMillis;
    liveStickOverrideActive = true;
  } else {
    if (currentMillis - lastStickActivityTime >= STICK_IDLE_TIMEOUT_MS) {
      liveStickOverrideActive = false;
    }
  }

  // Optional Serial Telemetry Stream
  if (isSerialActive) { 
    if (currentMillis - lastSerialPrint >= SERIAL_PRINT_INTERVAL_MS) { 
      lastSerialPrint = currentMillis;
      Serial.print(F("TH: "));  Serial.print(txData.throttle); Serial.print(F(" | "));
      Serial.print(F("YA: "));  Serial.print(txData.yaw);      Serial.print(F(" | "));
      Serial.print(F("PI: "));  Serial.print(txData.pitch);    Serial.print(F(" | "));
      Serial.print(F("RO: "));  Serial.print(txData.roll);     Serial.print(F(" | "));
      Serial.print(F("SW1: ")); Serial.print(txData.sw1 ? F("HIGH") : F("LOW")); Serial.print(F(" | "));
      Serial.print(F("SW2: ")); Serial.print(txData.sw2 ? F("HIGH") : F("LOW")); Serial.print(F(" | "));
      Serial.print(F("RX_SER: ")); Serial.print(txData.rxSerialActive ? F("ON") : F("OFF")); Serial.print(F(" | "));
      Serial.print(F("SQ: "));  Serial.print(signalQualityPercent); Serial.print(F("% | RNG: "));
      byte effR = getEffectiveRangeLevel();
      if (effR != 0) Serial.print(effR); else Serial.print(F("C"));
      Serial.print(F(" | SPD: ")); Serial.print(speedSetting == 1 ? F("250K") : (speedSetting == 2 ? F("1M") : F("2M")));
      Serial.print(F(" | PWR: ")); Serial.println(paLevelSetting);
    }
  }

  // --- RADIO TRANSMISSION & SIGNAL QUALITY CALCULATOR ---
  bool txSuccess = radio.write(&txData, sizeof(txData));

  // Rolling Packet Delivery Calculator (0-99%)
  lqiSampleCount++;
  if (txSuccess) lqiSuccessCount++;
  if (lqiSampleCount >= LQI_SAMPLE_WINDOW) {
    signalQualityPercent = (lqiSuccessCount * 99) / LQI_SAMPLE_WINDOW;
    lqiSampleCount = 0;
    lqiSuccessCount = 0;
  }

  // --- CONNECTION & FAILSAFE STATE MACHINE ---
  if (txSuccess) {
    if (!isConnected) {
      isConnected = true;
      hasEverConnected = true;
      connectionLostBeepPlayed = false;
      isMenuLostAlertActive = false; // Dismiss any alert on reconnection
      triggerSound(12);              // Receiver Connected Chime
    }
    lastTxSuccessTime = currentMillis;
  } else {
    // Signal dropout threshold: 500ms without ACK
    if (isConnected && (currentMillis - lastTxSuccessTime > 500)) {
      isConnected = false;
      signalQualityPercent = 0;

      // Trigger 5-blink temporary alert for any active screen/menu
      isMenuLostAlertActive = true;
      menuLostAlertStartTime = currentMillis;

      if (!connectionLostBeepPlayed) {
        triggerSound(11); // Signal lost warning
        connectionLostBeepPlayed = true;
      }
    }
  }

  updateDisplay();
  updateBuzzer();
}
