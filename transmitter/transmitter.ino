// ==============================================================================
//                    UNIVERSAL RC TRANSMITTER FIRMWARE - V2
// ==============================================================================
// Hardware Architecture: Arduino Nano / Uno (ATmega328P)
// Display: TM1637 4-Digit 7-Segment Module
// Radio: NRF24L01+ 2.4GHz Transceiver (SPI)
// Audio: Passive/Active Buzzer with Non-Blocking Audio Engine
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
#define PIN_BTN_D4          4       // D4 Pushbutton: Menu navigation & value editor
#define PIN_BTN_D5          5       // D5 Pushbutton: Quick Home, channel select & brightness
#define PIN_SWITCH_1        2       // SW1: 2-Position Auxiliary Toggle Switch
#define PIN_SWITCH_2        3       // SW2: 2-Position Auxiliary Toggle Switch
#define PIN_BUZZER          8       // Buzzer output pin (Tone generation)

#define PIN_ANALOG_THROTTLE A3      // Throttle Stick Potentiometer
#define PIN_ANALOG_YAW      A2      // Yaw Stick Potentiometer
#define PIN_ANALOG_PITCH    A1      // Pitch Stick Potentiometer
#define PIN_ANALOG_ROLL     A0      // Roll Stick Potentiometer

#define PIN_RADIO_CE        9       // NRF24 Chip Enable
#define PIN_RADIO_CSN       10      // NRF24 Chip Select Not

// ==============================================================================
// 2. TIMING & BUTTON CONFIGURATION
// ==============================================================================
#define BTN_HOLD_TIME_MS            650    // Time required to register a Hold/Long-Press (ms)
#define BTN_MULTI_CLICK_WINDOW_MS   360    // Window to detect Double/Triple Clicks (ms)
#define BTN_DEBOUNCE_MS             25     // Noise suppression filter time (ms)

#define IDLE_STANDBY_TIMEOUT_MS     3500   // Idle duration before standby screensaver starts (ms)
#define SEARCH_FALLBACK_TIMEOUT_MS  3500   // Search duration before standalone home screen shows (ms)
#define CONNECT_CONFIRM_HOLD_MS     600    // Solid colon display time upon connection (ms)
#define SERIAL_PRINT_INTERVAL_MS    100    // Telemetry output refresh rate (ms)

// ==============================================================================
// 3. UI DISPLAY STRINGS CONFIGURATION
// Centralized list of all 4-digit labels shown on the TM1637 display.
// Edit these strings directly to customize your user interface labels.
// ==============================================================================
const char STR_BOOT_LOGO[]       = "0__0"; // Startup boot animation logo
const char STR_STATUS_SEARCH[]   = "----"; // Standby status and cold boot search screen
const char STR_STATUS_LOST[]     = "L05t"; // Flashing signal lost warning screen

const char STR_MENU_CHANNELS[]   = "CH5E"; // Main Menu 1: Channel Settings
const char STR_MENU_RADIO[]      = "rAd1"; // Main Menu 2: Radio RF Configuration
const char STR_MENU_ESC_CALIB[]  = "E5CC"; // Main Menu 3: Automatic ESC Calibration
const char STR_MENU_FACTORY[]    = "FAct"; // Main Menu 4: Factory Reset to defaults

const char STR_SUB_LIVE_VIEW[]   = "L1UE"; // Submenu 1: Real-time Live Stick/Switch Monitor
const char STR_SUB_CURVES[]      = "CUrU"; // Submenu 2: Exponential Response Curve Setup
const char STR_SUB_DEADZONE[]    = "dEAd"; // Submenu 3: Center Stick Deadzone Setup
const char STR_SUB_RF_POWER[]    = "P_LE"; // Submenu 4: RF Output Power Level Setup

const char STR_ACTION_DONE[]     = "d0nE"; // Action successfully completed message

// ==============================================================================
// 4. EEPROM MEMORY MAP
// ==============================================================================
#define EE_ADDR_CURVE_BASE  1   // Addresses 1, 2, 3, 4: Curve settings for 4 channels
#define EE_ADDR_DEAD_BASE   5   // Addresses 5, 6, 7, 8: Deadzone settings for 4 channels
#define EE_ADDR_BRIGHT      9   // Address 9: TM1637 display brightness (0 to 7)
#define EE_ADDR_PALEVEL     10  // Address 10: NRF24 Power Amplifier Level (0 to 3)

// ==============================================================================
// 5. DATA STRUCTURES & RADIO PROTOCOL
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

byte curveSettings[4];       // Exponential curve profiles (1: sharp to 7: smooth)
byte deadzoneSettings[4];    // Center stick noise filters (0 to 99)
byte displayBrightness = 3;  // Brightness level (0 to 7)
byte paLevelSetting    = 3;  // RF Power: 0=MIN, 1=LOW, 2=HIGH, 3=MAX

// Connection State Tracking
bool isConnected              = false;
bool hasEverConnected         = false;
unsigned long lastTxSuccessTime = 0;
bool connectionLostBeepPlayed = false;

// Startup Search Tracking
bool isSearching              = true;
unsigned long searchStartTime = 0;
bool waitingAckDisplayClear   = false;
unsigned long connectAckTime  = 0;

// Idle Screensaver Tracking
bool isIdleStandby            = false;
unsigned long lastUserActivityTime = 0;
uint16_t lastRawThrottle      = 0;
bool lastSW1State             = false;
bool lastSW2State             = false;

// Timing variables
unsigned long bootTimer       = 0;
bool isSerialActive           = false;      
unsigned long lastSerialPrint = 0; 

// Button State Machine Tracking
bool d4RawPressed             = false;
bool d4HoldTriggered          = false;
unsigned long d4PressStartTime= 0;
int d4ClickCount              = 0;
unsigned long lastD4ReleaseTime= 0;

bool d5RawPressed             = false;
bool d5HoldTriggered          = false;
unsigned long d5PressStartTime= 0;
int d5ClickCount              = 0;
unsigned long lastD5ReleaseTime= 0;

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
void updateDisplay();
void applyPALevel();
void loadSettingsFromEEPROM();
void saveCurrentStateToEEPROM();
void runAutoEscCalibration();
void triggerFactoryResetMode();

// ==============================================================================
// 7. AUDIO & BUZZER SYSTEM (NON-BLOCKING)
// ==============================================================================
void triggerSound(int soundType) {
  currentSoundType = soundType;
  soundStartTime = millis();
}

void updateBuzzer() {
  unsigned long now = millis();
  unsigned long elapsed = now - soundStartTime;

  switch(currentSoundType) {
    case 0: 
      noTone(PIN_BUZZER); 
      break;

    case 1: // Short Confirmation Pip
      if (elapsed < 30) { tone(PIN_BUZZER, 2000); }
      else if (elapsed < 70) { tone(PIN_BUZZER, 2500); } 
      else if (elapsed < 110) { tone(PIN_BUZZER, 3000); } 
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 2: // Value Decrement / Low Pitch Click
      if (elapsed < 50) { tone(PIN_BUZZER, 4000); }
      else if (elapsed < 100) { noTone(PIN_BUZZER); } 
      else if (elapsed < 150) { tone(PIN_BUZZER, 600); }
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 3: // Value Increment / High Pitch Click
      if (elapsed < 50) { tone(PIN_BUZZER, 600); }
      else if (elapsed < 100) { noTone(PIN_BUZZER); } 
      else if (elapsed < 150) { tone(PIN_BUZZER, 4000); }
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 4: // Navigation Back / Cancel Thud
      if (elapsed < 200) { tone(PIN_BUZZER, 900); }
      else if (elapsed < 400) { tone(PIN_BUZZER, 2500); }
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 5: // Boot Up Melodic Fanfare
      if (elapsed < 100) { tone(PIN_BUZZER, 1047); }    
      else if (elapsed < 200) { tone(PIN_BUZZER, 1319); } 
      else if (elapsed < 300) { tone(PIN_BUZZER, 1568); } 
      else if (elapsed < 450) { tone(PIN_BUZZER, 2093); } 
      else if (elapsed < 650) { tone(PIN_BUZZER, 2637); } 
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 6: // Quick Home Transition Beep
      if (elapsed < 30) { tone(PIN_BUZZER, 2400); }
      else if (elapsed < 60) { noTone(PIN_BUZZER); }     
      else if (elapsed < 90) { tone(PIN_BUZZER, 2400); }  
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 7: // Menu Forward Tick
      if (elapsed < 40) { tone(PIN_BUZZER, 2800); } 
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 8: // EEPROM Save Success Chime
      if (elapsed < 80) { tone(PIN_BUZZER, 900); }      
      else if (elapsed < 120) { noTone(PIN_BUZZER); }    
      else if (elapsed < 220) { tone(PIN_BUZZER, 3500); }
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 9: // Serial Port Activated
      if (elapsed < 40) { tone(PIN_BUZZER, 1200); }
      else if (elapsed < 60) { noTone(PIN_BUZZER); }
      else if (elapsed < 100) { tone(PIN_BUZZER, 2200); }
      else if (elapsed < 120) { noTone(PIN_BUZZER); }
      else if (elapsed < 180) { tone(PIN_BUZZER, 3500); }
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 10: // Serial Port Deactivated
      if (elapsed < 60) { tone(PIN_BUZZER, 3200); }
      else if (elapsed < 100) { noTone(PIN_BUZZER); }
      else if (elapsed < 250) { tone(PIN_BUZZER, 1000); } 
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 11: // Signal Lost Warning Alarm
      if (elapsed < 150) { tone(PIN_BUZZER, 800); }
      else if (elapsed < 300) { tone(PIN_BUZZER, 600); }
      else if (elapsed < 500) { tone(PIN_BUZZER, 400); }
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;

    case 12: // Signal Connected Happy Chime
      if (elapsed < 100) { tone(PIN_BUZZER, 2000); }
      else if (elapsed < 200) { tone(PIN_BUZZER, 3000); }
      else { noTone(PIN_BUZZER); currentSoundType = 0; }
      break;
  }
}

// ==============================================================================
// 8. BUTTON CONTROLLER (REAL-TIME HOLD & MULTI-CLICK ENGINE)
// ==============================================================================
void checkButtons() {
  unsigned long now = millis();
  bool d4Current = !digitalRead(PIN_BTN_D4);
  bool d5Current = !digitalRead(PIN_BTN_D5);

  // ---------- BUTTON D4 PROCESSING ----------
  if (d4Current && !d4RawPressed) {
    d4RawPressed = true;
    d4HoldTriggered = false;
    d4PressStartTime = now;
  }
  else if (d4Current && d4RawPressed) {
    // Check for Hold trigger DURING press (Fast response, no release wait required)
    if (!d4HoldTriggered && (now - d4PressStartTime >= BTN_HOLD_TIME_MS)) {
      d4HoldTriggered = true;
      d4ClickCount = 0; // Cancel pending multi-clicks
      handleD4Action(0, true);
    }
  }
  else if (!d4Current && d4RawPressed) {
    d4RawPressed = false;
    // Register as click only if hold was not already executed
    if (!d4HoldTriggered && (now - d4PressStartTime >= BTN_DEBOUNCE_MS)) {
      d4ClickCount++;
      lastD4ReleaseTime = now;
    }
  }

  // Multi-click execution after time window closes
  if (d4ClickCount > 0 && (now - lastD4ReleaseTime >= BTN_MULTI_CLICK_WINDOW_MS) && !d4RawPressed) {
    handleD4Action(d4ClickCount, false);
    d4ClickCount = 0;
  }

  // ---------- BUTTON D5 PROCESSING ----------
  if (d5Current && !d5RawPressed) {
    d5RawPressed = true;
    d5HoldTriggered = false;
    d5PressStartTime = now;
  }
  else if (d5Current && d5RawPressed) {
    if (!d5HoldTriggered && (now - d5PressStartTime >= BTN_HOLD_TIME_MS)) {
      d5HoldTriggered = true;
      d5ClickCount = 0;
      handleD5Action(0, true);
    }
  }
  else if (!d5Current && d5RawPressed) {
    d5RawPressed = false;
    if (!d5HoldTriggered && (now - d5PressStartTime >= BTN_DEBOUNCE_MS)) {
      d5ClickCount++;
      lastD5ReleaseTime = now;
    }
  }

  if (d5ClickCount > 0 && (now - lastD5ReleaseTime >= BTN_MULTI_CLICK_WINDOW_MS) && !d5RawPressed) {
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

  // Calculate exponential curve factor
  float k = 1.0;
  switch (curveMode) {
    case 1: k = 3.3; break; // Highly aggressive response
    case 2: k = 2.8; break;
    case 3: k = 2.3; break;
    case 4: k = 1.0; break; // Linear 1:1 response
    case 5: k = 0.6; break;
    case 6: k = 0.4; break;
    case 7: k = 0.3; break; // Super smooth cinematic response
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
        case 'r': data_segments[i] = 0x50; break;
        case 't': data_segments[i] = 0x78; break;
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

void updateDisplay() {
  unsigned long now = millis();
  char buf[5];

  if (currentState == STATE_BOOT) {
    displayString(STR_BOOT_LOGO, true);
    return;
  }

  // 1. Cold boot searching screen (Blinks colon until receiver is discovered)
  if (isSearching && (currentState == STATE_HOME_LOOP && currentMainMenu == 0)) {
    if (waitingAckDisplayClear) {
      displayString(STR_STATUS_SEARCH, true); // Solid colon confirms connection established
    } else {
      bool colonBlink = (now % 1000) < 500;
      displayString(STR_STATUS_SEARCH, colonBlink);
    }
    return;
  }

  // 2. Signal lost warning screen (Blinks L05t with alert audio)
  if (hasEverConnected && !isConnected && (currentState == STATE_HOME_LOOP && currentMainMenu == 0)) {
    bool blinkOn = (now % 1000) < 500;
    if (blinkOn) displayString(STR_STATUS_LOST);
    else         displayString("    ");
    return;
  }

  // 3. Idle standby screensaver (Shows solid colon when connected and untouched)
  if (isConnected && isIdleStandby) {
    displayString(STR_STATUS_SEARCH, true);
    return;
  }

  // 4. Standard UI state rendering
  switch (currentState) {
    case STATE_HOME_LOOP:
      if (currentMainMenu == 0) {
        // Live 4-Channel percentage view (Pitch, Roll, Throttle, Yaw)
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

        display.setSegments(infoSegments);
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
             if (currentSubMenu == 0) displayString(STR_SUB_RF_POWER); 
      }
      break;

    case STATE_VALUE_EDIT:
      if (currentMainMenu == 1 && currentSubMenu == 0) { 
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
        sprintf(buf, "c%d %d", currentEditChannel + 1, curveSettings[currentEditChannel]);
        displayString(buf, true);
      }
      else if (currentMainMenu == 1 && currentSubMenu == 2) { 
        sprintf(buf, "d%d%02d", currentEditChannel + 1, deadzoneSettings[currentEditChannel]);
        displayString(buf, true);
      }
      else if (currentMainMenu == 2 && currentSubMenu == 0) { 
        sprintf(buf, "PA_%d", paLevelSetting);
        displayString(buf);
      }
      break;
  }
}

// ==============================================================================
// 11. NAVIGATION & ACTION HANDLERS
// ==============================================================================
void handleD4Action(int clicks, bool isHold) {
  // Dismiss cold search screen immediately on button interaction
  if (isSearching) {
    isSearching = false;
    waitingAckDisplayClear = false;
  }

  if (currentState == STATE_HOME_LOOP) {
    if (isHold) {
      // Reserved for future quick-actions
      return;
    }

    if (clicks == 1) {
      // Single click on Home enters Channels menu directly (Zero lockouts)
      if (currentMainMenu == 0) { 
        currentMainMenu = 1; 
        currentState = STATE_SUB_MENU; 
        currentSubMenu = 0; 
        triggerSound(1); 
      }
      else if (currentMainMenu == 1) { currentState = STATE_SUB_MENU; currentSubMenu = 0; triggerSound(1); }
      else if (currentMainMenu == 2) { currentState = STATE_SUB_MENU; currentSubMenu = 0; triggerSound(1); }
      else if (currentMainMenu == 3) { triggerSound(1); runAutoEscCalibration(); } 
      else if (currentMainMenu == 4) { triggerSound(1); triggerFactoryResetMode(); } 
    }
    else if (clicks == 2) { 
      currentMainMenu = (currentMainMenu + 1) % 5; 
      triggerSound(7); 
    } 
    else if (clicks == 3) { 
      currentMainMenu = (currentMainMenu - 1 + 5) % 5; 
      triggerSound(7); 
    }
  } 
  else if (currentState == STATE_SUB_MENU) {
    if (isHold) { 
      // Responsive hold exits back to Home Loop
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
    else if (currentMainMenu == 1) {
      if (clicks == 2) { currentSubMenu = (currentSubMenu + 1) % 3; triggerSound(7); } 
      else if (clicks == 3) { currentSubMenu = (currentSubMenu - 1 + 3) % 3; triggerSound(7); } 
    }
    else if (currentMainMenu == 2) {
      if (clicks == 2 || clicks == 3) triggerSound(7); 
    }
  } 
  else if (currentState == STATE_VALUE_EDIT) {
    if (isHold) {
      if (isInsideEditing) { 
        // Hold cancels unsaved edit, reloads previous EEPROM value
        isInsideEditing = false;
        loadSettingsFromEEPROM(); 
        triggerSound(4); 
      } 
      else { 
        // Hold exits back to Submenu
        currentState = STATE_SUB_MENU; 
        triggerSound(4); 
      }
      return;
    }

    if (clicks == 1) { 
      if (currentMainMenu == 1 && currentSubMenu == 0) {
        if (currentEditChannel <= 3) { 
          isRawDataMode = !isRawDataMode; 
          triggerSound(1); 
        } 
      } else { 
        if (!isInsideEditing) { 
          isInsideEditing = true; 
          triggerSound(1); // Enter edit mode
        } 
        else { 
          saveCurrentStateToEEPROM(); 
          isInsideEditing = false; 
          triggerSound(8); // Save success chime
        }
      }
    }
    else if (clicks == 2) { 
      if (currentMainMenu == 1 && currentSubMenu == 0) { 
        currentEditChannel = (currentEditChannel + 1) % 6;
        isRawDataMode = false; 
        triggerSound(7);
      } 
      else if (isInsideEditing) { 
        triggerSound(2);
        if (currentMainMenu == 1 && currentSubMenu == 1) { 
          if (curveSettings[currentEditChannel] > 1) curveSettings[currentEditChannel]--;
          else curveSettings[currentEditChannel] = 7;
        }
        else if (currentMainMenu == 1 && currentSubMenu == 2) { 
          if (deadzoneSettings[currentEditChannel] > 0) deadzoneSettings[currentEditChannel]--;
        }
        else if (currentMainMenu == 2 && currentSubMenu == 0) { 
          if (paLevelSetting > 0) paLevelSetting--;
          applyPALevel();
        }
      }
    }
    else if (clicks == 3) { 
      if (currentMainMenu == 1 && currentSubMenu == 0) { 
        currentEditChannel = (currentEditChannel - 1 + 6) % 6;
        isRawDataMode = false; 
        triggerSound(7);
      }
      else if (isInsideEditing) { 
        triggerSound(3);
        if (currentMainMenu == 1 && currentSubMenu == 1) { 
          if (curveSettings[currentEditChannel] < 7) curveSettings[currentEditChannel]++;
          else curveSettings[currentEditChannel] = 1;
        }
        else if (currentMainMenu == 1 && currentSubMenu == 2) { 
          if (deadzoneSettings[currentEditChannel] < 99) deadzoneSettings[currentEditChannel]++;
        }
        else if (currentMainMenu == 2 && currentSubMenu == 0) { 
          if (paLevelSetting < 3) paLevelSetting++;
          applyPALevel();
        }
      }
    }
  }
}

void handleD5Action(int clicks, bool isHold) {
  // Dismiss cold search screen immediately on D5 click
  if (isSearching) {
    isSearching = false;
    waitingAckDisplayClear = false;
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
    triggerSound(2); 
  }
  else if (clicks == 3) { 
    if (displayBrightness < 7) displayBrightness++;
    display.setBrightness(displayBrightness); 
    EEPROM.update(EE_ADDR_BRIGHT, displayBrightness); 
    triggerSound(3); 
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
}

// ==============================================================================
// 12. SPECIAL MODES (ESC CALIBRATION, FACTORY RESET)
// ==============================================================================
void runAutoEscCalibration() {
  // High Throttle Phase with Emergency D5 Abort
  for (int i = 5; i > 0; i--) {
    char frame[5];
    sprintf(frame, "H--%d", i); 
    displayString(frame);

    txData.throttle = 2000; 
    txData.yaw = 1500; 
    txData.pitch = 1500; 
    txData.roll = 1500;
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

  // Low Throttle Phase
  for (int i = 2; i > 0; i--) {
    char frame[5]; 
    sprintf(frame, "L--%d", i);
    displayString(frame);

    txData.throttle = 1000; 
    txData.yaw = 1500; 
    txData.pitch = 1500; 
    txData.roll = 1500;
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
      for(int i = 0; i < 11; i++) EEPROM.write(i, 0xFF); 
      displayString(STR_ACTION_DONE);
      triggerSound(8); 
      delay(1000); 
      loadSettingsFromEEPROM(); 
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
void applyPALevel() {
  switch (paLevelSetting) {
    case 0: radio.setPALevel(RF24_PA_MIN);  break;
    case 1: radio.setPALevel(RF24_PA_LOW);  break;
    case 2: radio.setPALevel(RF24_PA_HIGH); break;
    case 3: radio.setPALevel(RF24_PA_MAX);  break;
  }
}

void loadSettingsFromEEPROM() {
  for(int i = 0; i < 4; i++) {
    curveSettings[i] = EEPROM.read(EE_ADDR_CURVE_BASE + i);
    if (curveSettings[i] > 7 || curveSettings[i] == 0) curveSettings[i] = 4; // Default: Linear

    deadzoneSettings[i] = EEPROM.read(EE_ADDR_DEAD_BASE + i);
    if (deadzoneSettings[i] > 99) deadzoneSettings[i] = 20; // Default: 20
  }

  displayBrightness = EEPROM.read(EE_ADDR_BRIGHT);
  if (displayBrightness > 7) displayBrightness = 3;
  display.setBrightness(displayBrightness);
  
  paLevelSetting = EEPROM.read(EE_ADDR_PALEVEL);
  if (paLevelSetting > 3) paLevelSetting = 3; 
  applyPALevel();
  
  radio.setDataRate(RF24_250KBPS); 
  // Retry delay 2750us (10) with 3 attempts ensures robust ACK packet captures
  radio.setRetries(10, 3); 
}

void saveCurrentStateToEEPROM() {
  for(int i = 0; i < 4; i++) {
    EEPROM.update(EE_ADDR_CURVE_BASE + i, curveSettings[i]);
    EEPROM.update(EE_ADDR_DEAD_BASE + i, deadzoneSettings[i]);
  }
  EEPROM.update(EE_ADDR_PALEVEL, paLevelSetting);
}

void setup() {
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_SWITCH_1, INPUT_PULLUP);
  pinMode(PIN_SWITCH_2, INPUT_PULLUP);
  pinMode(PIN_BTN_D4, INPUT_PULLUP);
  pinMode(PIN_BTN_D5, INPUT_PULLUP);

  display.setBrightness(3);
  displayString(STR_BOOT_LOGO, true);
  
  radio.begin();
  radio.openWritingPipe(RADIO_PIPE_ADDRESS);
  radio.setAutoAck(true);  
  radio.stopListening();

  loadSettingsFromEEPROM(); 
  bootTimer = millis();
  currentState = STATE_BOOT;
  triggerSound(5); // Play boot melody
}

void loop() {
  unsigned long currentMillis = millis();

  // Read raw analog stick values
  uint16_t rawTH = analogRead(PIN_ANALOG_THROTTLE);
  uint16_t rawYA = 1023 - analogRead(PIN_ANALOG_YAW);
  uint16_t rawPI = 1023 - analogRead(PIN_ANALOG_PITCH);
  uint16_t rawRO = analogRead(PIN_ANALOG_ROLL);
  bool curSW1    = !digitalRead(PIN_SWITCH_1);
  bool curSW2    = !digitalRead(PIN_SWITCH_2);

  // Apply deadzones and curves to channels
  txData.throttle = processChannel(rawTH, 0);
  txData.yaw      = processChannel(rawYA, 1);
  txData.pitch    = processChannel(rawPI, 2);
  txData.roll     = processChannel(rawRO, 3);
  txData.sw1      = curSW1;
  txData.sw2      = curSW2;

  // Process non-blocking button state machines
  checkButtons();

  // --- SMART USER ACTIVITY DETECTION ---
  bool userActive = false;

  int dzYaw   = max((int)deadzoneSettings[1], 15);
  int dzPitch = max((int)deadzoneSettings[2], 15);
  int dzRoll  = max((int)deadzoneSettings[3], 15);

  if (abs((int)rawYA - 512) > dzYaw)   userActive = true;
  if (abs((int)rawPI - 512) > dzPitch) userActive = true;
  if (abs((int)rawRO - 512) > dzRoll)  userActive = true;

  if (abs((int)rawTH - (int)lastRawThrottle) > 20) {
    userActive = true;
    lastRawThrottle = rawTH;
  }

  if (curSW1 != lastSW1State) {
    userActive = true;
    lastSW1State = curSW1;
  }
  if (curSW2 != lastSW2State) {
    userActive = true;
    lastSW2State = curSW2;
  }

  if (d4RawPressed || d5RawPressed || d4ClickCount > 0 || d5ClickCount > 0) {
    userActive = true;
  }

  if (userActive) {
    lastUserActivityTime = currentMillis;
    if (isIdleStandby) {
      isIdleStandby = false; // Wake up immediately on interaction
    }
    if (isSearching && !waitingAckDisplayClear) {
      isSearching = false; // Bypass cold search on user interaction
    }
  } else {
    // Search fallback: Drop to standalone home after timeout if untouched
    if (isSearching && !waitingAckDisplayClear && (currentMillis - searchStartTime >= SEARCH_FALLBACK_TIMEOUT_MS)) {
      isSearching = false;
    }

    // Screensaver: Activate when connected and left idle for timeout
    if (isConnected && !isSearching && (currentMillis - lastUserActivityTime >= IDLE_STANDBY_TIMEOUT_MS)) {
      isIdleStandby = true;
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
      Serial.print(F("SW2: ")); Serial.println(txData.sw2 ? F("HIGH") : F("LOW"));
    }
  }

  // --- RADIO TRANSMISSION ---
  bool txSuccess = radio.write(&txData, sizeof(txData));

  // Boot timer completion transition
  if (currentState == STATE_BOOT && (currentMillis - bootTimer >= 1000)) {
    currentState = STATE_HOME_LOOP;
    lastUserActivityTime = currentMillis;
    searchStartTime = currentMillis;

    if (txSuccess) {
      // Receiver was already active: Go directly to Home without searching screen
      isConnected = true;
      hasEverConnected = true;
      isSearching = false;
      waitingAckDisplayClear = false;
    } else {
      isSearching = true;
    }
  }

  // --- CONNECTION & FAILSAFE STATE MACHINE ---
  if (txSuccess) {
    if (!isConnected) {
      isConnected = true;
      hasEverConnected = true;
      connectionLostBeepPlayed = false;
      triggerSound(12); // Found connection chime

      if (isSearching) {
        waitingAckDisplayClear = true;
        connectAckTime = currentMillis;
      }
    }
    lastTxSuccessTime = currentMillis;
  } else {
    // Signal dropout threshold: 500ms without ACK
    if (isConnected && (currentMillis - lastTxSuccessTime > 500)) {
      isConnected = false;
      isIdleStandby = false;
      if (!connectionLostBeepPlayed) {
        triggerSound(11); // Signal lost warning
        connectionLostBeepPlayed = true;
      }
    }
  }

  // Connection confirmation solid colon duration
  if (waitingAckDisplayClear && (currentMillis - connectAckTime >= CONNECT_CONFIRM_HOLD_MS)) {
    waitingAckDisplayClear = false;
    isSearching = false;
  }

  updateDisplay();
  updateBuzzer();
}
