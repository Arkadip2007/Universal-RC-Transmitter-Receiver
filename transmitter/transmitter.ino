#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <TM1637Display.h>
#include <EEPROM.h>

// ================= PINS CONFIGURATION =================
#define CLK_PIN  6       
#define DIO_PIN  7       
#define BTN_D4   4       
#define BTN_D5   5       
#define SW1_PIN  2       
#define SW2_PIN  3       
#define BUZZER   8       

#define PIN_THROTTLE A3
#define PIN_YAW      A2
#define PIN_PITCH    A1
#define PIN_ROLL     A0

// ================= NRF24 SETUP =================
RF24 radio(9, 10);
const byte address[6] = "00001";

struct __attribute__((packed)) Data {
  uint16_t throttle;
  uint16_t yaw;
  uint16_t pitch;
  uint16_t roll;
  bool sw1;
  bool sw2;
};
Data data;

TM1637Display display(CLK_PIN, DIO_PIN);

// ================= EEPROM ADDRESSES =================
#define EE_CURVE_BASE 1  
#define EE_DEAD_BASE  5  
#define EE_BRIGHT     9
#define EE_PALEVEL    10  // PA Level সেভ করার জন্য

// ================= STATE MACHINE DEFINITIONS =================
enum SystemState { BOOT, HOME_LOOP, SUB_MENU, VALUE_EDIT };
SystemState currentState = BOOT;

int currentMainMenu = 0;    // 0:INFO, 1:CH5E, 2:rAd1, 3:E5CC, 4:FAct
int currentSubMenu = 0;
int currentEditChannel = 0; 
bool isInsideEditing = false; 
bool isRawDataMode = false;

// Global Settings Variables
byte curveSettings[4];    
byte deadzoneSettings[4];  
byte displayBrightness = 3;
byte paLevelSetting = 3; // 0=MIN, 1=LOW, 2=HIGH, 3=MAX

// Connection & Searching Tracking
bool isConnected = false;
bool hasEverConnected = false;
unsigned long lastTxSuccessTime = 0;
bool connectionLostBeepPlayed = false;

bool isSearching = true;
unsigned long searchStartTime = 0;
bool waitingAckDisplayClear = false;
unsigned long connectAckTime = 0;

// Idle / Standby Tracking (Screensaver Mode)
bool isIdleStandby = false;
unsigned long lastUserActivityTime = 0;
uint16_t lastRawTH = 0;
bool lastSW1State = false;
bool lastSW2State = false;

// Timing variables
unsigned long lastD4Check = 0;
unsigned long lastD5Check = 0;
int d4ClickCount = 0;
int d5ClickCount = 0;
bool d4Pressed = false;
bool d5Pressed = false;
unsigned long d4PressTime = 0;
unsigned long d5PressTime = 0;
unsigned long bootTimer = 0;

bool isSerialActive = false;      
unsigned long lastSerialPrint = 0; 

// ================= AUDIO ENGINE VARIABLES =================
int currentSoundType = 0;
unsigned long soundStartTime = 0;

// Pre-declaration
void runAutoEscCalibration();
void triggerFactoryResetMode();
void saveCurrentStateToEEPROM();
void loadSettingsFromEEPROM();
void applyPALevel();
void handleD4Action(int clicks, bool longPress, bool quickExit);
void handleD5Action(int clicks, bool longPress, bool quickExit);
void triggerSound(int soundType);
void updateBuzzer();
uint16_t processChannel(uint16_t rawVal, byte chIndex);
void displayString(const char* str, bool showColon = false);

// ================= AUDIO BUZZER ENGINE =================
void triggerSound(int soundType) {
  currentSoundType = soundType;
  soundStartTime = millis();
}

void updateBuzzer() {
  unsigned long now = millis();
  unsigned long elapsed = now - soundStartTime;

  switch(currentSoundType) {
    case 0: noTone(BUZZER); break;
    case 1: 
      if (elapsed < 30) { tone(BUZZER, 2000); }
      else if (elapsed < 70) { tone(BUZZER, 2500); } 
      else if (elapsed < 110) { tone(BUZZER, 3000); } 
      else { noTone(BUZZER); currentSoundType = 0; }
      break;
    case 2: 
      if (elapsed < 50) { tone(BUZZER, 4000); }
      else if (elapsed < 100) { noTone(BUZZER); } 
      else if (elapsed < 150) { tone(BUZZER, 600); }
      else { noTone(BUZZER); currentSoundType = 0; }
      break;
    case 3: 
      if (elapsed < 50) { tone(BUZZER, 600); }
      else if (elapsed < 100) { noTone(BUZZER); } 
      else if (elapsed < 150) { tone(BUZZER, 4000); }
      else { noTone(BUZZER); currentSoundType = 0; }
      break;
    case 4: 
      if (elapsed < 200) { tone(BUZZER, 900); }
      else if (elapsed < 400) { tone(BUZZER, 2500); }
      else { noTone(BUZZER); currentSoundType = 0; }
      break;
    case 5: 
      if (elapsed < 100) { tone(BUZZER, 1047); }    
      else if (elapsed < 200) { tone(BUZZER, 1319); } 
      else if (elapsed < 300) { tone(BUZZER, 1568); } 
      else if (elapsed < 450) { tone(BUZZER, 2093); } 
      else if (elapsed < 650) { tone(BUZZER, 2637); } 
      else { noTone(BUZZER); currentSoundType = 0; }
      break;
    case 6: 
      if (elapsed < 30) { tone(BUZZER, 2400); }
      else if (elapsed < 60) { noTone(BUZZER); }     
      else if (elapsed < 90) { tone(BUZZER, 2400); }  
      else { noTone(BUZZER); currentSoundType = 0; }
      break;
    case 7: 
      if (elapsed < 40) { tone(BUZZER, 2800); } 
      else { noTone(BUZZER); currentSoundType = 0; }
      break;
    case 8: 
      if (elapsed < 80) { tone(BUZZER, 900); }      
      else if (elapsed < 120) { noTone(BUZZER); }    
      else if (elapsed < 220) { tone(BUZZER, 3500); }
      else { noTone(BUZZER); currentSoundType = 0; }
      break;
    case 9: 
      if (elapsed < 40) { tone(BUZZER, 1200); }
      else if (elapsed < 60) { noTone(BUZZER); }
      else if (elapsed < 100) { tone(BUZZER, 2200); }
      else if (elapsed < 120) { noTone(BUZZER); }
      else if (elapsed < 180) { tone(BUZZER, 3500); }
      else { noTone(BUZZER); currentSoundType = 0; }
      break;
    case 10: 
      if (elapsed < 60) { tone(BUZZER, 3200); }
      else if (elapsed < 100) { noTone(BUZZER); }
      else if (elapsed < 250) { tone(BUZZER, 1000); } 
      else { noTone(BUZZER); currentSoundType = 0; }
      break;
    case 11: // LOST CONNECTION WARNING SOUND
      if (elapsed < 150) { tone(BUZZER, 800); }
      else if (elapsed < 300) { tone(BUZZER, 600); }
      else if (elapsed < 500) { tone(BUZZER, 400); }
      else { noTone(BUZZER); currentSoundType = 0; }
      break;
    case 12: // FOUND CONNECTION SOUND
      if (elapsed < 100) { tone(BUZZER, 2000); }
      else if (elapsed < 200) { tone(BUZZER, 3000); }
      else { noTone(BUZZER); currentSoundType = 0; }
      break;
  }
}

// ================= BUTTON DEBOUNCE =================
void checkButtons() {
  unsigned long currentTime = millis();
  bool d4State = !digitalRead(BTN_D4);
  bool d5State = !digitalRead(BTN_D5);

  if (d4State && !d4Pressed) { 
    d4Pressed = true; 
    d4PressTime = currentTime; 
  } 
  else if (!d4State && d4Pressed) {
    d4Pressed = false;
    unsigned long pressDuration = currentTime - d4PressTime;
    if (pressDuration >= 1000) { handleD4Action(0, true, false); d4ClickCount = 0; } 
    else { d4ClickCount++; lastD4Check = currentTime; }
  }

  if (d4ClickCount > 0 && (currentTime - lastD4Check >= 350) && !d4Pressed) {
    handleD4Action(d4ClickCount, false, false);
    d4ClickCount = 0;
  }

  if (d5State && !d5Pressed) { 
    d5Pressed = true; 
    d5PressTime = currentTime; 
  } 
  else if (!d5State && d5Pressed) {
    d5Pressed = false;
    unsigned long pressDuration = currentTime - d5PressTime;
    if (pressDuration >= 1000) { handleD5Action(0, true, false); d5ClickCount = 0; } 
    else { d5ClickCount++; lastD5Check = currentTime; }
  }

  if (d5ClickCount > 0 && (currentTime - lastD5Check >= 700) && !d5Pressed) {
    handleD5Action(d5ClickCount, false, false);
    d5ClickCount = 0;
  }
}

// ================= FIXED DEADZONE & CURVE ENGINE =================
uint16_t processChannel(uint16_t rawVal, byte chIndex) {
  byte curveMode = curveSettings[chIndex];
  byte dz = deadzoneSettings[chIndex];
  
  int filteredRaw = rawVal;
  if (abs((int)rawVal - 512) <= (int)dz) {
    filteredRaw = 512;
  }

  float k = 1.0;
  switch (curveMode) {
    case 1: k = 3.3; break;
    case 2: k = 2.8; break;
    case 3: k = 2.3; break;
    case 4: k = 1.0; break;
    case 5: k = 0.6; break;
    case 6: k = 0.4; break;
    case 7: k = 0.3; break;
  }

  float normX = (float)filteredRaw / 1023.0;
  float y = 1023.0 * pow(normX, k);
  if (y < 0.0) y = 0.0;
  if (y > 1023.0) y = 1023.0;

  return map((int)y, 0, 1023, 1000, 2000);
}

// ================= DISPLAY ROUTINES =================
void displayString(const char* str, bool showColon = false) {
  uint8_t data_segments[4] = {0, 0, 0, 0};
  for (int i = 0; i < 4; i++) {
    char c = str[i];
    if (c == '\0') break;
    if (c >= '0' && c <= '9') data_segments[i] = display.encodeDigit(c - '0');
    else if (c >= 'A' && c <= 'Z') {
      switch(c) {
        case 'A': data_segments[i] = 0x77; break; case 'C': data_segments[i] = 0x39; break;
        case 'E': data_segments[i] = 0x79; break; case 'F': data_segments[i] = 0x71; break;
        case 'H': data_segments[i] = 0x76; break; case 'L': data_segments[i] = 0x38; break;
        case 'P': data_segments[i] = 0x73; break; case 'U': data_segments[i] = 0x3E; break;
        default:  data_segments[i] = 0x00;
      }
    } else if (c >= 'a' && c <= 'z') {
      switch(c) {
        case 'c': data_segments[i] = 0x58; break; case 'd': data_segments[i] = 0x5E; break;
        case 'h': data_segments[i] = 0x74; break; case 'n': data_segments[i] = 0x54; break;
        case 'o': data_segments[i] = 0x5C; break; case 'r': data_segments[i] = 0x50; break;
        case 't': data_segments[i] = 0x78; break;
        default:  data_segments[i] = 0x00;
      }
    } else if (c == '-') data_segments[i] = 0x40;
      else if (c == '_') data_segments[i] = 0x08;
      else if (c == ' ') data_segments[i] = 0x00;
      else data_segments[i] = 0x00;
  }
  if (showColon) data_segments[1] |= 0x80;
  display.setSegments(data_segments);
}

// ================= MAIN UI LOGIC ENGINE =================
void updateDisplay() {
  unsigned long curTime = millis();
  char buf[5];

  if (currentState == BOOT) {
    displayString("0__0", true);
    return;
  }

  // ১. সার্চিং স্ক্রিন: শুরুতে রিসিভারকে খোঁজার সময় (কোলন ব্লিঙ্ক করবে)
  // এটি শুধুমাত্র হোম স্ক্রিনে (0) থাকাকালীন দেখাবে, ইউজার সেটিংসে গেলে কোনো বাধা দেবে না
  if (isSearching && (currentState == HOME_LOOP && currentMainMenu == 0)) {
    if (waitingAckDisplayClear) {
      // কানেক্ট হয়ে গেছে: কোলন ব্লিঙ্ক বন্ধ হয়ে স্থির (Solid) থাকবে
      displayString("----", true);
    } else {
      // এখনও কানেক্ট হয়নি: কোলন ব্লিঙ্ক করবে
      bool colonBlink = (curTime % 1000) < 500;
      displayString("----", colonBlink);
    }
    return;
  }

  // ২. একবার কানেক্ট হওয়ার পর যদি সিগন্যাল সম্পূর্ণ হারিয়ে যায় (L05t)
  if (hasEverConnected && !isConnected && (currentState == HOME_LOOP && currentMainMenu == 0)) {
    bool blinkOn = (curTime % 1000) < 500;
    if (blinkOn) displayString("L05t");
    else displayString("    ");
    return;
  }

  // ৩. আইডল / স্ট্যান্ডবাই মোড (Screensaver Style):
  // শুধুমাত্র কানেক্টেড অবস্থায় যখন ৩.৫ সেকেন্ড রিমোটে কোনো হাত দেওয়া হচ্ছে না
  if (isConnected && isIdleStandby) {
    displayString("----", true); // স্থির কোলন সহ পারফেক্ট কানেকশন স্ট্যাটাস
    return;
  }

  // ৪. স্বাভাবিক UI ডিসপ্লে
  switch (currentState) {
    case HOME_LOOP:
      if (currentMainMenu == 0) {
        // লাইভ ডাটা পার্সেন্টেজ (রিসিভার ছাড়াও ট্রান্সমিটার এককভাবে কাজ করবে)
        uint16_t pValue = data.pitch;
        uint16_t rValue = data.roll;
        uint16_t tValue = data.throttle;
        uint16_t yValue = data.yaw;

        int pPct = map(pValue, 1000, 2000, 0, 99);
        int rPct = map(rValue, 1000, 2000, 0, 99);
        int tPct = map(tValue, 1000, 2000, 0, 99);
        int yPct = map(yValue, 1000, 2000, 0, 99);

        uint8_t infoSegments[4];
        infoSegments[0] = display.encodeDigit(pPct / 10);
        infoSegments[1] = display.encodeDigit(rPct / 10);
        infoSegments[2] = display.encodeDigit(tPct / 10);
        infoSegments[3] = display.encodeDigit(yPct / 10);

        bool blinkOn = (curTime % 500) < 250;
        if (!digitalRead(SW1_PIN) && blinkOn) { infoSegments[2] = 0x00; infoSegments[3] = 0x00; }
        if (!digitalRead(SW2_PIN) && blinkOn) { infoSegments[0] = 0x00; infoSegments[1] = 0x00; }

        display.setSegments(infoSegments);
      }
      else if (currentMainMenu == 1) displayString("CH5E");
      else if (currentMainMenu == 2) displayString("rAd1"); 
      else if (currentMainMenu == 3) displayString("E5CC"); 
      else if (currentMainMenu == 4) displayString("FAct"); 
      break;

    case SUB_MENU:
      if (currentMainMenu == 1) { 
             if (currentSubMenu == 0) displayString("L1UE");
        else if (currentSubMenu == 1) displayString("CUrU"); 
        else if (currentSubMenu == 2) displayString("dEAd"); 
      }
      else if (currentMainMenu == 2) {
             if (currentSubMenu == 0) displayString("P_LE"); 
      }
      break;

    case VALUE_EDIT:
      if (currentMainMenu == 1 && currentSubMenu == 0) { 
        int rawVal = 0;
        int processedValue = 0; int percentage = 0;
        
        if (currentEditChannel == 0) rawVal = analogRead(PIN_THROTTLE);
        else if (currentEditChannel == 1) rawVal = 1023 - analogRead(PIN_YAW);
        else if (currentEditChannel == 2) rawVal = 1023 - analogRead(PIN_PITCH);
        else if (currentEditChannel == 3) rawVal = analogRead(PIN_ROLL);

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
          else if (currentEditChannel == 4) displayString(!digitalRead(SW1_PIN) ? "d21h" : "d20L");
          else if (currentEditChannel == 5) displayString(!digitalRead(SW2_PIN) ? "d31h" : "d30L");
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

// ================= ACTION HANDLERS =================
void handleD4Action(int clicks, bool longPress, bool quickExit) {
  // যদি সার্চিং মোড চালু থাকে, যেকোনো বাটন চাপলেই সার্চিং তৎক্ষণাৎ বন্ধ হয়ে মেনু রেডি হবে
  if (isSearching) {
    isSearching = false;
    waitingAckDisplayClear = false;
  }

  if (currentState == HOME_LOOP) {
    if (clicks == 1) {
      // হোম স্ক্রিনে ১ বার ক্লিক করলে পরের মেনু CH5E তে সরাসরি ঢুকবে, কোনোভাবেই আটকে থাকবে না!
      if (currentMainMenu == 0) { 
        currentMainMenu = 1; 
        currentState = SUB_MENU; 
        currentSubMenu = 0; 
        triggerSound(1); 
      }
      else if (currentMainMenu == 1) { currentState = SUB_MENU; currentSubMenu = 0; triggerSound(1); }
      else if (currentMainMenu == 2) { currentState = SUB_MENU; currentSubMenu = 0; triggerSound(1); }
      else if (currentMainMenu == 3) { triggerSound(1); runAutoEscCalibration(); } 
      else if (currentMainMenu == 4) { triggerSound(1); triggerFactoryResetMode(); } 
    }
    else if (clicks == 2) { currentMainMenu = (currentMainMenu + 1) % 5; triggerSound(7); } 
    else if (clicks == 3) { currentMainMenu = (currentMainMenu - 1 + 5) % 5; triggerSound(7); }
  } 
  else if (currentState == SUB_MENU) {
    if (longPress) { currentState = HOME_LOOP; triggerSound(4); } 
    else if (clicks == 1) { 
      currentState = VALUE_EDIT; currentEditChannel = 0;
      isInsideEditing = false; isRawDataMode = false; triggerSound(1); 
    }
    else if (currentMainMenu == 1) {
      if (clicks == 2) { currentSubMenu = (currentSubMenu + 1) % 3; triggerSound(7); } 
      else if (clicks == 3) { currentSubMenu = (currentSubMenu - 1 + 3) % 3; triggerSound(7); } 
    }
    else if (currentMainMenu == 2) {
      if (clicks == 2 || clicks == 3) triggerSound(7); 
    }
  } 
  else if (currentState == VALUE_EDIT) {
    if (longPress) {
      if (isInsideEditing) { 
        isInsideEditing = false;
        loadSettingsFromEEPROM(); triggerSound(4); 
      } 
      else { currentState = SUB_MENU; triggerSound(4); }
      return;
    }

    if (clicks == 1) { 
      if (currentMainMenu == 1 && currentSubMenu == 0) {
        if (currentEditChannel <= 3) { isRawDataMode = !isRawDataMode; triggerSound(1); } 
      } else { 
        if (!isInsideEditing) { isInsideEditing = true; triggerSound(1); } 
        else { saveCurrentStateToEEPROM(); isInsideEditing = false; triggerSound(8); }
      }
    }
    else if (clicks == 2) { 
      if (currentMainMenu == 1 && currentSubMenu == 0) { 
        currentEditChannel = (currentEditChannel + 1) % 6;
        isRawDataMode = false; triggerSound(7);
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
        isRawDataMode = false; triggerSound(7);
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

void handleD5Action(int clicks, bool longPress, bool quickExit) {
  // যদি সার্চিং মোড চালু থাকে, D5 চাপলে সরাসরি সার্চিং বাতিল হয়ে হোম স্ক্রিনে আসবে
  if (isSearching) {
    isSearching = false;
    waitingAckDisplayClear = false;
  }

  if (currentState == VALUE_EDIT && clicks == 1 && currentMainMenu == 1 && currentSubMenu > 0 && !isInsideEditing) {
    currentEditChannel = (currentEditChannel + 1) % 4;
    triggerSound(6); return; 
  }
  
  if (currentState == VALUE_EDIT && clicks == 1) { 
    isInsideEditing = false; loadSettingsFromEEPROM();
    currentState = HOME_LOOP; triggerSound(4); return; 
  }

  if (clicks == 1) {
    if (currentState != BOOT) { 
      currentState = HOME_LOOP; 
      currentMainMenu = 0; // যেখান থেকেই হোক সরাসরি মেন হোমে ফেরত
      triggerSound(6); 
    } 
  }
  else if (clicks == 2) { 
    if (displayBrightness > 0) displayBrightness--;
    display.setBrightness(displayBrightness); 
    EEPROM.update(EE_BRIGHT, displayBrightness); 
    triggerSound(2); 
  }
  else if (clicks == 3) { 
    if (displayBrightness < 7) displayBrightness++;
    display.setBrightness(displayBrightness); 
    EEPROM.update(EE_BRIGHT, displayBrightness); 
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

// ================= SPECIAL SEQUENCES =================
void runAutoEscCalibration() {
  for (int i = 5; i > 0; i--) {
    char frame[5];
    sprintf(frame, "H--%d", i); displayString(frame);
    data.throttle = 2000; data.yaw = 1500; data.pitch = 1500; data.roll = 1500;
    radio.write(&data, sizeof(data)); triggerSound(1); delay(1000);
  }
  for (int i = 2; i > 0; i--) {
    char frame[5]; sprintf(frame, "L--%d", i);
    displayString(frame);
    data.throttle = 1000; data.yaw = 1500; data.pitch = 1500; data.roll = 1500;
    radio.write(&data, sizeof(data)); triggerSound(4); delay(1000);
  }
  currentState = HOME_LOOP;
}

void triggerFactoryResetMode() {
  unsigned long start = millis();
  while(millis() - start < 5000) {
    int remaining = 5 - ((millis() - start) / 1000);
    char f[5]; sprintf(f, "%d__t", remaining); displayString(f);
    if ((millis() - start) % 1000 < 50) { triggerSound(1); }
    if (!digitalRead(BTN_D4)) { 
      for(int i=0; i<11; i++) EEPROM.write(i, 0xFF); 
      displayString("d0nE");
      triggerSound(8); delay(1000); loadSettingsFromEEPROM(); break;
    }
    if (!digitalRead(BTN_D5)) { triggerSound(4); break; } 
    updateBuzzer(); delay(10);
  }
  currentState = HOME_LOOP;
}

// ================= DATA MEMORY SAVE & RETRIEVAL =================
void applyPALevel() {
  switch (paLevelSetting) {
    case 0: radio.setPALevel(RF24_PA_MIN); break;
    case 1: radio.setPALevel(RF24_PA_LOW); break;
    case 2: radio.setPALevel(RF24_PA_HIGH); break;
    case 3: radio.setPALevel(RF24_PA_MAX); break;
  }
}

void loadSettingsFromEEPROM() {
  for(int i=0; i<4; i++) {
    curveSettings[i] = EEPROM.read(EE_CURVE_BASE + i);
    if (curveSettings[i] > 7 || curveSettings[i] == 0) curveSettings[i] = 4; 
    deadzoneSettings[i] = EEPROM.read(EE_DEAD_BASE + i);
    if (deadzoneSettings[i] > 99) deadzoneSettings[i] = 20; 
  }
  displayBrightness = EEPROM.read(EE_BRIGHT);
  if (displayBrightness > 7) displayBrightness = 3;
  display.setBrightness(displayBrightness);
  
  paLevelSetting = EEPROM.read(EE_PALEVEL);
  if (paLevelSetting > 3) paLevelSetting = 3; 
  applyPALevel();
  
  radio.setDataRate(RF24_250KBPS); 
  // ২৫০kbps এর জন্য nRF24L01 ডাটাশিট অনুযায়ী রিট্রাই ডিলে ২৭৫০us (১০), ৩ বার চেষ্টা
  radio.setRetries(10, 3); 
}

void saveCurrentStateToEEPROM() {
  for(int i=0; i<4; i++) {
    EEPROM.update(EE_CURVE_BASE + i, curveSettings[i]);
    EEPROM.update(EE_DEAD_BASE + i, deadzoneSettings[i]);
  }
  EEPROM.update(EE_PALEVEL, paLevelSetting);
}

// ================= ARDUINO SETUP =================
void setup() {
  pinMode(BUZZER, OUTPUT);
  digitalWrite(BUZZER, LOW);
  pinMode(SW1_PIN, INPUT_PULLUP);
  pinMode(SW2_PIN, INPUT_PULLUP);
  pinMode(BTN_D4, INPUT_PULLUP);
  pinMode(BTN_D5, INPUT_PULLUP);

  display.setBrightness(3);
  displayString("0__0", true);
  
  radio.begin();
  radio.openWritingPipe(address);
  radio.setAutoAck(true);  
  radio.stopListening();

  loadSettingsFromEEPROM(); 
  bootTimer = millis();
  currentState = BOOT;
  triggerSound(5);
}

// ================= CORE LOOP =================
void loop() {
  unsigned long currentMillis = millis();

  uint16_t rawTH = analogRead(PIN_THROTTLE);
  uint16_t rawYA = 1023 - analogRead(PIN_YAW);
  uint16_t rawPI = 1023 - analogRead(PIN_PITCH);
  uint16_t rawRO = analogRead(PIN_ROLL);
  bool curSW1 = !digitalRead(SW1_PIN);
  bool curSW2 = !digitalRead(SW2_PIN);

  data.throttle = processChannel(rawTH, 0);
  data.yaw      = processChannel(rawYA, 1);
  data.pitch    = processChannel(rawPI, 2);
  data.roll     = processChannel(rawRO, 3);
  data.sw1 = curSW1;
  data.sw2 = curSW2;

  // বাটন প্রেস হ্যান্ডলার
  checkButtons();

  // --- স্মার্ট অ্যাক্টিভিটি ডিটেকশন (নয়েজ ফিল্টারিং সহ) ---
  bool userActive = false;

  // জয়স্টিকগুলোর সেন্টারিং ডেডজোন চেক (সস্তা জয়স্টিকের নয়েজ ফিল্টারের জন্য মিনিমাম ১৫)
  int dzYaw   = max((int)deadzoneSettings[1], 15);
  int dzPitch = max((int)deadzoneSettings[2], 15);
  int dzRoll  = max((int)deadzoneSettings[3], 15);

  if (abs((int)rawYA - 512) > dzYaw)   userActive = true;
  if (abs((int)rawPI - 512) > dzPitch) userActive = true;
  if (abs((int)rawRO - 512) > dzRoll)  userActive = true;

  // থ্রটল স্টিক যদি নাড়ানো হয় (২০ কাউন্ট এর বেশি পরিবর্তন হলে)
  if (abs((int)rawTH - (int)lastRawTH) > 20) {
    userActive = true;
    lastRawTH = rawTH;
  }

  // সুইচ পরিবর্তন হলে
  if (curSW1 != lastSW1State) {
    userActive = true;
    lastSW1State = curSW1;
  }
  if (curSW2 != lastSW2State) {
    userActive = true;
    lastSW2State = curSW2;
  }

  // বাটন চাপা হলে
  if (d4Pressed || d5Pressed || d4ClickCount > 0 || d5ClickCount > 0) {
    userActive = true;
  }

  // ব্যবহারকারী কিছু স্পর্শ করলে বা নাড়ালে
  if (userActive) {
    lastUserActivityTime = currentMillis;
    if (isIdleStandby) {
      isIdleStandby = false; // সঙ্গে সঙ্গে আগের স্ক্রিনে ফেরত
    }
    // ইউজার যদি কোনো স্টিক বা বাটন ছোঁয়, সার্চিং স্ক্রিন সাথে সাথে বন্ধ হয়ে লাইভ ডাটা ওপেন হবে!
    if (isSearching && !waitingAckDisplayClear) {
      isSearching = false;
    }
  } else {
    // ফেইলসেফ ১: রিসিভার না থাকলেও সর্বোচ্চ ৩.৫ সেকেন্ড পর স্বয়ংক্রিয়ভাবে সার্চিং শেষ হয়ে হোম স্ক্রিনে চলে আসবে
    if (isSearching && !waitingAckDisplayClear && (currentMillis - searchStartTime >= 3500)) {
      isSearching = false;
    }

    // স্ক্রিনসেভার শুধুমাত্র তখনই চালু হবে যখন ড্রোন কানেক্টেড থাকবে এবং ৩.৫ সেকেন্ড কোনো হাত দেওয়া হবে না
    if (isConnected && !isSearching && (currentMillis - lastUserActivityTime >= 3500)) {
      isIdleStandby = true;
    }
  }

  if (isSerialActive) { 
    if (currentMillis - lastSerialPrint >= 100) { 
      lastSerialPrint = currentMillis;
      Serial.print("TH: ");  Serial.print(data.throttle); Serial.print(" | ");
      Serial.print("YA: ");  Serial.print(data.yaw);      Serial.print(" | ");
      Serial.print("PI: ");  Serial.print(data.pitch);    Serial.print(" | ");
      Serial.print("RO: ");  Serial.print(data.roll);     Serial.print(" | ");
      Serial.print("SW1: "); Serial.print(data.sw1 ? "HIGH" : "LOW"); Serial.print(" | ");
      Serial.print("SW2: "); Serial.println(data.sw2 ? "HIGH" : "LOW");
    }
  }

  // --- TRANSMISSION ---
  bool txSuccess = radio.write(&data, sizeof(data));

  // বুট শেষ হলে স্টেট আপডেট
  if (currentState == BOOT && (currentMillis - bootTimer >= 1000)) {
    currentState = HOME_LOOP;
    lastUserActivityTime = currentMillis;
    searchStartTime = currentMillis;
    if (txSuccess) {
      // রিসিভার আগে থেকেই অন থাকলে সরাসরি কানেক্টেড, কোনো সার্চিং স্ক্রিন আসবেই না!
      isConnected = true;
      hasEverConnected = true;
      isSearching = false;
      waitingAckDisplayClear = false;
    } else {
      isSearching = true;
    }
  }

  // --- কানেকশন ও ট্র্যাকিং লজিক ---
  if (txSuccess) {
    if (!isConnected) {
      isConnected = true;
      hasEverConnected = true;
      connectionLostBeepPlayed = false;
      triggerSound(12); // কানেকশন পাওয়ার সুর

      if (isSearching) {
        waitingAckDisplayClear = true;
        connectAckTime = currentMillis;
      }
    }
    lastTxSuccessTime = currentMillis;
  } else {
    // ৫০০ মিলি-সেকেন্ড কোনো ACK প্যাকেট না পেলে সিগন্যাল লস্ট
    if (isConnected && (currentMillis - lastTxSuccessTime > 500)) {
      isConnected = false;
      isIdleStandby = false; // সিগন্যাল হারালে স্ট্যান্ডবাই অফ হয়ে L05t ব্লিংক করবে
      if (!connectionLostBeepPlayed) {
        triggerSound(11); // সিগন্যাল লস্ট অ্যালার্ম
        connectionLostBeepPlayed = true;
      }
    }
  }

  // কানেক্ট হওয়ার পর স্থির কোলনটি ৬০০ms দেখিয়ে স্বাভাবিক স্ক্রিনে ফিরে যাওয়া
  if (waitingAckDisplayClear && (currentMillis - connectAckTime >= 600)) {
    waitingAckDisplayClear = false;
    isSearching = false;
  }

  updateDisplay();
  updateBuzzer();
}