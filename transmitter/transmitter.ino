#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <TM1637Display.h>
#include <EEPROM.h>

// ================= PINS CONFIGURATION =================
#define CLK_PIN  6       // TM1637 CLK
#define DIO_PIN  7       // TM1637 DIO
#define BTN_D4   4       // Menu / Select Button
#define BTN_D5   5       // Home / Brightness Button
#define SW1_PIN  2       // Digital Switch 1
#define SW2_PIN  3       // Digital Switch 2
#define BUZZER   8       

// Custom Audio Buzzer Pin

// Analog Pins
#define PIN_THROTTLE A3
#define PIN_YAW      A2
#define PIN_PITCH    A1
#define PIN_ROLL     A0

// ================= NRF24 SETUP =================
RF24 radio(9, 10);
// CE=9, CSN=10
const byte address[6] = "00001";

struct Data {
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
#define EE_CURVE_BASE 1  // Address 1, 2, 3, 4
#define EE_DEAD_BASE  5  // Address 5, 6, 7, 8
#define EE_BRIGHT     9

// ================= STATE MACHINE DEFINITIONS =================
enum SystemState { BOOT, CONNECTING, HOME_LOOP, SUB_MENU, VALUE_EDIT };
SystemState currentState = BOOT;

int currentMainMenu = 0;    // 0:INFO, 1:CH5E, 2:E5CC, 3:FAct (৪টি মেনু সাইকেল)
int currentSubMenu = 0;
// 0:L1uE, 1:CUrU, 2:dEAd
int currentEditChannel = 0; // 0=TH, 1=YA, 2=PI, 3=RO
bool isInsideEditing = false; 
bool isRawDataMode = false;
// Global Settings Variables
byte curveSettings[4];    
byte deadzoneSettings[4];  
byte displayBrightness = 3;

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
unsigned long connTimer = 0;
bool colonState = false;
unsigned long lastColonBlink = 0;
// Signal Drop Check Variables

// সিরিয়াল পোর্ট ট্র্যাকিং ও নন-ব্লকিং প্রিন্টের গ্লোবাল ভেরিয়েবল
bool isSerialActive = false;      // ফিক্স ১: হার্ডওয়্যার বাগ এড়ানোর আসল ট্র্যাকিং ফ্ল্যাগ
unsigned long lastSerialPrint = 0; // ফিক্স ২: ডিলে ছাড়া ডাটা রিফ্রেশ করার টাইমার

// ================= NEW NON-BLOCKING AUDIO ENGINE VARIABLES =================
int currentSoundType = 0;
unsigned long soundStartTime = 0;
int soundStateStep = 0;
bool soundInitialized = false; 

// Pre-declaration
void runAutoEscCalibration();
void triggerFactoryResetMode();
void saveCurrentStateToEEPROM();
void loadSettingsFromEEPROM();
void handleD4Action(int clicks, bool longPress, bool quickExit);
void handleD5Action(int clicks, bool longPress, bool quickExit);
void triggerSound(int soundType);
void updateBuzzer();
uint16_t processChannel(uint16_t rawVal, byte chIndex);

// ================= NEW AUDIO BUZZER ENGINE =================
void triggerSound(int soundType) {
  currentSoundType = soundType;
  soundStartTime = millis();
  soundStateStep = 0;
  soundInitialized = false;
}

void updateBuzzer() {
  unsigned long now = millis();
  unsigned long elapsed = now - soundStartTime;

  switch(currentSoundType) {
    case 0: // No sound
      noTone(BUZZER);
      break;

    case 1: // D4 Single Click (3-step rising resonance tone)
      if (elapsed < 30) { tone(BUZZER, 2000); }
      else if (elapsed < 70) { tone(BUZZER, 2500); } // 40ms delay effect
      else if (elapsed < 110) { tone(BUZZER, 3000); } // 40ms delay effect
      else { noTone(BUZZER); currentSoundType = 0; }
      break;

    case 2: // Value & Brightness DECREASE (High to Low - টাইমিং বাড়ানো হলো)
      if (elapsed < 50) { tone(BUZZER, 4000); }
      else if (elapsed < 100) { noTone(BUZZER); } // 50ms গ্যাপ
      else if (elapsed < 150) { tone(BUZZER, 600); }
      else { noTone(BUZZER); currentSoundType = 0; }
      break;

    case 3: // Value & Brightness INCREASE (Low to High - টাইমিং বাড়ানো হলো)
      if (elapsed < 50) { tone(BUZZER, 600); }
      else if (elapsed < 100) { noTone(BUZZER); } // 50ms গ্যাপ
      else if (elapsed < 150) { tone(BUZZER, 4000); }
      else { noTone(BUZZER); currentSoundType = 0; }
      break;

    case 4: // D4 Hold Click / Long Press (Continuous Heavy to Sharp Alert)
      if (elapsed < 200) { tone(BUZZER, 900); }
      else if (elapsed < 400) { tone(BUZZER, 2500); }
      else { noTone(BUZZER); currentSoundType = 0; }
      break;

    case 5: // PREMIUM STARTING BOOT THEME (A short 5-step melody song)
      if (elapsed < 100) { tone(BUZZER, 1047); }    // Note C6
      else if (elapsed < 200) { tone(BUZZER, 1319); } // Note E6
      else if (elapsed < 300) { tone(BUZZER, 1568); } // Note G6
      else if (elapsed < 450) { tone(BUZZER, 2093); } // Note C7 (High Peak)
      else if (elapsed < 650) { tone(BUZZER, 2637); } // Note E7 Sustained
      else { noTone(BUZZER); currentSoundType = 0; }
      break;

    case 6: // D5 Single Click (Double Blink / Beep Style)
      if (elapsed < 30) { tone(BUZZER, 2400); }
      else if (elapsed < 60) { noTone(BUZZER); }     // Quick Gap
      else if (elapsed < 90) { tone(BUZZER, 2400); }  // Second Blink
      else { noTone(BUZZER); currentSoundType = 0; }
      break;

    case 7: // Menu Navigation Sharp Click 
      if (elapsed < 40) { tone(BUZZER, 2800); } // 15ms এর বদলে 40ms করা হলো
      else { noTone(BUZZER); currentSoundType = 0; }
      break;

    case 8: // Settings Save Successful (একদম আলাদা সাউন্ড)
      if (elapsed < 80) { tone(BUZZER, 900);tone(BUZZER, 900); }      // একটু মোটা টোন
      else if (elapsed < 120) { noTone(BUZZER); }    // 40ms গ্যাপ
      else if (elapsed < 220) { tone(BUZZER, 3500); tone(BUZZER, 3000); }// লম্বা এবং তীক্ষ্ণ সাকসেস টোন
      else { noTone(BUZZER); currentSoundType = 0; }
      break;
      
    case 9: // Serial ON (খুব সুন্দর ৩-ধাপের বুস্ট সাউন্ড)
      if (elapsed < 40) { tone(BUZZER, 1200); }
      else if (elapsed < 60) { noTone(BUZZER); }
      else if (elapsed < 100) { tone(BUZZER, 2200); }
      else if (elapsed < 120) { noTone(BUZZER); }
      else if (elapsed < 180) { tone(BUZZER, 3500); }
      else { noTone(BUZZER); currentSoundType = 0; }
      break;

    case 10: // Serial OFF (একদম স্পষ্ট ডাউনওয়ার্ড/ক্যানসেল সাউন্ড)
      if (elapsed < 60) { tone(BUZZER, 3200); }
      else if (elapsed < 100) { noTone(BUZZER); }
      else if (elapsed < 250) { tone(BUZZER, 1000); } // ভারী লম্বা সাউন্ড
      else { noTone(BUZZER); currentSoundType = 0; }
      break;
  }
}

// ================= BUTTON DEBOUNCE & MULTI-CLICK =================
void checkButtons() {
  unsigned long currentTime = millis();
  bool d4State = !digitalRead(BTN_D4);
  bool d5State = !digitalRead(BTN_D5);

  if (d4State && !d4Pressed) { d4Pressed = true; d4PressTime = currentTime;
  } 
  else if (!d4State && d4Pressed) {
    d4Pressed = false;
    unsigned long pressDuration = currentTime - d4PressTime;
    if (pressDuration >= 1000) { handleD4Action(0, true, false); d4ClickCount = 0;
    } 
    else { d4ClickCount++; lastD4Check = currentTime;
    }
  }

  if (d4ClickCount > 0 && (currentTime - lastD4Check >= 350) && !d4Pressed) {
    handleD4Action(d4ClickCount, false, false);
    d4ClickCount = 0;
  }

  if (d5State && !d5Pressed) { d5Pressed = true; d5PressTime = currentTime;
  } 
  else if (!d5State && d5Pressed) {
    d5Pressed = false;
    unsigned long pressDuration = currentTime - d5PressTime;
    if (pressDuration >= 1000) { handleD5Action(0, true, false); d5ClickCount = 0;
    } 
    else { d5ClickCount++; lastD5Check = currentTime;
    }
  }

  // checkButtons() ফাংশনের একদম নিচে D5 এর এই অংশটুকু শুধু এডিট করো:
  if (d5ClickCount > 0 && (currentTime - lastD5Check >= 700) && !d5Pressed) { // ৩৫০ বদলে ৭০০ করা হলো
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

// ================= HELPER DISPLAY ROUTINES =================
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
      else data_segments[i] = 0x00;
  }
  if (showColon) data_segments[1] |= 0x80;
  display.setSegments(data_segments);
}


// ================= MAIN UI LOGIC ENGINE =================
void updateDisplay() {
  unsigned long curTime = millis();
  char buf[5];
  
  switch (currentState) {
    case BOOT: displayString("0__0", true); break;
    
    case CONNECTING:
      if (curTime - lastColonBlink >= 500) { colonState = !colonState; lastColonBlink = curTime; }
      displayString("----", colonState); break;

    case HOME_LOOP:
      // ================= পরিবর্তন ১: ১ম পজিশনে ৪-চ্যানেল লাইভ ইনফো স্ক্রিন =================
      if (currentMainMenu == 0) {
        // ৪টি চ্যানেলের রিয়েল-টাইম প্রসেসড ভ্যালু ক্যালকুলেশন (বকা খাওয়া ফিক্সড ম্যাথ)
        uint16_t pValue = processChannel(1023 - analogRead(PIN_PITCH), 2);
        uint16_t rValue = processChannel(analogRead(PIN_ROLL), 3);
        uint16_t tValue = processChannel(analogRead(PIN_THROTTLE), 0);
        uint16_t yValue = processChannel(1023 - analogRead(PIN_YAW), 1);

        // ১০০০-২০০০ পিডব্লিউএম স্কেলকে সরাসরি ০-৯৯ পার্সেন্টেজে রূপান্তর
        int pPct = map(pValue, 1000, 2000, 0, 99);
        int rPct = map(rValue, 1000, 2000, 0, 99);
        int tPct = map(tValue, 1000, 2000, 0, 99);
        int yPct = map(yValue, 1000, 2000, 0, 99);

        // পার্সেন্টেজকে ১০ দিয়ে ভাগ করে ১-ডিজিট (০-৯) অংশে রূপান্তর
        int pDigit = pPct / 10;
        int rDigit = rPct / 10;
        int tDigit = tPct / 10;
        int yDigit = yPct / 10;

        // ৪টি ইন্ডিভিজুয়াল সেগমেন্ট তৈরি (বাম থেকে ডানে: Pitch, Roll, Throttle, Yaw)
        uint8_t infoSegments[4];
        infoSegments[0] = display.encodeDigit(pDigit);
        infoSegments[1] = display.encodeDigit(rDigit);
        infoSegments[2] = display.encodeDigit(tDigit);
        infoSegments[3] = display.encodeDigit(yDigit);

        // ২৫০ms এর স্বয়ংক্রিয় সুইচ ব্লিংকিং টাইমার লজিক
        bool blinkOn = (curTime % 500) < 250;
        bool sw1Active = !digitalRead(SW1_PIN);
        bool sw2Active = !digitalRead(SW2_PIN);

        // SW1 প্রেস থাকলে ডানদিকের দুটি ডিজিট (Throttle, Yaw) ব্লিঙ্ক করবে
        if (sw1Active && blinkOn) {
          infoSegments[2] = 0x00;
          infoSegments[3] = 0x00;
        }
        // SW2 প্রেস থাকলে বামদিকের দুটি ডিজিট (Pitch, Roll) ব্লিঙ্ক করবে
        if (sw2Active && blinkOn) {
          infoSegments[0] = 0x00;
          infoSegments[1] = 0x00;
        }

        display.setSegments(infoSegments);
      }
      else if (currentMainMenu == 1) displayString("CH5E");
      else if (currentMainMenu == 2) displayString("E5CC"); 
      else if (currentMainMenu == 3) displayString("FAct"); 
      break;

    case SUB_MENU:
      if (currentMainMenu == 1) { // ম্যাপ শিফটিং ফিক্স
             if (currentSubMenu == 0) displayString("L1UE");
        else if (currentSubMenu == 1) displayString("CUrU"); 
        else if (currentSubMenu == 2) displayString("dEAd"); 
      } break;

    case VALUE_EDIT:
      if (currentMainMenu == 1 && currentSubMenu == 0) { 
        int rawVal = 0;
        int processedValue = 0; int percentage = 0;
        
        if (currentEditChannel == 0) {
          rawVal = analogRead(PIN_THROTTLE);
        } else if (currentEditChannel == 1) {
          rawVal = 1023 - analogRead(PIN_YAW);
        } else if (currentEditChannel == 2) {
          rawVal = 1023 - analogRead(PIN_PITCH);
        } else if (currentEditChannel == 3) {
          rawVal = analogRead(PIN_ROLL);
        }

        processedValue = processChannel(rawVal, currentEditChannel);
        uint16_t finalDisplayRaw = map(processedValue, 1000, 2000, 0, 1023);
        percentage = map(processedValue, 1000, 2000, 0, 99);

        if (isRawDataMode && currentEditChannel <= 3) {
          sprintf(buf, "%04d", finalDisplayRaw);
          displayString(buf);
        } else {
               if (currentEditChannel == 0) { sprintf(buf, "th%02d", percentage);
          displayString(buf, true); }
          else if (currentEditChannel == 1) { sprintf(buf, "4A%02d", percentage);
          displayString(buf, true); }
          else if (currentEditChannel == 2) { sprintf(buf, "P1%02d", percentage);
          displayString(buf, true); }
          else if (currentEditChannel == 3) { sprintf(buf, "ro%02d", percentage);
          displayString(buf, true); }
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
      break;
  }
}

// ================= ACTION HANDLERS =================
void handleD4Action(int clicks, bool longPress, bool quickExit) {

  if (currentState == HOME_LOOP) {
    if (clicks == 1) {
      // ================= পরিবর্তন ২: ইনফো স্ক্রিনে (currentMainMenu == 0) সিঙ্গেল ক্লিক লক =================
      if (currentMainMenu == 0) {
        return; // কোনো কাজ করবে না, এটি সেটিংস নয় জাস্ট ইনফো ডিসপ্লে
      }
      else if (currentMainMenu == 1) { currentState = SUB_MENU; currentSubMenu = 0; triggerSound(1); }
      else if (currentMainMenu == 2) { triggerSound(1); runAutoEscCalibration(); } 
      else if (currentMainMenu == 3) { triggerSound(1); triggerFactoryResetMode(); } 
    }
    // ৪টি মেইন মেনু সাইকেল ঘোরানোর জন্য লুপের ব্যাপ্তি % 3 থেকে বাড়িয়ে % 4 করা হলো
    else if (clicks == 2) { currentMainMenu = (currentMainMenu + 1) % 4; triggerSound(7); } 
    else if (clicks == 3) { currentMainMenu = (currentMainMenu - 1 + 4) % 4; triggerSound(7); }
  } 
  else if (currentState == SUB_MENU) {
    if (longPress) { currentState = HOME_LOOP;
      triggerSound(4); } 
    else if (clicks == 1) { currentState = VALUE_EDIT; currentEditChannel = 0;
      isInsideEditing = false; isRawDataMode = false; triggerSound(1); }
    else if (clicks == 2) { currentSubMenu = (currentSubMenu + 1) % 3;
      triggerSound(7); } 
    else if (clicks == 3) { currentSubMenu = (currentSubMenu - 1 + 3) % 3;
      triggerSound(7); } 
  } 
  else if (currentState == VALUE_EDIT) {
    if (longPress) {
      if (isInsideEditing) { isInsideEditing = false;
        loadSettingsFromEEPROM(); triggerSound(4); } 
      else { currentState = SUB_MENU; triggerSound(4);
      }
      return;
    }

    if (clicks == 1) { 
      if (currentMainMenu == 1 && currentSubMenu == 0) {
        if (currentEditChannel <= 3) { isRawDataMode = !isRawDataMode;
          triggerSound(1); } 
      } else { 
        if (!isInsideEditing) { isInsideEditing = true;
          triggerSound(1); } 
        else { saveCurrentStateToEEPROM(); isInsideEditing = false; triggerSound(8);
        }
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
      }
    }
  }
}

void handleD5Action(int clicks, bool longPress, bool quickExit) {
  if (currentState == VALUE_EDIT && clicks == 1 && currentMainMenu == 1 && currentSubMenu > 0 && !isInsideEditing) {
    currentEditChannel = (currentEditChannel + 1) % 4;
    triggerSound(6); return; // D5 এর সিঙ্গেল ক্লিক অ্যাকশন (Double Blink)
  }
  
  if (currentState == VALUE_EDIT && clicks == 1) { isInsideEditing = false; loadSettingsFromEEPROM();
    currentState = HOME_LOOP; triggerSound(4); return; }

  // মেইন বাটন ক্লিক অ্যাকশন চেইন
  if (clicks == 1) {
    if (currentState != BOOT) { currentState = HOME_LOOP;
      triggerSound(6); } // D5 এর সিঙ্গেল ক্লিক অ্যাকশন (Double Blink)
  }
  // --- বাগ ফিক্স ও সাউন্ড: ডবল ক্লিকে ব্রাইটনেস কমবে ---
  else if (clicks == 2) { 
    if (displayBrightness > 0) displayBrightness--;
    display.setBrightness(displayBrightness); 
    EEPROM.update(EE_BRIGHT, displayBrightness); 
    triggerSound(2); // ব্রাইটনেস হ্রাস (High to Low Tone)
  }
  // --- বাগ ফিক্স ও সাউন্ড: ট্রিপল ক্লিকে ব্রাইটনেস বাড়বে ---
  else if (clicks == 3) { 
    if (displayBrightness < 7) displayBrightness++;
    display.setBrightness(displayBrightness); 
    EEPROM.update(EE_BRIGHT, displayBrightness); 
    triggerSound(3); // ব্রাইটনেস বৃদ্ধি (Low to High Tone)
  }
  // --- সিরিয়াল মনিটর অন/অফ স্পেশাল সাউন্ড ---
  else if (clicks == 5) {
    if (!isSerialActive) { 
      isSerialActive = true;
      Serial.begin(115200);
      triggerSound(9); // সিরিয়াল অন (Upward Success Tone)
    } else {
      isSerialActive = false;
      Serial.end();
      triggerSound(10); // সিরিয়াল অফ (Downward Cancel Tone)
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
    if ((millis() - start) % 1000 < 50) { triggerSound(1);
    }
    if (!digitalRead(BTN_D4)) { 
      for(int i=0; i<10; i++) EEPROM.write(i, 0xFF); 
      displayString("d0nE");
      triggerSound(8); delay(1000); loadSettingsFromEEPROM(); break;
    }
    if (!digitalRead(BTN_D5)) { triggerSound(4); break; } 
    updateBuzzer(); delay(10);
  }
  currentState = HOME_LOOP;
}

// ================= DATA MEMORY SAVE & RETRIEVAL =================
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
  radio.setDataRate(RF24_250KBPS); 
}

void saveCurrentStateToEEPROM() {
  for(int i=0; i<4; i++) {
    EEPROM.update(EE_CURVE_BASE + i, curveSettings[i]);
    EEPROM.update(EE_DEAD_BASE + i, deadzoneSettings[i]);
  }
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
  radio.setPALevel(RF24_PA_LOW);
  radio.setAutoAck(false);
  radio.stopListening();

  loadSettingsFromEEPROM();
  bootTimer = millis();
  currentState = BOOT;
  triggerSound(5);

  
}

// ================= CORE LOOP =================
void loop() {
  checkButtons();
  updateDisplay();
  updateBuzzer();

  unsigned long currentMillis = millis();

  uint16_t rawTH = analogRead(PIN_THROTTLE);
  uint16_t rawYA = 1023 - analogRead(PIN_YAW);
  uint16_t rawPI = 1023 - analogRead(PIN_PITCH);
  uint16_t rawRO = analogRead(PIN_ROLL);

  data.throttle = processChannel(rawTH, 0);
  data.yaw      = processChannel(rawYA, 1);
  data.pitch    = processChannel(rawPI, 2);
  data.roll     = processChannel(rawRO, 3);
  data.sw1 = !digitalRead(SW1_PIN);
  data.sw2 = !digitalRead(SW2_PIN);

  // loop() এর ভেতরের পুরানো সিরিয়াল ব্লক কেটে শুধু এইটুকু বসান:
  if (isSerialActive) { 
    if (currentMillis - lastSerialPrint >= 10) { // প্রতি ১০০ms পর পর প্রিন্ট হবে (১ সেকেন্ডে ১০ বার)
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

  if (currentState == BOOT && (currentMillis - bootTimer >= 1500)) {
    if (txSuccess) currentState = HOME_LOOP;
    else { currentState = CONNECTING; connTimer = currentMillis; }
  }
  if (currentState == CONNECTING) {
    if (txSuccess || (currentMillis - connTimer >= 60000)) currentState = HOME_LOOP;
  }

  
}
