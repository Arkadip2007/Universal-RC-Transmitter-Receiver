#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <TM1637Display.h>
#include <EEPROM.h>

// ================= PINS CONFIGURATION =================
#define CLK_PIN 6       // TM1637 CLK
#define DIO_PIN 7       // TM1637 DIO
#define BTN_D4  4       // Menu / Select Button
#define BTN_D5  5       // Home / Brightness Button
#define SW1_PIN 2       // Digital Switch 1
#define SW2_PIN 3       // Digital Switch 2

// Analog Pins
#define PIN_THROTTLE A3
#define PIN_YAW      A2
#define PIN_PITCH    A1
#define PIN_ROLL     A0

// ================= NRF24 SETUP =================
RF24 radio(9, 10);     // CE=9, CSN=10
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
#define EE_SPEED      0
#define EE_CURVE_BASE 1  // 1=TH, 2=YA, 3=PI, 4=RO
#define EE_DEAD_BASE  5  // 5=TH, 6=YA, 7=PI, 8=RO
#define EE_BRIGHT     9

// ================= STATE MACHINE DEFINITIONS =================
enum SystemState { BOOT, CONNECTING, CONN_ERR, HOME_LOOP, SUB_MENU, VALUE_EDIT };
SystemState currentState = BOOT;

int currentMainMenu = 0; // 0:Co nc, 1:CH 5E, 2:E5 CC, 3:FA Ct
int currentSubMenu = 0;
int currentEditChannel = 0; // 0=TH, 1=YA, 2=PI, 3=RO, 4=SW1, 5=SW2
bool isRawDataMode = false; // For 6CH live precise value look

// Global Settings Variables
byte configSpeed = 1;      // 1:250k, 2:1M, 3:2M
byte curveSettings[4];    // Response curve 1 to 7
byte deadzoneSettings[4];  // Center deadzone 0 to 99
byte displayBrightness = 3;// 0 to 7

// Timing variables for Button State Machine (Non-blocking)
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
unsigned long lastEditBlink = 0;
bool editBlinkState = true;

// Pre-declaration of Functions
void runAutoEscCalibration();
void triggerFactoryResetMode();
void saveCurrentStateToEEPROM();
void loadSettingsFromEEPROM();
void handleD4Action(int clicks, bool longPress, bool quickExit);
void handleD5Action(int clicks, bool longPress, bool quickExit);

// ================= BUTTON DEBOUNCE & MULTI-CLICK =================
void checkButtons() {
  unsigned long currentTime = millis();
  bool d4State = !digitalRead(BTN_D4); // Active LOW
  bool d5State = !digitalRead(BTN_D5);

  // --- D4 BUTTON LOGIC ---
  if (d4State && !d4Pressed) {
    d4Pressed = true;
    d4PressTime = currentTime;
  } else if (!d4State && d4Pressed) {
    d4Pressed = false;
    unsigned long pressDuration = currentTime - d4PressTime;
    if (pressDuration < 400) {
      d4ClickCount++;
      lastD4Check = currentTime;
    }
  }
  if (d4Pressed && (currentTime - d4PressTime >= 1000) && d4ClickCount == 0) {
    handleD4Action(0, true, false);
    d4Pressed = false; 
    d4ClickCount = 0;
  }
  if (d4Pressed && (currentTime - d4PressTime >= 400) && d4ClickCount == 1) {
    handleD4Action(1, false, true);
    d4Pressed = false;
    d4ClickCount = 0;
  }
  if (d4ClickCount > 0 && (currentTime - lastD4Check >= 350) && !d4Pressed) {
    handleD4Action(d4ClickCount, false, false);
    d4ClickCount = 0;
  }

  // --- D5 BUTTON LOGIC ---
  if (d5State && !d5Pressed) {
    d5Pressed = true;
    d5PressTime = currentTime;
  } else if (!d5State && d5Pressed) {
    d5Pressed = false;
    unsigned long pressDuration = currentTime - d5PressTime;
    if (pressDuration < 400) {
      d5ClickCount++;
      lastD5Check = currentTime;
    }
  }
  if (d5Pressed && (currentTime - d5PressTime >= 1000) && d5ClickCount == 0) {
    handleD5Action(0, true, false);
    d5Pressed = false;
    d5ClickCount = 0;
  }
  if (d5ClickCount > 0 && (currentTime - lastD5Check >= 350) && !d5Pressed) {
    handleD5Action(d5ClickCount, false, false);
    d5ClickCount = 0;
  }
}

// ================= CUSTOM MATH & EXPO CURVES =================
uint16_t applyDeadzoneAndCurve(uint16_t rawVal, byte curve, byte deadzone) {
  int input = rawVal - 512;
  int dz = deadzone;
  
  if (abs(input) <= dz) return 1500; // Force exact Center
  
  float normalized;
  if (input > 0) normalized = (float)(input - dz) / (511 - dz);
  else normalized = (float)(input + dz) / (512 - dz);

  float output = normalized;
  switch(curve) {
    case 1: output = pow(abs(normalized), 0.4) * (normalized < 0 ? -1 : 1); break;
    case 2: output = pow(abs(normalized), 0.6) * (normalized < 0 ? -1 : 1); break;
    case 3: output = pow(abs(normalized), 0.8) * (normalized < 0 ? -1 : 1); break;
    case 4: output = normalized; break; // Linear
    case 5: output = pow(abs(normalized), 1.3) * (normalized < 0 ? -1 : 1); break;
    case 6: output = pow(abs(normalized), 1.7) * (normalized < 0 ? -1 : 1); break;
    case 7: output = pow(abs(normalized), 2.2) * (normalized < 0 ? -1 : 1); break;
  }
  
  return map((int)(output * 500), -500, 500, 1000, 2000);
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

  if (curTime - lastEditBlink >= 250) {
    editBlinkState = !editBlinkState;
    lastEditBlink = curTime;
  }

  switch (currentState) {
    case BOOT:
      displayString("0_0", true);
      break;

    case CONNECTING:
      if (curTime - lastColonBlink >= 500) {
        colonState = !colonState;
        lastColonBlink = curTime;
      }
      displayString("----", colonState);
      break;

    case CONN_ERR:
      displayString("Err");
      break;

    case HOME_LOOP:
      if (currentMainMenu == 0) displayString("Conc"); 
      else if (currentMainMenu == 1) displayString("CH5E"); 
      else if (currentMainMenu == 2) displayString("E5CC"); 
      else if (currentMainMenu == 3) displayString("FAct"); 
      break;

    case SUB_MENU:
      if (currentMainMenu == 0) { 
        if (currentSubMenu == 0) displayString("5tU5", true); 
        else if (currentSubMenu == 1) displayString("5PED"); 
        else if (currentSubMenu == 2) displayString("rCnt"); 
      } 
      else if (currentMainMenu == 1) { 
        if (currentSubMenu == 0) displayString("L1vE"); 
        else if (currentSubMenu == 1) displayString("CUrV"); 
        else if (currentSubMenu == 2) displayString("dEAd"); 
      }
      break;

    case VALUE_EDIT:
      if (currentMainMenu == 0 && currentSubMenu == 0) { 
        if (currentEditChannel == 0) displayString("HIGH"); 
        else if (currentEditChannel == 1) displayString("r:95");
        else if (currentEditChannel == 2) displayString("L:03");
      }
      else if (currentMainMenu == 0 && currentSubMenu == 1) { 
        if (editBlinkState) {
          sprintf(buf, "SP  %d", configSpeed);
          displayString(buf);
        } else {
          display.clear();
        }
      }
      else if (currentMainMenu == 0 && currentSubMenu == 2) { 
        if (curTime - lastColonBlink >= 300) { colonState = !colonState; lastColonBlink = curTime; }
        displayString("rCnt", colonState);
      }
      else if (currentMainMenu == 1 && currentSubMenu == 0) { 
        int rawVal = 0; int percentage = 0;
        switch(currentEditChannel) {
          case 0: rawVal = analogRead(PIN_THROTTLE); break;
          case 1: rawVal = 1023 - analogRead(PIN_YAW); break;
          case 2: rawVal = 1023 - analogRead(PIN_PITCH); break;
          case 3: rawVal = analogRead(PIN_ROLL); break;
        }
        percentage = map(rawVal, 0, 1023, 0, 99);

        if (isRawDataMode && currentEditChannel <= 3) {
          sprintf(buf, "%04d", rawVal);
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
        if (editBlinkState) {
          sprintf(buf, "c%d  %d", currentEditChannel+1, curveSettings[currentEditChannel]);
          displayString(buf);
        } else {
          display.clear();
        }
      }
      else if (currentMainMenu == 1 && currentSubMenu == 2) { 
        if (editBlinkState) {
          sprintf(buf, "d%d %02d", currentEditChannel+1, deadzoneSettings[currentEditChannel]);
          displayString(buf);
        } else {
          display.clear();
        }
      }
      break;
  }
}

// ================= ACTION HANDLERS =================
void handleD4Action(int clicks, bool longPress, bool quickExit) {
  if (currentState == CONNECTING || currentState == CONN_ERR) {
    if (clicks == 1) { currentState = HOME_LOOP; currentMainMenu = 0; }
    return;
  }

  if (currentState == HOME_LOOP) {
    if (clicks == 1) {
      if (currentMainMenu == 2) { runAutoEscCalibration(); } 
      else if (currentMainMenu == 3) { triggerFactoryResetMode(); } 
      else { currentState = SUB_MENU; currentSubMenu = 0; }
    }
    else if (clicks == 2) { currentMainMenu = (currentMainMenu + 1) % 4; }
    else if (clicks == 3) { currentMainMenu = (currentMainMenu - 1 + 4) % 4; }
  } 
  else if (currentState == SUB_MENU) {
    if (longPress) { currentState = HOME_LOOP; }
    else if (clicks == 1) { currentState = VALUE_EDIT; currentEditChannel = 0; isRawDataMode = false; }
    else if (clicks == 2) {
      currentSubMenu = (currentSubMenu + 1) % 3;
    }
    else if (clicks == 3) {
      currentSubMenu = (currentSubMenu - 1 + 3) % 3;
    }
  } 
  else if (currentState == VALUE_EDIT) {
    if (quickExit) { 
      saveCurrentStateToEEPROM();
      currentState = SUB_MENU;
    }
    else if (longPress) {
      if (isRawDataMode) {
        isRawDataMode = false; 
      } else {
        loadSettingsFromEEPROM(); 
        currentState = SUB_MENU;
      }
    }
    else if (clicks == 1) {
      if (currentMainMenu == 1 && currentSubMenu == 0) {
        if (currentEditChannel <= 3) isRawDataMode = true; 
      } else {
        saveCurrentStateToEEPROM(); 
        currentState = SUB_MENU;
      }
    }
    else if (clicks == 2) { 
      if (currentMainMenu == 1 && currentSubMenu == 0) { currentEditChannel = (currentEditChannel + 1) % 6; isRawDataMode = false; } 
      else if (currentMainMenu == 0 && currentSubMenu == 0) { currentEditChannel = (currentEditChannel + 1) % 3; }
      else if (currentMainMenu == 0 && currentSubMenu == 1) { configSpeed = (configSpeed % 3) + 1; }
      else if (currentMainMenu == 1 && currentSubMenu == 1) { curveSettings[currentEditChannel] = (curveSettings[currentEditChannel] % 7) + 1; }
      else if (currentMainMenu == 1 && currentSubMenu == 2) { if (deadzoneSettings[currentEditChannel] < 99) deadzoneSettings[currentEditChannel]++; }
    }
    else if (clicks == 3) { 
      if (currentMainMenu == 1 && currentSubMenu == 0) { currentEditChannel = (currentEditChannel - 1 + 6) % 6; isRawDataMode = false; }
      else if (currentMainMenu == 0 && currentSubMenu == 0) { currentEditChannel = (currentEditChannel - 1 + 3) % 3; }
      else if (currentMainMenu == 0 && currentSubMenu == 1) { configSpeed = (configSpeed == 1) ? 3 : configSpeed - 1; }
      else if (currentMainMenu == 1 && currentSubMenu == 1) { curveSettings[currentEditChannel] = (curveSettings[currentEditChannel] == 1) ? 7 : curveSettings[currentEditChannel] - 1; }
      else if (currentMainMenu == 1 && currentSubMenu == 2) { if (deadzoneSettings[currentEditChannel] > 0) deadzoneSettings[currentEditChannel]--; }
    }
  }
}

void handleD5Action(int clicks, bool longPress, bool quickExit) {
  if (currentState == VALUE_EDIT && clicks == 1) {
    loadSettingsFromEEPROM(); 
    currentState = HOME_LOOP;
    return;
  }
  
  if (clicks == 1 && currentState != BOOT) { currentState = HOME_LOOP; }
  else if (clicks == 2) { if (displayBrightness < 7) displayBrightness++; display.setBrightness(displayBrightness); EEPROM.update(EE_BRIGHT, displayBrightness); }
  else if (clicks == 3) { if (displayBrightness > 0) displayBrightness--; display.setBrightness(displayBrightness); EEPROM.update(EE_BRIGHT, displayBrightness); }
}

// ================= SPECIAL SEQUENCES =================
void runAutoEscCalibration() {
  for (int i = 5; i > 0; i--) {
    char frame[5]; sprintf(frame, "H--%d", i); displayString(frame);
    data.throttle = 2000; data.yaw = 1500; data.pitch = 1500; data.roll = 1500;
    radio.write(&data, sizeof(data)); delay(1000);
  }
  for (int i = 2; i > 0; i--) {
    char frame[5]; sprintf(frame, "L--%d", i); displayString(frame);
    data.throttle = 1000; data.yaw = 1500; data.pitch = 1500; data.roll = 1500;
    radio.write(&data, sizeof(data)); delay(1000);
  }
  currentState = HOME_LOOP;
}

void triggerFactoryResetMode() {
  unsigned long start = millis();
  while(millis() - start < 5000) {
    int remaining = 5 - ((millis() - start) / 1000);
    char f[5]; sprintf(f, "%d__t", remaining); displayString(f);
    
    if (!digitalRead(BTN_D4)) { 
      for(int i=0; i<10; i++) EEPROM.write(i, 0xFF); 
      displayString("dOnE"); delay(1000);
      loadSettingsFromEEPROM();
      break;
    }
    if (!digitalRead(BTN_D5)) { break; } 
    delay(50);
  }
  currentState = HOME_LOOP;
}

// ================= DATA MEMORY SAVE & RETRIEVAL =================
void loadSettingsFromEEPROM() {
  configSpeed = EEPROM.read(EE_SPEED);
  if (configSpeed > 3 || configSpeed == 0) configSpeed = 1; 

  for(int i=0; i<4; i++) {
    curveSettings[i] = EEPROM.read(EE_CURVE_BASE + i);
    if (curveSettings[i] > 7 || curveSettings[i] == 0) curveSettings[i] = 4; 
    
    deadzoneSettings[i] = EEPROM.read(EE_DEAD_BASE + i);
    if (deadzoneSettings[i] > 99) deadzoneSettings[i] = 20; 
  }
  displayBrightness = EEPROM.read(EE_BRIGHT);
  if (displayBrightness > 7) displayBrightness = 3;
  display.setBrightness(displayBrightness);

  if (configSpeed == 1) radio.setDataRate(RF24_250KBPS);
  else if (configSpeed == 2) radio.setDataRate(RF24_1MBPS);
  else if (configSpeed == 3) radio.setDataRate(RF24_2MBPS);
}

void saveCurrentStateToEEPROM() {
  EEPROM.update(EE_SPEED, configSpeed);
  for(int i=0; i<4; i++) {
    EEPROM.update(EE_CURVE_BASE + i, curveSettings[i]);
    EEPROM.update(EE_DEAD_BASE + i, deadzoneSettings[i]);
  }
  if (configSpeed == 1) radio.setDataRate(RF24_250KBPS);
  else if (configSpeed == 2) radio.setDataRate(RF24_1MBPS);
  else if (configSpeed == 3) radio.setDataRate(RF24_2MBPS);
}

// ================= ARDUINO INITIAL SETUP =================
void setup() {
  pinMode(SW1_PIN, INPUT_PULLUP);
  pinMode(SW2_PIN, INPUT_PULLUP);
  pinMode(BTN_D4, INPUT_PULLUP);
  pinMode(BTN_D5, INPUT_PULLUP);

  display.setBrightness(3);
  displayString("0_0", true);
  
  radio.begin();
  radio.openWritingPipe(address);
  radio.setPALevel(RF24_PA_LOW);
  radio.setAutoAck(false);
  radio.stopListening();

  loadSettingsFromEEPROM();
  bootTimer = millis();
  currentState = BOOT;
}

// ================= CORE BACKGROUND EXECUTION LOOP =================
void loop() {
  checkButtons();
  updateDisplay();

  unsigned long currentMillis = millis();

  if (currentState == BOOT && (currentMillis - bootTimer >= 1500)) {
    currentState = CONNECTING;
    connTimer = currentMillis;
  }
  if (currentState == CONNECTING && (currentMillis - connTimer >= 60000)) {
    currentState = CONN_ERR;
  }

  uint16_t rawTH = analogRead(PIN_THROTTLE);
  uint16_t rawYA = 1023 - analogRead(PIN_YAW);
  uint16_t rawPI = 1023 - analogRead(PIN_PITCH);
  uint16_t rawRO = analogRead(PIN_ROLL);

  data.throttle = applyDeadzoneAndCurve(rawTH, curveSettings[0], deadzoneSettings[0]);
  data.yaw      = applyDeadzoneAndCurve(rawYA, curveSettings[1], deadzoneSettings[1]);
  data.pitch    = applyDeadzoneAndCurve(rawPI, curveSettings[2], deadzoneSettings[2]);
  data.roll     = applyDeadzoneAndCurve(rawRO, curveSettings[3], deadzoneSettings[3]);

  data.sw1 = !digitalRead(SW1_PIN);
  data.sw2 = !digitalRead(SW2_PIN);

  radio.write(&data, sizeof(data));
}