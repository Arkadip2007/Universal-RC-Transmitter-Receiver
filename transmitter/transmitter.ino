#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <TM1637Display.h>

// ================= PINS & MODULES =================
RF24 radio(9, 10);
const byte address[6] = "00001";

#define CLK 6
#define DIO 7
TM1637Display display(CLK, DIO);

#define BTN_PIN 4

// ================= DATA STRUCT =================
struct Data {
  uint16_t throttle;
  uint16_t yaw;
  uint16_t pitch;
  uint16_t roll;
  bool sw1;
  bool sw2;
};
Data data;

// ================= STATE MANAGEMENT =================
enum MenuState { STATE_STATUS, STATE_QUALITY, STATE_PR, STATE_PL };
MenuState currentState = STATE_STATUS;

// Button variables
unsigned long buttonPressTime = 0;
bool buttonPressed = false;
int clickCount = 0;
unsigned long lastReleaseTime = 0;
const unsigned long DEBOUNCE_DELAY = 50;
const unsigned long DOUBLE_CLICK_DELAY = 400; 

// Packet counter variables (On-Demand)
unsigned long measurementStartTime = 0;
unsigned long totalSentInWindow = 0;
unsigned long totalAckInWindow = 0;
bool measurementDone = false;
bool isMeasuring = false;

int lastSavedRxPercent = 0;
int lastSavedTxPercent = 0;
bool measurementWasConnected = false; // ৫ সেকেন্ড উইন্ডো শুরুর সময় কানেকশন ছিল কিনা

// Colon blink variable for status screen
unsigned long lastBlinkTime = 0;
bool colonState = false;
bool lastTxSuccess = false;

// Function Prototype
void displayString(const char* str, bool showColon = false);

// ================= SETUP =================
void setup() {
  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
  pinMode(BTN_PIN, INPUT_PULLUP);

  display.setBrightness(0x0f); // Full brightness
  displayString("5tU5", false); // শুরুতে হোম স্ক্রিন ("5t U5")

  radio.begin();
  radio.openWritingPipe(address);
  radio.setPALevel(RF24_PA_LOW);
  radio.setDataRate(RF24_250KBPS);
  
  radio.setAutoAck(true); 
  radio.stopListening();
}

// ================= LOOP =================
void loop() {
  // ================= CHANNELS =================
  data.throttle = map(analogRead(A3), 0, 1023, 1000, 2000);
  data.yaw      = map(1023 - analogRead(A2), 0, 1023, 1000, 2000);
  data.pitch    = map(1023 - analogRead(A1), 0, 1023, 1000, 2000);
  data.roll     = map(analogRead(A0), 0, 1023, 1000, 2000);

  data.sw1 = !digitalRead(2);
  data.sw2 = !digitalRead(3);

  // ================= SEND & ACK CHECK =================
  lastTxSuccess = radio.write(&data, sizeof(data));

  // অন-ডিমান্ড ৫ সেকেন্ডের উইন্ডো চালু থাকলে ব্যাকগ্রাউন্ডে প্যাকেট কাউন্ট হবে
  if (isMeasuring && !measurementDone) {
    totalSentInWindow++;
    if (lastTxSuccess) {
      totalAckInWindow++;
    }

    // ৫ সেকেন্ড শেষ হলে পার্সেন্টেজ হিসাব হবে
    if (millis() - measurementStartTime >= 5000) {
      if (totalSentInWindow > 0) {
        lastSavedRxPercent = (totalAckInWindow * 100) / totalSentInWindow;
        lastSavedTxPercent = 100 - lastSavedRxPercent;
      } else {
        lastSavedRxPercent = 0;
        lastSavedTxPercent = 100;
      }
      measurementDone = true;
      isMeasuring = false;
      updateDisplay(); // ফাইনাল রেজাল্ট স্ক্রিনে পুশ করা
    }
  }

  // ================= BUTTON HANDLING =================
  handleButton();

  // ================= LIVE COLON BLINK (ONLY FOR HOME SCREEN) =================
  if (currentState == STATE_STATUS) {
    if (lastTxSuccess) {
      if (millis() - lastBlinkTime >= 250) {
        lastBlinkTime = millis();
        colonState = !colonState;
        displayString("5tU5", colonState); // কানেকশন থাকলে কোলন ব্লিংক করবে
      }
    } else {
      if (colonState != false) {
        colonState = false;
        displayString("5tU5", false); // কানেকশন লস্ট হলে কোলন বন্ধ
      }
    }
  }
}

// ================= BUTTON LOGIC FUNCTION =================
void handleButton() {
  bool btnState = !digitalRead(BTN_PIN); 
  unsigned long currentMillis = millis();

  if (btnState && !buttonPressed) {
    buttonPressed = true;
    buttonPressTime = currentMillis;
  } 
  else if (!btnState && buttonPressed) {
    buttonPressed = false;
    unsigned long pressDuration = currentMillis - buttonPressTime;

    if (pressDuration >= 1000) {
      executeAction(4); // 1 Sec or more -> HOLD (BACK)
      clickCount = 0;
    } else {
      if (currentMillis - lastReleaseTime > DEBOUNCE_DELAY) {
        clickCount++;
        lastReleaseTime = currentMillis;
      }
    }
  }

  if (!buttonPressed && clickCount > 0 && (currentMillis - lastReleaseTime > DOUBLE_CLICK_DELAY)) {
    executeAction(clickCount);
    clickCount = 0; 
  }
}

// ================= EXECUTE MENU ACTIONS WITH LOOPING =================
void executeAction(int actionType) {
  if (actionType == 4) { // HOLD -> BACK TO HOME
    currentState = STATE_STATUS;
    isMeasuring = false;
    updateDisplay();
    return;
  }

  switch (currentState) {
    case STATE_STATUS:
      if (actionType == 1) { 
        currentState = STATE_QUALITY;
        startOnDemandMeasurement();
        updateDisplay();
      }
      break;

    case STATE_QUALITY:
      if (actionType == 2) { // Double click -> Down to Pr
        currentState = STATE_PR;
        startOnDemandMeasurement();
        updateDisplay();
      } else if (actionType == 3) { // Triple click -> Up (Loop to PL)
        currentState = STATE_PL;
        startOnDemandMeasurement();
        updateDisplay();
      }
      break;

    case STATE_PR:
      if (actionType == 2) { // Double click -> Down to PL
        currentState = STATE_PL;
        startOnDemandMeasurement();
        updateDisplay();
      } else if (actionType == 3) { // Triple click -> Up to Quality
        currentState = STATE_QUALITY;
        startOnDemandMeasurement();
        updateDisplay();
      }
      break;

    case STATE_PL:
      if (actionType == 2) { // Double click -> Down (Loop back to Quality)
        currentState = STATE_QUALITY;
        startOnDemandMeasurement();
        updateDisplay();
      } else if (actionType == 3) { // Triple click -> Up to Pr
        currentState = STATE_PR;
        startOnDemandMeasurement();
        updateDisplay();
      }
      break;
  }
}

// ================= START 5 SEC TIMING WINDOW =================
void startOnDemandMeasurement() {
  measurementStartTime = millis();
  totalSentInWindow = 0;
  totalAckInWindow = 0;
  measurementDone = false;
  isMeasuring = true;
  measurementWasConnected = lastTxSuccess; // শুরুতেই ড্রোন কানেক্টেড কি না তা সেভ রাখা হলো
}

// ================= UPDATE DISPLAY DATA =================
void updateDisplay() {
  char tempStr[6]; 

  switch (currentState) {
    case STATE_STATUS:
      displayString("5tU5", false);
      break;

    case STATE_QUALITY:
      if (!measurementWasConnected) {
        displayString("Lo5t", false); // শুরুতে কানেকশন না থাকলে সরাসরি "Lo5t"
      } else if (isMeasuring && !measurementDone) {
        displayString("----", false); // ৫ সেকেন্ড মেজারমেন্ট চলাকালীন "----"
      } else {
        int currentCheck = lastSavedRxPercent; 
        if (currentCheck >= 90)      displayString("H16H", false); // "H1 6H"
        else if (currentCheck >= 75) displayString("2P--", false); // "2P --"
        else if (currentCheck >= 50) displayString("-2P-", false); // "-2 P-"
        else if (currentCheck >= 30) displayString("--2P", false); // "-- 2P"
        else                         displayString("Looo", false); // "Lo oo"
      }
      break;

    case STATE_PR:
      if (!measurementWasConnected) {
        displayString("rPno", false); // কানেকশন না থাকলে "rP:no" (কোলন ছাড়া)
      } else if (isMeasuring && !measurementDone) {
        displayString("Pr--", true);  // হিসাব চলাকালীন "Pr:"
      } else {
        sprintf(tempStr, "Pr%02d", lastSavedRxPercent);
        displayString(tempStr, true); // কোলন সহ পার্সেন্টেজ
      }
      break;

    case STATE_PL:
      if (!measurementWasConnected) {
        displayString("LPno", false); // কানেকশন না থাকলে "LP:no" (কোলন ছাড়া)
      } else if (isMeasuring && !measurementDone) {
        displayString("PL--", true);  // হিসাব চলাকালীন "PL:"
      } else {
        sprintf(tempStr, "PL%02d", lastSavedTxPercent);
        displayString(tempStr, true); // কোলন সহ পার্সেন্টেজ
      }
      break;
  }
}

// ================= HELPER DISPLAY ROUTINES =================
void displayString(const char* str, bool showColon) {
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