#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

// ================= NRF24 =================

RF24 radio(9, 10);

const byte address[6] = "00001";

// ================= DATA =================

struct Data {

  uint16_t throttle;
  uint16_t yaw;
  uint16_t pitch;
  uint16_t roll;

  bool sw1;
  bool sw2;
};

Data data;

// ================= SETUP =================

void setup() {

  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);

  radio.begin();

  radio.openWritingPipe(address);

  radio.setPALevel(RF24_PA_LOW);

  // Best stability for drone
  radio.setDataRate(RF24_250KBPS);

  // Lowest latency
  radio.setAutoAck(false);

  radio.stopListening();
}

// ================= LOOP =================

void loop() {

  // ================= CHANNELS =================

  // THROTTLE
  data.throttle = map(
    analogRead(A3),
    0,
    1023,
    1000,
    2000
  );

  // YAW (REVERSED)
  data.yaw = map(
    1023 - analogRead(A2),
    0,
    1023,
    1000,
    2000
  );

  // PITCH (REVERSED)
  data.pitch = map(
    1023 - analogRead(A1),
    0,
    1023,
    1000,
    2000
  );

  // ROLL
  data.roll = map(
    analogRead(A0),
    0,
    1023,
    1000,
    2000
  );

  // ================= SWITCHES =================

  data.sw1 = !digitalRead(2);
  data.sw2 = !digitalRead(3);

  // ================= SEND =================

  radio.write(&data, sizeof(data));
}