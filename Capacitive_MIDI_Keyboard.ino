#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPR121.h>
#include "USB.h"
#include "USBMIDI.h"

USBMIDI MIDI;

struct DebouncedInput {
  uint8_t pin;
  bool stableState;
  bool lastRawState;
  uint32_t lastRawChangeMs;
};

static constexpr uint8_t SDA_PIN = 1;
static constexpr uint8_t SCL_PIN = 2;

static constexpr uint8_t BUTTON_PINS[9] = {
  44, 43, 13, 12, 11, 10, 9, 8, 5
};

static constexpr uint8_t ENCODER_A_PIN = 6;
static constexpr uint8_t ENCODER_B_PIN = 7;
static constexpr uint8_t ENCODER_SWITCH_PIN = 4;

static constexpr uint32_t I2C_CLOCK_HZ = 100000; 
static constexpr uint32_t DEBOUNCE_MS = 25;

static constexpr uint8_t MIDI_CHANNEL = 1;

Adafruit_MPR121 cap = Adafruit_MPR121();

bool mpr121Ready = false;
uint16_t lastTouchMask = 0;
int16_t activeNotes[12];

int baseNote = 60;
static constexpr int MIN_BASE_NOTE = 24;
static constexpr int MAX_BASE_NOTE = 96;

uint8_t currentProgram = 0;
uint8_t volumeValue = 100;
bool modulationEnabled = false;
bool sustainEnabled = false;

static constexpr uint8_t ENCODER_CC[3] = {74, 71, 91};
uint8_t encoderValues[3] = {64, 64, 32};
uint8_t encoderMode = 0;

DebouncedInput buttons[9];
DebouncedInput encoderSwitch;

uint8_t lastEncoderState = 0;
int8_t encoderStepAccumulator = 0;

static constexpr int8_t ENCODER_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};


void initInput(DebouncedInput &input, uint8_t pin);
bool updateInput(DebouncedInput &input);
void handleTouchChanges();
void handleEncoder();
void handleButtonTransition(uint8_t index, bool pressed);

// Input helpers
void initInput(DebouncedInput &input, uint8_t pin) {
  input.pin = pin;
  pinMode(pin, INPUT_PULLUP);

  bool initialState = digitalRead(pin);

  input.stableState = initialState;
  input.lastRawState = initialState;
  input.lastRawChangeMs = millis();
}

bool updateInput(DebouncedInput &input) {
  const uint32_t now = millis();
  const bool raw = digitalRead(input.pin);

  if (raw != input.lastRawState) {
    input.lastRawState = raw;
    input.lastRawChangeMs = now;
  }

  if ((now - input.lastRawChangeMs >= DEBOUNCE_MS) &&
      (input.stableState != input.lastRawState)) {
    input.stableState = input.lastRawState;
    return true;
  }

  return false;
}

// MIDI senders
void sendNoteOn(uint8_t note, uint8_t velocity = 100) {
  MIDI.noteOn(note, velocity, MIDI_CHANNEL);
}

void sendNoteOff(uint8_t note) {
  MIDI.noteOff(note, 0, MIDI_CHANNEL);
}

void sendControlChange(uint8_t controller, uint8_t value) {
  MIDI.controlChange(controller, value > 127 ? 127 : value, MIDI_CHANNEL);
}

void sendProgramChange() {
  MIDI.programChange(currentProgram, MIDI_CHANNEL);
}

// Control logic
void changeOctave(int direction) {
  const int proposed = baseNote + (12 * direction);

  if (proposed >= MIN_BASE_NOTE && proposed <= MAX_BASE_NOTE) {
    baseNote = proposed;
  }
}

void changeVolume(int amount) {
  int nextValue = static_cast<int>(volumeValue) + amount;

  if (nextValue < 0) nextValue = 0;
  if (nextValue > 127) nextValue = 127;

  volumeValue = static_cast<uint8_t>(nextValue);
  sendControlChange(7, volumeValue);
}

void changeProgram(int direction) {
  int nextProgram = static_cast<int>(currentProgram) + direction;

  if (nextProgram < 0) nextProgram = 127;
  if (nextProgram > 127) nextProgram = 0;

  currentProgram = static_cast<uint8_t>(nextProgram);
  sendProgramChange();
}

void panicAllNotesOff() {
  for (uint8_t i = 0; i < 12; ++i) {
    if (activeNotes[i] >= 0) {
      sendNoteOff(static_cast<uint8_t>(activeNotes[i]));
      activeNotes[i] = -1;
    }
  }

  sendControlChange(64, 0);
  sendControlChange(120, 0);
  sendControlChange(123, 0);

  sustainEnabled = false;
}

void handleButtonTransition(uint8_t index, bool pressed) {
  switch (index) {
    case 0:
      if (pressed) changeOctave(-1);
      break;

    case 1:
      if (pressed) changeOctave(+1);
      break;

    case 2:
      sustainEnabled = pressed;
      sendControlChange(64, pressed ? 127 : 0);
      break;

    case 3:
      if (pressed) {
        modulationEnabled = !modulationEnabled;
        sendControlChange(1, modulationEnabled ? 127 : 0);
      }
      break;

    case 4:
      if (pressed) changeProgram(-1);
      break;

    case 5:
      if (pressed) changeProgram(+1);
      break;

    case 6:
      if (pressed) changeVolume(-8);
      break;

    case 7:
      if (pressed) changeVolume(+8);
      break;

    case 8:
      if (pressed) panicAllNotesOff();
      break;
  }
}

// MPR121 touch logic
void handleTouchChanges() {
  if (!mpr121Ready) return;

  const uint16_t currentMask = cap.touched() & 0x0FFF;

  for (uint8_t i = 0; i < 12; ++i) {
    const uint16_t bit = static_cast<uint16_t>(1U << i);

    const bool isTouched = (currentMask & bit) != 0;
    const bool wasTouched = (lastTouchMask & bit) != 0;

    if (isTouched && !wasTouched) {
      const int note = baseNote + i;

      if (note >= 0 && note <= 127) {
        activeNotes[i] = note;
        sendNoteOn(static_cast<uint8_t>(note));
      }

    } else if (!isTouched && wasTouched) {
      if (activeNotes[i] >= 0) {
        sendNoteOff(static_cast<uint8_t>(activeNotes[i]));
        activeNotes[i] = -1;
      }
    }
  }

  lastTouchMask = currentMask;
}

// Encoder
void handleEncoder() {
  const uint8_t a = digitalRead(ENCODER_A_PIN);
  const uint8_t b = digitalRead(ENCODER_B_PIN);

  const uint8_t currentState = (a << 1) | b;

  if (currentState != lastEncoderState) {
    const uint8_t tableIndex =
      (lastEncoderState << 2) | currentState;

    encoderStepAccumulator += ENCODER_TABLE[tableIndex];
    lastEncoderState = currentState;

    if (encoderStepAccumulator >= 4 ||
        encoderStepAccumulator <= -4) {

      const int8_t delta =
        (encoderStepAccumulator > 0) ? 4 : -4;

      encoderStepAccumulator = 0;

      int nextVal =
        static_cast<int>(encoderValues[encoderMode]) + delta;

      if (nextVal < 0) nextVal = 0;
      if (nextVal > 127) nextVal = 127;

      if (nextVal != encoderValues[encoderMode]) {
        encoderValues[encoderMode] =
          static_cast<uint8_t>(nextVal);

        sendControlChange(
          ENCODER_CC[encoderMode],
          encoderValues[encoderMode]
        );
      }
    }
  }

  if (updateInput(encoderSwitch) &&
      encoderSwitch.stableState == LOW) {
    encoderMode = (encoderMode + 1) % 3;
  }
}

// Setup
void setup() {
  for (uint8_t i = 0; i < 12; ++i) {
    activeNotes[i] = -1;
  }

  for (uint8_t i = 0; i < 9; ++i) {
    initInput(buttons[i], BUTTON_PINS[i]);
  }

  initInput(encoderSwitch, ENCODER_SWITCH_PIN);

  pinMode(ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_PIN, INPUT_PULLUP);

  lastEncoderState =
    (digitalRead(ENCODER_A_PIN) << 1) |
    digitalRead(ENCODER_B_PIN);

  // Preserve the known-working USB MIDI initialization
  USB.productName("Capacitive MIDI Keyboard V2");
  USB.manufacturerName("Custom MIDI");

  MIDI.begin();
  USB.begin();

  delay(100); // Let MPR121 finish power-on reset
  Wire.begin(SDA_PIN, SCL_PIN, I2C_CLOCK_HZ);

  const uint8_t addrs[4] = {0x5A, 0x5B, 0x5C, 0x5D};
  uint8_t foundAddr = 0;

  for (uint8_t i = 0; i < 4; ++i) {
    if (cap.begin(addrs[i], &Wire)) {
      foundAddr = addrs[i];
      cap.setAutoconfig(true);
      cap.setThresholds(6, 3); // More sensitive than default (12, 6)
      mpr121Ready = true;
      break;
    }
  }

  delay(500);

  sendProgramChange();
  sendControlChange(7, volumeValue);

  // Diagnostic output to your MIDI reader:
  if (mpr121Ready) {
    sendControlChange(118, foundAddr); // 90=0x5A, 91=0x5B, 92=0x5C, 93=0x5D
  } else {
    sendControlChange(119, 127);       // MPR121 not detected on I2C
  }
}

// Main loop
void loop() {
  for (uint8_t i = 0; i < 9; ++i) {
    if (updateInput(buttons[i])) {
      handleButtonTransition(
        i,
        buttons[i].stableState == LOW
      );
    }
  }

  handleEncoder();
  handleTouchChanges();

  delay(1);
}
