
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <util/atomic.h>

// =====================================================
// CONFIGURATION
// =====================================================

#define DDS_CLOCK_HZ 125000000ULL

// Reference oscillator calibration
// 1000 PPB = 1 PPM
// Positive = reference oscillator runs fast
#define DDS_CAL_PPB 0L

#define FREQ_MIN  1000000UL
#define FREQ_MAX 30000000UL

// for PCF
#define LCD_ADDRESS 0x3F
#define I2C_CLOCK 400000UL

#define CONTROL_PERIOD_US 1000UL
#define LCD_PERIOD_MS 100UL
#define BUTTON_DEBOUNCE_MS 30UL

// =====================================================
// AD9850 PORTB CONNECTIONS
// =====================================================

// D8  = PB0 = W_CLK
// D9  = PB1 = FQ_UD
// D10 = PB2 = FDATA
// D11 = PB3 = RESET

#define W_CLK_BIT PB0
#define FQ_UD_BIT PB1
#define FDATA_BIT PB2
#define RESET_BIT PB3

#define DDS_PORT_MASK 0x0F

// =====================================================
// ENCODER CONNECTIONS
// =====================================================

#define ENC_A 2
#define ENC_B 3
#define ENC_S 4
// uncomment if encoder pull up resistors are powered by
// 5V from pin 7
#define ENC_V 7

// =====================================================
// LCD
// =====================================================

LiquidCrystal_I2C lcd(LCD_ADDRESS, 16, 2);

// =====================================================
// VFO VARIABLES
// =====================================================

uint32_t frequency = 7100000UL;

const uint32_t tuningSteps[7] = {
  1UL,
  10UL,
  100UL,
  1000UL,
  10000UL,
  100000UL,
  1000000UL
};

const uint8_t NUM_STEPS = 7;

uint8_t stepIndex = 3;

uint32_t tuningStep = 1000UL;

// =====================================================
// ENCODER VARIABLES
// =====================================================

volatile int16_t encoderTransitions = 0;
volatile uint8_t encoderOldState = 0;

int32_t encoderRemainder = 0;

// =====================================================
// SOFTWARE SCHEDULER
// =====================================================

uint32_t lastControlMicros = 0;
uint32_t lastLCDMillis = 0;

// =====================================================
// BUTTON VARIABLES
// =====================================================

bool buttonRawLast = HIGH;
bool buttonStable = HIGH;

uint32_t buttonChangeTime = 0;

// =====================================================
// DISPLAY VARIABLES
// =====================================================

uint32_t previousFrequency = 0xFFFFFFFFUL;
uint8_t previousStep = 255;

// =====================================================
// AD9850 CALIBRATION
// =====================================================

uint64_t getCalibratedClock() {
  int64_t correction =
    1000000000LL + (int64_t)DDS_CAL_PPB;

  if (correction <= 0)
    correction = 1000000000LL;

  return (DDS_CLOCK_HZ * (uint64_t)correction)
         / 1000000000ULL;
}

// =====================================================
// AD9850 LOW LEVEL
// =====================================================

inline void ddsClockPulse() {
  PORTB |= _BV(W_CLK_BIT);
  PORTB &= ~_BV(W_CLK_BIT);
}

inline void ddsUpdatePulse() {
  PORTB |= _BV(FQ_UD_BIT);
  PORTB &= ~_BV(FQ_UD_BIT);
}

void initDDS() {
  DDRB |= DDS_PORT_MASK;

  PORTB &= ~DDS_PORT_MASK;

  PORTB |= _BV(RESET_BIT);
  delayMicroseconds(5);

  PORTB &= ~_BV(RESET_BIT);

  ddsClockPulse();
  ddsUpdatePulse();
  ddsClockPulse();

  delayMicroseconds(5);
}

// =====================================================
// AD9850 SERIAL PROGRAMMING
// =====================================================

void sendDDSByte(uint8_t data) {
  for (uint8_t i = 0; i < 8; i++) {
    if (data & 0x01)
      PORTB |= _BV(FDATA_BIT);
    else
      PORTB &= ~_BV(FDATA_BIT);

    ddsClockPulse();

    data >>= 1;
  }
}

void setDDSFrequency(uint32_t freq) {
  uint64_t clock = getCalibratedClock();

  uint64_t numerator =
    ((uint64_t)freq << 32);

  uint32_t tuningWord =
    (uint32_t)(numerator / clock);

  sendDDSByte((uint8_t)tuningWord);
  sendDDSByte((uint8_t)(tuningWord >> 8));
  sendDDSByte((uint8_t)(tuningWord >> 16));
  sendDDSByte((uint8_t)(tuningWord >> 24));

  // Phase 0, power-down disabled
  sendDDSByte(0x00);

  ddsUpdatePulse();
}

// =====================================================
// ROTARY ENCODER INTERRUPT
// =====================================================

const int8_t encoderTable[16] = {
  0, -1, 1, 0,
  1, 0, 0, -1,
  -1, 0, 0, 1,
  0, 1, -1, 0
};

void encoderISR() {
  uint8_t newState = (PIND >> 2) & 0x03;

  uint8_t index =
    (encoderOldState << 2) | newState;

  encoderTransitions += encoderTable[index];

  encoderOldState = newState;
}

// =====================================================
// ENCODER INITIALIZATION
// =====================================================

void initEncoder() {
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(ENC_S, INPUT_PULLUP);
#ifdef ENC_V
  pinMode(ENC_V, OUTPUT);
  digitalWrite(ENC_V, HIGH);
#endif
  encoderOldState = (PIND >> 2) & 0x03;

  buttonRawLast = digitalRead(ENC_S);
  buttonStable = buttonRawLast;

  attachInterrupt(
    digitalPinToInterrupt(ENC_A),
    encoderISR,
    CHANGE);

  attachInterrupt(
    digitalPinToInterrupt(ENC_B),
    encoderISR,
    CHANGE);
}

// =====================================================
// ENCODER PROCESSING
// =====================================================

void processEncoder() {
  int16_t transitions;

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    transitions = encoderTransitions;
    encoderTransitions = 0;
  }

  encoderRemainder += transitions;

  int32_t detents = encoderRemainder / 4;

  encoderRemainder %= 4;

  if (detents == 0)
    return;

  int64_t newFrequency =
    (int64_t)frequency + ((int64_t)detents * tuningStep);

  if (newFrequency < FREQ_MIN)
    newFrequency = FREQ_MIN;

  if (newFrequency > FREQ_MAX)
    newFrequency = FREQ_MAX;

  frequency = (uint32_t)newFrequency;
}

// =====================================================
// BUTTON PROCESSING
// =====================================================

void processButton(uint32_t now) {
  bool raw = digitalRead(ENC_S);

  if (raw != buttonRawLast) {
    buttonRawLast = raw;
    buttonChangeTime = now;
  }

  if ((uint32_t)(now - buttonChangeTime)
      >= BUTTON_DEBOUNCE_MS) {
    if (buttonStable != raw) {
      buttonStable = raw;

      if (buttonStable == LOW) {
        stepIndex++;

        if (stepIndex >= NUM_STEPS)
          stepIndex = 0;

        tuningStep = tuningSteps[stepIndex];
      }
    }
  }
}

// =====================================================
// LCD UPDATE
// =====================================================

void updateLCD() {
  if (frequency != previousFrequency) {
    previousFrequency = frequency;

    uint32_t MHz = frequency / 1000000UL;
    uint32_t remainder = frequency % 1000000UL;

    char buffer[17];

    snprintf(
      buffer,
      sizeof(buffer),
      "F:%2lu.%06luMHz",
      (unsigned long)MHz,
      (unsigned long)remainder);

    lcd.setCursor(0, 0);
    lcd.print(buffer);
    lcd.print("  ");
  }

  if (stepIndex != previousStep) {
    previousStep = stepIndex;

    char buffer[17];

    if (tuningStep >= 1000000UL) {
      snprintf(buffer, sizeof(buffer),
               "STEP: %luMHz",
               (unsigned long)(tuningStep / 1000000UL));
    } else if (tuningStep >= 1000UL) {
      snprintf(buffer, sizeof(buffer),
               "STEP: %lukHz",
               (unsigned long)(tuningStep / 1000UL));
    } else {
      snprintf(buffer, sizeof(buffer),
               "STEP: %luHz",
               (unsigned long)tuningStep);
    }

    lcd.setCursor(0, 1);
    lcd.print(buffer);
    lcd.print("       ");
  }
}

// =====================================================
// 1 kHz SOFTWARE CONTROL LOOP
// =====================================================

void controlLoop1kHz() {
  uint32_t now = millis();

  // 1. Encoder
  processEncoder();

  // 2. Pushbutton
  processButton(now);

  // 3. DDS frequency update
  static uint32_t lastDDSFrequency = 0xFFFFFFFFUL;

  if (frequency != lastDDSFrequency) {
    lastDDSFrequency = frequency;
    setDDSFrequency(frequency);
  }

  // 4. LCD refresh at 10 Hz
  if ((uint32_t)(now - lastLCDMillis)
      >= LCD_PERIOD_MS) {
    lastLCDMillis = now;
    updateLCD();
  }
}

// =====================================================
// SETUP
// =====================================================

void setup() {
  Wire.begin();
  Wire.setClock(I2C_CLOCK);

  lcd.init();
  lcd.backlight();

  lcd.setCursor(0, 0);
  lcd.print("AD9850 DDS VFO");

  lcd.setCursor(0, 1);
  lcd.print("Initializing...");

  initEncoder();

  initDDS();

  setDDSFrequency(frequency);

  lcd.clear();
  updateLCD();

  lastControlMicros = micros();
}

// =====================================================
// MAIN LOOP - NO HARDWARE TIMER
// =====================================================

void loop() {
  uint32_t now = micros();

  if ((uint32_t)(now - lastControlMicros)
      >= CONTROL_PERIOD_US) {
    lastControlMicros += CONTROL_PERIOD_US;

    controlLoop1kHz();
  }
}
