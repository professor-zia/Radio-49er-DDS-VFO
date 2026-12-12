
/*
  ============================================================
              AD9850 DDS FREQUENCY GENERATOR
              ARDUINO UNO - ATmega328P
  ============================================================

  FEATURES:
    1. AD9850 frequency range: 1 MHz to 30 MHz
    2. Hardware SPI communication
    3. Timer1 CTC interrupt: 1 ms (1 kHz)
    4. Rotary encoder on INT0 and INT1
    5. 2 ms encoder transition-time filter
    6. 30 ms push-button debounce
    7. I2C 16x2 LCD
    8. Selectable frequency steps
    9. DDS updated only when frequency changes
   10. No delay() in normal operation

  ============================================================
  PIN CONNECTIONS
  ============================================================

  AD9850:
    W_CLK  = D13 SCK
    DATA   = D11 MOSI
    FQ_UD  = D9
    RESET  = D8

  ENCODER:
    CLK    = D2 INT0
    DT     = D3 INT1
    SWITCH = D4

  LCD:
    SDA    = A4
    SCL    = A5

  IMPORTANT:
    Timer1 is reserved for the 1 ms scheduler.
    D10 must be OUTPUT to maintain SPI master mode.
*/


#include <SPI.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <avr/interrupt.h>


// ============================================================
// PIN DEFINITIONS
// ============================================================

#define DDS_FQ_UD 9
#define DDS_RESET 8
#define DDS_WCLK 13

#define ENC_A 2
#define ENC_B 3
#define ENC_SW 4

#define SPI_SS_PIN 10


// ============================================================
// LCD CONFIGURATION
// ============================================================

LiquidCrystal_I2C lcd(0x3F, 16, 2);


// ============================================================
// AD9850 REFERENCE CLOCK
// ============================================================

// Calibrate this value against the actual reference oscillator.

#define DDS_CLOCK 125000000UL


// ============================================================
// FREQUENCY SETTINGS
// ============================================================

const uint32_t FREQ_MIN = 1000000UL;
const uint32_t FREQ_MAX = 30000000UL;

uint32_t frequency = 10000000UL;

// Frequency increments.

const uint32_t steps[] = {
  1UL,       // 1 Hz
  10UL,      // 10 Hz
  100UL,     // 100 Hz
  1000UL,    // 1 kHz
  10000UL,   // 10 kHz
  100000UL,  // 100 kHz
  1000000UL  // 1 MHz
};

const byte NUM_STEPS =
  sizeof(steps) / sizeof(steps[0]);

byte stepIndex = 3;  // Initial step = 1 kHz


// ============================================================
// TIMER1 CONFIGURATION
// ============================================================

// Timer1 generates an interrupt every 1 ms.

volatile uint8_t pendingTicks = 0;

// 16 MHz / 64 = 250 kHz
// 250 counts = 1 ms
// OCR1A = 249

#define TIMER1_COMPARE 249


// ============================================================
// ENCODER CONFIGURATION
// ============================================================

// Minimum time between accepted transitions.

#define ENCODER_FILTER_US 2000UL

// Encoder transition counter.

volatile int32_t encoderCount = 0;

// Last observed quadrature state.

volatile uint8_t encoderOldState = 0;

// Time of the previous observed state change.

volatile uint32_t encoderLastEdgeTime = 0;


// ============================================================
// PUSH BUTTON CONFIGURATION
// ============================================================

#define BUTTON_DEBOUNCE_MS 30

uint32_t lastButtonTime = 0;

bool lastButtonState = HIGH;
bool buttonStableState = HIGH;


// ============================================================
// LCD CONTROL
// ============================================================

bool displayUpdate = true;


// ============================================================
// TIMER1 INTERRUPT SERVICE ROUTINE
// ============================================================

// Runs every 1 ms.
//
// Keep this ISR short.
// No SPI, I2C, LCD or frequency calculations here.

ISR(TIMER1_COMPA_vect) {

  // Saturating tick counter.

  if (pendingTicks < 255) {
    pendingTicks++;
  }
}


// ============================================================
// TIMER1 INITIALIZATION
// ============================================================

void initTimer1() {

  cli();

  TCCR1A = 0;
  TCCR1B = 0;

  TCNT1 = 0;

  OCR1A = TIMER1_COMPARE;

  // Clear pending compare flag.

  TIFR1 = _BV(OCF1A);

  // Enable Compare Match A interrupt.

  TIMSK1 = _BV(OCIE1A);

  // CTC mode, prescaler 64.

  TCCR1B =
    _BV(WGM12) | _BV(CS11) | _BV(CS10);

  sei();
}


// ============================================================
// TIMER TICK HANDLER
// ============================================================

bool getTimerTick() {

  bool available = false;

  // Preserve previous interrupt state.

  uint8_t oldSREG = SREG;

  cli();

  if (pendingTicks > 0) {

    pendingTicks--;

    available = true;
  }

  SREG = oldSREG;

  return available;
}


// ============================================================
// AD9850 HARDWARE RESET
// ============================================================

void ddsReset() {

  digitalWrite(DDS_RESET, HIGH);

  delayMicroseconds(5);

  digitalWrite(DDS_RESET, LOW);

  delayMicroseconds(5);

  // W_CLK pulse.

  digitalWrite(DDS_WCLK, HIGH);
  digitalWrite(DDS_WCLK, LOW);

  // FQ_UD pulse.

  digitalWrite(DDS_FQ_UD, HIGH);
  digitalWrite(DDS_FQ_UD, LOW);
}


// ============================================================
// AD9850 FREQUENCY PROGRAMMING
// ============================================================

void ddsSetFrequency(uint32_t freq) {

  // Calculate 32-bit frequency tuning word.
  //
  // FTW = Frequency * 2^32 / DDS_CLOCK

  uint32_t tuningWord =
    (uint32_t)(((uint64_t)freq << 32) / DDS_CLOCK);

  digitalWrite(DDS_FQ_UD, LOW);

  // AD9850 serial interface:
  // LSB first
  // SPI mode 0
  // SPI clock = 2 MHz

  SPI.beginTransaction(
    SPISettings(2000000, LSBFIRST, SPI_MODE0));

  // Send 32-bit tuning word.

  SPI.transfer((uint8_t)tuningWord);

  SPI.transfer((uint8_t)(tuningWord >> 8));

  SPI.transfer((uint8_t)(tuningWord >> 16));

  SPI.transfer((uint8_t)(tuningWord >> 24));

  // Control byte:
  // Phase = 0
  // Power-down = 0

  SPI.transfer(0x00);

  SPI.endTransaction();

  // Rising edge updates DDS output.

  digitalWrite(DDS_FQ_UD, HIGH);

  digitalWrite(DDS_FQ_UD, LOW);
}


// ============================================================
// QUADRATURE DECODING TABLE
// ============================================================

// The table returns:
// +1 = clockwise transition
// -1 = counterclockwise transition
//  0 = invalid or unchanged transition

const int8_t encoderTable[16] = {

  0, -1, 1, 0,
  1, 0, 0, -1,
  -1, 0, 0, 1,
  0, 1, -1, 0
};


// ============================================================
// ENCODER INTERRUPT SERVICE ROUTINE
// ============================================================

// Both D2 and D3 trigger this ISR.
//
// The 2 ms filter rejects transitions occurring too
// quickly after the previous observed transition.
//
// The previous physical state is tracked even when
// a transition is rejected, allowing the decoder
// to resynchronize after contact bounce.
//
// Do not use LCD, SPI, Serial or delay() inside ISR.

void encoderISR() {

  // Read current encoder state.

  uint8_t state =
    (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);

  // Ignore duplicate state.

  if (state == encoderOldState) {
    return;
  }

  // Save previous state.

  uint8_t previousState = encoderOldState;

  // Update observed state, even if filtered.

  encoderOldState = state;

  // Read time in microseconds.

  uint32_t currentTime = micros();

  // Calculate elapsed time.

  uint32_t elapsed =
    currentTime - encoderLastEdgeTime;

  // Update timestamp for every physical transition.

  encoderLastEdgeTime = currentTime;

  // Reject transitions occurring within 2 ms.

  if (elapsed < ENCODER_FILTER_US) {
    return;
  }

  // Build quadrature transition index.

  uint8_t transition =
    (previousState << 2) | state;

  // Decode direction.

  int8_t movement = encoderTable[transition];

  // Add valid movement.

  if (movement != 0) {

    encoderCount += movement;
  }
}


// ============================================================
// ENCODER PROCESSING
// ============================================================

// This function runs outside the ISR.
//
// Four quadrature transitions normally represent
// one mechanical encoder detent.

void processEncoder() {

  static int32_t previousCount = 0;

  int32_t currentCount;

  // Atomically read 32-bit counter.

  uint8_t oldSREG = SREG;

  cli();

  currentCount = encoderCount;

  SREG = oldSREG;

  int32_t difference =
    currentCount - previousCount;

  // Calculate complete detents.

  int32_t detents = difference / 4;

  if (detents == 0) {
    return;
  }

  previousCount += detents * 4;

  // Calculate new frequency.

  int64_t newFrequency =
    (int64_t)frequency + ((int64_t)detents * steps[stepIndex]);

  // Enforce frequency limits.

  if (newFrequency < FREQ_MIN) {
    newFrequency = FREQ_MIN;
  }

  if (newFrequency > FREQ_MAX) {
    newFrequency = FREQ_MAX;
  }

  frequency = (uint32_t)newFrequency;

  // Update DDS.

  ddsSetFrequency(frequency);

  // Request LCD update.

  displayUpdate = true;
}


// ============================================================
// ENCODER PUSH BUTTON DEBOUNCE
// ============================================================

// Button is active LOW.
//
// Pressing the button changes frequency step.

void readButton() {

  bool reading = digitalRead(ENC_SW);

  // Detect electrical state change.

  if (reading != lastButtonState) {

    lastButtonTime = millis();

    lastButtonState = reading;
  }

  // Check stable time.

  if ((uint32_t)(millis() - lastButtonTime)
      >= BUTTON_DEBOUNCE_MS) {

    if (reading != buttonStableState) {

      buttonStableState = reading;

      // Button pressed.

      if (buttonStableState == LOW) {

        stepIndex++;

        if (stepIndex >= NUM_STEPS) {
          stepIndex = 0;
        }

        displayUpdate = true;
      }
    }
  }
}


// ============================================================
// LCD DISPLAY UPDATE
// ============================================================

void updateDisplay() {

  char buffer[17];

  // Calculate MHz and fractional kHz.

  uint32_t mhz =
    frequency / 1000000UL;

  uint32_t khz =
    (frequency % 1000000UL) / 1000UL;

  // First line: frequency.

  snprintf(
    buffer,
    sizeof(buffer),
    "%02lu.%03lu MHz",
    (unsigned long)mhz,
    (unsigned long)khz);

  lcd.setCursor(0, 0);

  lcd.print("FREQ:");

  lcd.print(buffer);

  // Second line: selected step.

  lcd.setCursor(0, 1);

  lcd.print("STEP:");

  lcd.setCursor(5, 1);

  if (steps[stepIndex] >= 1000000UL) {

    lcd.print(
      steps[stepIndex] / 1000000UL);

    lcd.print(" MHz ");

  }

  else if (steps[stepIndex] >= 1000UL) {

    lcd.print(
      steps[stepIndex] / 1000UL);

    lcd.print(" kHz ");

  }

  else {

    lcd.print(steps[stepIndex]);

    lcd.print(" Hz  ");
  }

  // Clear remaining characters.

  lcd.print("    ");
}


// ============================================================
// SETUP
// ============================================================

void setup() {

  // ---------------- AD9850 ----------------

  pinMode(DDS_FQ_UD, OUTPUT);

  pinMode(DDS_RESET, OUTPUT);

  pinMode(DDS_WCLK, OUTPUT);

  digitalWrite(DDS_FQ_UD, LOW);

  digitalWrite(DDS_RESET, LOW);

  digitalWrite(DDS_WCLK, LOW);


  // ---------------- SPI ----------------

  // D10 must remain OUTPUT to keep hardware SPI
  // operating in master mode, even though FQ_UD
  // is connected to D9.

  pinMode(SPI_SS_PIN, OUTPUT);

  digitalWrite(SPI_SS_PIN, HIGH);

  SPI.begin();


  // ---------------- ENCODER ----------------

  pinMode(ENC_A, INPUT_PULLUP);

  pinMode(ENC_B, INPUT_PULLUP);

  pinMode(ENC_SW, INPUT_PULLUP);

  // Read initial quadrature state.

  encoderOldState =
    (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);

  encoderLastEdgeTime = micros();

  // Enable INT0 and INT1.

  attachInterrupt(
    digitalPinToInterrupt(ENC_A),
    encoderISR,
    CHANGE);

  attachInterrupt(
    digitalPinToInterrupt(ENC_B),
    encoderISR,
    CHANGE);


  // ---------------- I2C LCD ----------------

  Wire.begin();

  lcd.init();

  lcd.backlight();

  lcd.clear();

  lcd.setCursor(0, 0);

  lcd.print("AD9850 DDS");

  lcd.setCursor(0, 1);

  lcd.print("Initializing");


  // ---------------- AD9850 INITIALIZATION ----------------

  ddsReset();

  ddsSetFrequency(frequency);


  // ---------------- INITIAL DISPLAY ----------------

  lcd.clear();

  updateDisplay();

  displayUpdate = false;


  // ---------------- TIMER1 ----------------

  // Start 1 ms scheduler after initialization.

  initTimer1();
}


// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

  // Process each pending 1 ms scheduler tick.

  while (getTimerTick()) {

    // Read accumulated encoder movement.

    processEncoder();

    // Check encoder push button.

    readButton();

    // Update LCD only when required.

    if (displayUpdate) {

      updateDisplay();

      displayUpdate = false;
    }
  }
}
