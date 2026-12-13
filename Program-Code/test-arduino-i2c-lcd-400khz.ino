#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// Common I2C LCD addresses: 0x27 or 0x3F
#define LCD_ADDRESS 0x3F

// Change to 16, 2 if using a 16x2 LCD
LiquidCrystal_I2C lcd(LCD_ADDRESS, 16, 2);

void setup()
{
  // Initialize I2C
  Wire.begin();

  // Set I2C clock to 400 kHz
  Wire.setClock(400000UL);

  // Initialize LCD
  lcd.init();
  lcd.backlight();

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("I2C LCD TEST");

  lcd.setCursor(0, 1);
  lcd.print("400 kHz OK");
}

void loop()
{
  static unsigned long counter = 0;

  lcd.setCursor(0, 0);
  lcd.print("I2C 400kHz TEST");

  lcd.setCursor(0, 1);
  lcd.print("Count: ");
  lcd.print(counter++);
  lcd.print("   ");

  delay(1000);
}