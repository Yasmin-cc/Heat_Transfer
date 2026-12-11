/*
============================================================
        THERMAL MANAGEMENT OF A BATTERY-POWERED
                    MEDICAL PAYLOAD POD
============================================================

Ain Shams University
 Faculty of Engineering
 Heat Transfer - Fall 2026
Team Members:
1. [Yasmin Hatem Mohamed 2401392]
2. [Habiba Tamer Yehia 2300088]
3. [Kholoud Ahmed Mohamed 2400362]
4. [Omnia Mohamed Ramadan2401200]
5. [Habiba Sayed 2400442]
Date: 12/12/2026
================

============================================================
*/

// ==========================================================
// 1. LIBRARIES
// ==========================================================

// Library for DHT11 temperature sensors.
#include <DHT.h>

// Libraries for I2C communication and LCD operation.
#include <Wire.h>
#include <LiquidCrystal_I2C.h>


// ==========================================================
// 2. PIN DEFINITIONS
// ==========================================================

// Temperature sensor pins.
#define POWER_DHT_PIN    5
#define CONTROL_DHT_PIN  6
#define PLANT_DHT_PIN    7

// Output pins.
#define WARNING_LED_PIN  10
#define FAN_PIN          8
#define HEATER_PIN       9
#define BLOWER_PIN       3

// Analog input for battery voltage measurement.
#define BATTERY_PIN      A2


// ==========================================================
// 3. SENSOR AND LCD OBJECTS
// ==========================================================

// Define the type of temperature sensors.
#define DHT_TYPE DHT11

// Create an object for each temperature sensor.
DHT powerDHT(POWER_DHT_PIN, DHT_TYPE);
DHT controlDHT(CONTROL_DHT_PIN, DHT_TYPE);
DHT plantDHT(PLANT_DHT_PIN, DHT_TYPE);

// Initialize the 16x2 I2C LCD at address 0x27.
LiquidCrystal_I2C lcd(0x27, 16, 2);


// ==========================================================
// 4. TEMPERATURE AND ELECTRICAL LIMITS
// ==========================================================

// Temperature at which cooling starts and heater turns OFF.
const float CONTROL_TEMP = 30.0;

// Temperature at which the LED starts fast blinking.
const float WARNING_TEMP = 30.0;

// Maximum safety temperature.
const float SAFETY_TEMP = 40.0;

// Minimum allowed battery voltage.
const float LOW_BATTERY_VOLTAGE = 5.0;

// Voltage divider conversion parameters.
const float VOLTAGE_DIVIDER_RATIO = 2.0;
const float ADC_REFERENCE = 5.0;

// Equivalent resistance of the two parallel heater resistors.
const float HEATER_EQ_RESISTANCE = 4.0;

// Full heater output using 8-bit PWM.
const int HEATER_FULL_PWM = 255;


// ==========================================================
// 5. TIMING SETTINGS
// ==========================================================

// Temperature sensors are read every 2 seconds.
const unsigned long SENSOR_INTERVAL = 2000;

// LCD information is updated every 1.5 seconds.
const unsigned long LCD_INTERVAL = 1500;

// Serial Plotter data is sent every 2 seconds.
const unsigned long SERIAL_INTERVAL = 2000;

// LED blinking intervals.
// These values represent the time between LED state changes.
const unsigned long FAST_BLINK_INTERVAL = 200;
const unsigned long SLOW_BLINK_INTERVAL = 1000;


// ==========================================================
// 6. GLOBAL VARIABLES
// ==========================================================

// Variables storing the three sensor readings.
float powerTemp = NAN;
float controlTemp = NAN;
float plantTemp = NAN;

// Highest temperature among the three modules.
float maximumTemp = NAN;

// Measured battery voltage.
float batteryVoltage = 0.0;

// Estimated electrical parameters of the heater.
float heaterDutyPercent = 0.0;
float estimatedHeaterCurrent = 0.0;
float estimatedHeaterPower = 0.0;

// System condition flags.
bool sensorError = false;
bool lowBattery = false;
bool safetyTemperature = false;

// Control status variables.
bool coolingStarted = false;
bool coolingON = false;
bool heaterON = false;

bool systemWarning = false;

// PWM value applied to the heater.
int heaterPWM = 0;

// Time tracking variables for non-blocking operation.
unsigned long previousSensorTime = 0;
unsigned long previousLCDTime = 0;
unsigned long previousSerialTime = 0;
unsigned long previousBlinkTime = 0;

// Ensures that the first sensor reading happens immediately.
bool firstSensorRead = true;

// Stores the current LED state.
bool ledState = true;

// Selects which LCD information page is displayed.
int lcdPage = 0;


// ==========================================================
// 7. SETUP FUNCTION
// ==========================================================

void setup() {

  // Start serial communication at 9600 baud.
  Serial.begin(9600);

  // Initialize all three DHT11 sensors.
  powerDHT.begin();
  controlDHT.begin();
  plantDHT.begin();

  // Initialize the LCD and turn on its backlight.
  lcd.init();
  lcd.backlight();

  // Configure output pins.
  pinMode(WARNING_LED_PIN, OUTPUT);
  pinMode(FAN_PIN, OUTPUT);
  pinMode(HEATER_PIN, OUTPUT);
  pinMode(BLOWER_PIN, OUTPUT);

  // Set safe initial output states.
  digitalWrite(FAN_PIN, LOW);
  digitalWrite(BLOWER_PIN, LOW);
  digitalWrite(WARNING_LED_PIN, HIGH);

  // Keep the heater OFF until the first valid readings
  // and battery voltage have been checked.
  analogWrite(HEATER_PIN, 0);

  // Display an initialization message on the LCD.
  lcd.setCursor(0, 0);
  lcd.print("Thermal System");

  lcd.setCursor(0, 1);
  lcd.print("Initializing...");

  delay(2000);
}


// ==========================================================
// 8. READ TEMPERATURE SENSORS
// ==========================================================

void readTemperatures() {

  // Read temperature from each DHT11 sensor.
  powerTemp = powerDHT.readTemperature();
  controlTemp = controlDHT.readTemperature();
  plantTemp = plantDHT.readTemperature();

  // Check whether any sensor returned an invalid reading.
  sensorError =
    isnan(powerTemp) ||
    isnan(controlTemp) ||
    isnan(plantTemp);

  if (sensorError) {

    // An invalid reading makes the maximum temperature
    // unavailable for normal temperature control.
    maximumTemp = NAN;

  }
  else {

    // Find the highest temperature among the three modules.
    // This value is used for the heating and cooling decisions.
    maximumTemp = max(
      powerTemp,
      max(controlTemp, plantTemp)
    );

  }
}


// ==========================================================
// 9. READ BATTERY VOLTAGE
// ==========================================================

void readBatteryVoltage() {

  // Read the analog signal from the voltage divider.
  int adcValue = analogRead(BATTERY_PIN);

  // Convert the ADC reading into the voltage at pin A0.
  float measuredVoltage =
    (adcValue * ADC_REFERENCE) / 1023.0;

  // Calculate the actual battery voltage using
  // the voltage divider ratio.
  batteryVoltage =
    measuredVoltage * VOLTAGE_DIVIDER_RATIO;

  // Check whether the battery voltage is below the limit.
  lowBattery =
    (batteryVoltage < LOW_BATTERY_VOLTAGE);
}


// ==========================================================
// 10. HEATER, FAN AND BLOWER CONTROL
// ==========================================================

void controlCoolingAndHeater() {

  // Check whether the maximum temperature has reached
  // the safety limit of 40 C.
  safetyTemperature =
    (!sensorError && maximumTemp >= SAFETY_TEMP);

  // Start cooling when:
  // 1. Any sensor reports an error.
  // 2. The maximum temperature reaches 30 C or higher.
  //
  // Once cooling starts, it remains ON until reset or
  // power is switched OFF.
  if (sensorError || maximumTemp >= CONTROL_TEMP) {

    coolingStarted = true;

  }

  // Keep cooling active after it has started.
  coolingON = coolingStarted;

  // Turn the heater OFF if:
  // 1. A sensor error occurs.
  // 2. The safety temperature is reached.
  // 3. The battery voltage is too low.
  if (sensorError ||
      safetyTemperature ||
      lowBattery) {

    heaterON = false;

  }

  // If the maximum temperature is below 30 C,
  // the heater is allowed to turn ON.
  else if (maximumTemp < CONTROL_TEMP) {

    heaterON = true;

  }

  // At 30 C or above, the heater remains OFF.
  else {

    heaterON = false;

  }

  // Convert the heater ON/OFF state into a PWM value.
  // 255 = full heater output.
  // 0   = heater OFF.
  heaterPWM = heaterON ? HEATER_FULL_PWM : 0;

  // Apply the PWM signal to the heater MOSFET.
  analogWrite(HEATER_PIN, heaterPWM);

  // Control the fan and blower independently.
  // Both remain ON after cooling has started.
  digitalWrite(FAN_PIN, coolingON ? HIGH : LOW);
  digitalWrite(BLOWER_PIN, coolingON ? HIGH : LOW);
}


// ==========================================================
// 11. CALCULATE HEATER DUTY CYCLE, CURRENT AND POWER
// ==========================================================

void calculateHeaterPower() {

  // Calculate heater duty cycle as a percentage.
  heaterDutyPercent =
    (heaterPWM / 255.0) * 100.0;

  // Convert PWM value into a fraction between 0 and 1.
  float dutyFraction =
    heaterPWM / 255.0;

  // Estimate heater current using Ohm's law
  // and the heater duty fraction.
  estimatedHeaterCurrent =
    (batteryVoltage / HEATER_EQ_RESISTANCE)
    * dutyFraction;

  // Estimate heater electrical power.
  // P = V^2 / R multiplied by the duty fraction.
  estimatedHeaterPower =
    (batteryVoltage * batteryVoltage /
    HEATER_EQ_RESISTANCE) * dutyFraction;
}


// ==========================================================
// 12. WARNING LED CONTROL
// ==========================================================

void controlLED() {

  // Fast blinking is required when the maximum temperature
  // reaches or exceeds 30 C.
  bool highTemperature =
    (!sensorError && maximumTemp >= WARNING_TEMP);

  // The system is considered in a warning state if
  // there is a sensor error, low battery, or high temperature.
  systemWarning =
    sensorError ||
    lowBattery ||
    highTemperature;

  unsigned long currentTime = millis();

  // PRIORITY 1:
  // Fast blinking if a sensor error occurs or the
  // maximum temperature reaches 30 C or higher.
  if (sensorError || highTemperature) {

    if (currentTime - previousBlinkTime >=
        FAST_BLINK_INTERVAL) {

      previousBlinkTime = currentTime;

      // Change the LED state.
      ledState = !ledState;

      digitalWrite(WARNING_LED_PIN, ledState);

    }

  }

  // PRIORITY 2:
  // Slow blinking if the battery voltage is low.
  else if (lowBattery) {

    if (currentTime - previousBlinkTime >=
        SLOW_BLINK_INTERVAL) {

      previousBlinkTime = currentTime;

      // Change the LED state.
      ledState = !ledState;

      digitalWrite(WARNING_LED_PIN, ledState);

    }

  }

  // NORMAL CONDITION:
  // Keep the LED continuously ON.
  else {

    ledState = true;

    digitalWrite(WARNING_LED_PIN, HIGH);

  }
}


// ==========================================================
// 13. LCD DISPLAY
// ==========================================================

void displayLCD() {

  // Clear the previous LCD information.
  lcd.clear();

  // PAGE 0:
  // Display the three individual sensor temperatures.
  if (lcdPage == 0) {

    lcd.setCursor(0, 0);
    lcd.print("P:");

    if (isnan(powerTemp)) lcd.print("ERR");
    else lcd.print(powerTemp, 1);

    lcd.print(" C:");

    if (isnan(controlTemp)) lcd.print("ERR");
    else lcd.print(controlTemp, 1);

    lcd.setCursor(0, 1);
    lcd.print("Plant:");

    if (isnan(plantTemp)) lcd.print("ERR");
    else lcd.print(plantTemp, 1);

    lcd.print(" C");

  }

  // PAGE 1:
  // Display maximum temperature and battery voltage.
  else if (lcdPage == 1) {

    lcd.setCursor(0, 0);
    lcd.print("Max Temp:");

    if (isnan(maximumTemp)) lcd.print("ERR");
    else lcd.print(maximumTemp, 1);

    lcd.print(" C");

    lcd.setCursor(0, 1);
    lcd.print("Battery:");
    lcd.print(batteryVoltage, 1);
    lcd.print(" V");

  }

  // PAGE 2:
  // Display heater and cooling system status.
  else if (lcdPage == 2) {

    lcd.setCursor(0, 0);
    lcd.print("Heater:");

    lcd.print(heaterON ? "ON " : "OFF");

    lcd.print(" ");
    lcd.print(heaterDutyPercent, 0);
    lcd.print("%");

    lcd.setCursor(0, 1);
    lcd.print("Cooling:");

    lcd.print(coolingON ? "ON" : "OFF");

  }

  // PAGE 3:
  // Display estimated heater power and current.
  else if (lcdPage == 3) {

    lcd.setCursor(0, 0);
    lcd.print("Power:");
    lcd.print(estimatedHeaterPower, 1);
    lcd.print(" W");

    lcd.setCursor(0, 1);
    lcd.print("Current:");
    lcd.print(estimatedHeaterCurrent, 2);
    lcd.print(" A");

  }

  // Move to the next LCD page.
  lcdPage++;

  // Return to the first page after page 3.
  if (lcdPage > 3) {
    lcdPage = 0;
  }
}


// ==========================================================
// 14. SERIAL PLOTTER OUTPUT
// ==========================================================

void displayPlotter() {

  // Send the Power Module temperature.
  Serial.print("Power:");
  Serial.print(isnan(powerTemp) ? -1 : powerTemp);

  // Send the Control Module temperature.
  Serial.print("\tControl:");
  Serial.print(isnan(controlTemp) ? -1 : controlTemp);

  // Send the Plant Module temperature.
  Serial.print("\tPlant:");
  Serial.print(isnan(plantTemp) ? -1 : plantTemp);

  // Send a fixed 30 C reference line.
  // This allows comparison of all temperatures
  // with the control temperature in the Serial Plotter.
  Serial.print("\tLimit30:");
  Serial.println(30.0);

}


// ==========================================================
// 15. MAIN LOOP
// ==========================================================

void loop() {

  // Read the current operating time in milliseconds.
  unsigned long currentTime = millis();

  // --------------------------------------------------------
  // A. TEMPERATURE AND BATTERY MONITORING
  // --------------------------------------------------------

  // Perform the first reading immediately after startup.
  // Then repeat the readings every 2 seconds.
  if (firstSensorRead ||
      currentTime - previousSensorTime >= SENSOR_INTERVAL) {

    firstSensorRead = false;

    previousSensorTime = currentTime;

    // Read all three temperature sensors.
    readTemperatures();

    // Measure battery voltage.
    readBatteryVoltage();

    // Apply heater, fan and blower control decisions.
    controlCoolingAndHeater();

    // Calculate estimated heater duty cycle, current and power.
    calculateHeaterPower();

  }

  // --------------------------------------------------------
  // B. LCD UPDATE
  // --------------------------------------------------------

  // Update the LCD every 1.5 seconds.
  if (currentTime - previousLCDTime >= LCD_INTERVAL) {

    previousLCDTime = currentTime;

    displayLCD();

  }

  // --------------------------------------------------------
  // C. SERIAL PLOTTER DATA OUTPUT
  // --------------------------------------------------------

  // Send temperature readings to the Serial Plotter
  // every 2 seconds.
  if (currentTime - previousSerialTime >= SERIAL_INTERVAL) {

    previousSerialTime = currentTime;

    displayPlotter();

  }

  // --------------------------------------------------------
  // D. WARNING LED UPDATE
  // --------------------------------------------------------

  // Check warning conditions continuously without delay.
  controlLED();

}