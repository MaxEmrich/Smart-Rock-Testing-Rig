/**
 * In lab use case example for the SmartRock project
 * IN DEVELOPMENT CODE - MAY BE UNSTABLE
 * This project uses a hypnos, an ADS1115 and a MS5803
 * 
 * MANAGER MUST BE INCLUDED FIRST IN ALL CODE
 */


// ---- INLCUDED LIBRARIES, MOSTLY OPENS/LOOM ----
//============================================================
#include <Loom_Manager.h>
#include <Hardware/Loom_Hypnos/Loom_Hypnos.h>
#include <Sensors/I2C/Loom_ADS1115/Loom_ADS1115.h>
#include <Sensors/I2C/Loom_MS5803/Loom_MS5803.h>
#include <Sensors/I2C/Loom_VCNL4020/Loom_VCNL4020.h>
#include <Sensors/Loom_Analog/Loom_Analog.h>
#include <Wire.h>
#include <Adafruit_SleepyDog.h>
#include <RTClib.h>
#include <SdFat.h>
#include "DFRobot_OxygenSensor.h
//============================================================


// ---- LOOM MANAGER, HYPNOS, & SENSOR CONSTRUCTORS ----
//============================================================
  //OPEnS Loom Constructors
Manager manager("Data", 1);
Loom_Analog analog(manager);

  // OPEnS Hypnos Constructors
Loom_Hypnos hypnos(manager, HYPNOS_VERSION::V3_3, TIME_ZONE::PST);
TimeSpan sleepInterval;

  // Sensor Module Constructors from Loom
Loom_ADS1115 ads(manager);
Loom_MS5803 ms(manager, 118);
Loom_VCNL4020 vcnl(manager);
//============================================================


// ---- SPECS, CONSTS, & REQUIRED MIN/MAX VALUES ----
//============================================================
/* Memory Addressing of I2C Devices: 
  MS5803: 
  - 0x77 if CSB pin is tied high 
  - 0x76 if CSB pin is tied low -- our CSB pin is pulled low on the schematic, use this add

  VCNL4030:
  - 0x60 for the 4030x01-GSO8 Model --- this is our current model
  - 0x41 for the 40301x01-GSO8 Model 
  - 0x40 for the 40302x01-GSO8 Model
  - 0x41 for the 40303x01-GSO8 Model

  DFROBOT O2 Sensor:
  - Set by dip switch on the board:
    - A1  A0
    - 0   0: 0x70
    - 0   1: 0x71
    - 1   0: 0x72
    - 1   1: 0x73 (default value)
*/

  // minimum acceptable battery voltage for the Smart Rock
float vmin_bat = 4.3; // this value should be updated -- ask Tyler 

int sensorInitCountdown = 5000; // countdown is in milliseconds
int powerInitCountdown = 1000; // countdown is in milliseconds

float EC_slope = 0.00;  // EC calibration slope 
float EC_intercept = 0.00;  // EC calibration y-intercept 
float Turbidity_slope = 0.1574;  // Turbidity calibration slope
float Turbidity_intercept = -496.06 - 40;  // Turbidity calibration y-intercept

const uint8_t ms5803_addr = 0x76;
const uint8_t vcnl4030_addr = 0x60;
const uint8_t dfrobotO2_addr = 0x73;

const uint8_t vcnl4030_ID_reg = 0x0E;
const uint8_t ms5803_PROM_reg = 0xAE;

  // O2 variables 
bool has_calibrated;
bool first_loop;
float startTime;
float O2_scaling_factor = 0.0;  // scaling factor (this will change later)
float correctedO2 = 0.0;
float O2_offset = 0.0;
bool O2_sensor_good = false;

#define Oxygen_IICAddress ADDRESS_3
#define COLLECT_NUMBER 10  // collect number, the collection range is 1-100.
DFRobot_OxygenSensor oxygen;

RTC_DS3231 rtc;
//============================================================

// ---- ERROR HANDLING & LOGGING INTERFACE ----
//============================================================
enum class Level {Debug, Pass, Warning, Error, Info, Default};

const char* levelName(Level level) {
  switch (level) {
    case Level::Debug :
      return "DEBUG: ";
    case Level::Pass :
      return "PASS: ";
    case Level::Warning :
      return "WARNING: ";
    case Level::Info :
      return "INFO: ";
    case Level::Error :
      return "ERROR: ";
    case Level::Default:
      return " ";
  }
  return "?";
}

// TO-DO: logSD -- general logging function, apply the enums and make docs for logging (ask Owen/Tyler -- maybe Loom team)
void logSD(Level level, const char* msg) {
  DateTime t = hypnos.getCurrentTime();
  char line[200]; // Hmmmm -- make sure this is long enough -- Max plz remember to come back here... MAXIMUM size of message is 200 characters, around 20 words
  snprintf(line, sizeof line, "[%04u-%02u-%02u %02u:%02u:%02u,%s],%s",
           t.year(), t.month(), t.day(), t.hour(), t.minute(), t.second(), levelName(level), msg);

  Serial.println(line);
  hypnos.getSDManager()->writeLineToFile("log.txt", line); // TO-DO: add functionality to add new txt file for every log -- no overwrites
}
//============================================================


// ---  CHECKING THE STATE OF THE POWER RAIL ENABLE PINS ----
//====================================================================================
// Look at the state of pins 5 and 6 to determine if rails are enabled
bool is3VEnabled() { return digitalRead(5) == LOW; }
bool is5VEnabled() { return digitalRead(6) == HIGH; }

void printRailState() {
  if (is3VEnabled() == false) {
    logSD(Level::Warning, "3V3 could not be read from pin 5");
  } else {
    logSD(Level::Pass, "3V3 was read on pin 5");
  }

  if (is5VEnabled() == false) {
    logSD(Level::Warning, "5V could not be read from pin 6");
  } else {
    logSD(Level::Pass, "5V was read on pin 6");
  }

  if (is3VEnabled() && is5VEnabled()) {
    logSD(Level::Pass, "Digital pins 5 and 6 are set to ON...");
  }
}
//====================================================================================



// ---- TAKE DATA, SENSOR CALIBRATION & TESTING ----
//====================================================================================


// Create a 7-bit address buffer and ask for ACK from memory at addr
bool i2cPing(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;   // 0 = ACK, 2 = no ACK on address, 4 = bus error
}

// 
bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) { 
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) { 
    logSD(Level::Error, "Wire transmission failed");
    return false;  // repeated start -- returning 0 means the sensor acknowledged 
  }

  if (Wire.requestFrom(addr, len) != len) {
    logSD(Level::Error, "Wire transmission length is incorrect, failed transmission");
    return false;
  }

  for (uint8_t i = 0; i < len; i++) {
    buf[i] = Wire.read(); // look at each byte on the current register 
  }

  return true;
}

void checkSensors() {
  uint8_t b[2]; // this buffer is for reading a single 16-bit register and splitting it into 2 registers -- bc i2c only moves 1 byte at a time

  // ADS1115: read config register (0x01)
  if (!i2cPing(0x48)) {
    logSD(Level::Error, "ADS1115: NOT FOUND");
  }
  else if (readRegs(0x48, 0x01, b, 2)) {
    char buf[40];
    snprintf(buf, sizeof buf, "ADS1115 config: 0x%04X", (b[0] << 8) | b[1]);
    logSD(Level::Default, buf);
    // Power-on default is 0x8583. Bit 15 = 1 means idle (not mid-conversion).
  }

  // VCNL4030x01: product ID register (0x = command, 0x = ID)
  if (!i2cPing(vcnl4030_addr)) {
    logSD(Level::Error, "VCNL4030X01: NOT FOUND");
  } else if (readRegs(vcnl4030_addr, vcnl4030_ID_reg, b, 2)) {
    Serial.print("VCNL ID low: 0x");  
    //logSD(Level::Info, b[0]);  // expect 80
    
    Serial.print("VCNL ID high: 0x"); 
    //logSD(Level::Info, b[1]);  // version code
  } else {
    logSD(Level::Warning, "VCNL4030X01: ID read failed");
  }

  // MS5803: no status or ID register, so ping and check the calibration PROM (NOTE: MS5803 uses PROM not EEPROM, can't change this value)
  if (!i2cPing(ms5803_addr)) {
    logSD(Level::Error,"MS5803: NOT FOUND");
  } else {
    Wire.beginTransmission(ms5803_addr); Wire.write(0x1E); Wire.endTransmission();
    delay(3);
    uint8_t b[2];
    if (!readRegs(ms5803_addr, 0xA2, b, 2)) { // PROM coefficient C1, asks to get PROM ready for read
      logSD(Level::Warning, "MS5803: read failed");
    } else {
      uint16_t c1 = (b[0] << 8) | b[1]; // combine 2 bytes back into 1 
      logSD(Level::Warning, (c1 == 0 || c1 == 0xFFFF) ? "MS5803: PROM bad" : "MS5803: OK");
    }
  }

  uint8_t d[3];
  if (!i2cPing(dfrobotO2_addr)) {
    logSD(Level::Error, "O2 sensor: NOT FOUND");
    // read directly on register BEFORE calling DFROBOT's code (note that I'm doing this bc DFROBOT's code is somewhat poorly documented, and DFROBOT has no ID register to check)
  } else if (readRegs(dfrobotO2_addr, 0x03, d, 3)) {
    // d[0] = integer part, d[1] = tenths, d[2] = hundredths (IMPORTANT NOTE: raw, NOT yet calibrated)
    Serial.print("O2 raw: ");
    Serial.print(d[0]); Serial.print(" ");
    Serial.print(d[1]); Serial.print(" ");
  }
}  


  // Measures and packages sensor readings which are displayed to the serial monitor and sent to the SD card
void take_EC_data(float, float, float, float, bool);

  // Smart Rock function to measure, package, calibrate, and display data 
  // m: calibration slopes (EC and Turbidity)
  // b: calibration y-intercepts (EC and Turbidity)
void take_EC_data(float ECm, float ECb, float Tm, float Tb, bool troubleshooting_mode){

    // Troubleshooting print 2
  if(troubleshooting_mode==1){logSD(Level::Info, "Begin Taking Data");}

    // Measure and package the data from the Loom modules into JSON packet
  manager.measure();
  manager.package();

    // Troubleshooting print 3
  if(troubleshooting_mode==1){logSD(Level::Info, "Measured Data");}
//===========================
  // Applying Calibration Equations
  
    // This equation converts the measured conductance into EC in uS/cm
  float EC = ((ads.getAnalog(2)/ads.getAnalog(1)) * ECm + ECb); // ECm and ECb are the passed in slope and y-intercept from the beginning of void loop()
    // This equation converts the measured infrared backscatter (proximity) into Turbidity in NTU
  float Turb = ((vcnl.readProximity()) * Tm + Tb); // Tm and Tb are the passed in slope and y-intercept from the beginning of void loop()
    // Troubleshooting print 4
  if(troubleshooting_mode==1){logSD(Level::Info, "EC and Turbidity Values Calculated");}
 //===========================  
  

    // Troubleshooting print 5
  if(troubleshooting_mode==1){logSD(Level::Info, "Data Added to Packet");}

    // Print the current JSON packet to Serial Monitor and log to SD card
  manager.display_data();                   
  hypnos.logToSD();
  
    // Troubleshooting print 6
  if(troubleshooting_mode==1){logSD(Level::Info, "Packet Logged to SD Card");}
}
//====================================================================================

/*
    // Adds data under "Sensor Values" to the JSON packet
  manager.addData("MS5803", "Pressure", ms.getPressure());          // MS5803 Pressure
  manager.addData("MS5803", "Temperature", ms.getTemperature());    // MS5803 Temperature
  manager.addData("VCNL4030x01","Ambient Light", vcnl.readAmbient());  // VCNL4030x01 Light
  manager.addData("VCNL4030x01","Proximity", vcnl.readProximity());    // VCNL4030x01 Proximity
  manager.addData("Analog Values","Conductivity", EC);              // Calibrated EC in uS/cm
  manager.addData("Analog Values","Turbidity", Turb);              //Calibrated Turbidity
*/

  // Called when the interrupt is triggered 
void isrTrigger();

//============================================================


void setup() {
  
    // Wait 20 seconds for the serial console to open
  manager.beginSerial();

  logSD(Level::Info, "---Begin Test Script---");

  /* 
    Enable & test the hypnos rails
    Pin 5 controls 3.3V rail
    Pin 6 controls 5V rail
  */

  hypnos.enable();
  hypnos.set_custom_time();
  printRailState();
  hypnos.checkVoltage(3.7);
  // uint32_t readVoltageFeather3V = analogRead(A7) * 2.0 * 3.3 / 1024.0;
  // uint32_t readVoltageFeather5V = analogRead(A7) * 2.0 * 3.3 / 1024.0;
  // logSD("FeatherM0 reads 3.3V rail voltage from A7 pin as: "); Serial.print(readVoltageFeather3V); 
  // logSD("FeatherM0 reads 5V rail voltage from A7 pin as: "); Serial.print(readVoltageFeather5V); 

  startTime = 0.0;
  has_calibrated = false;
  first_loop = true;
  
  hypnos.enable();  // turn on SD rail (and O2 rail)
  delay(100);       // *** important ***

  manager.beginSerial();  // sets up manager serial logging
  manager.initialize();  // <- calls Hypnos::initializeSD() which runs SD.begin()
                         //    RETURNS HERE ONLY if SD mount succeeded

  delay(300);
  // Gets sleep interval from SD card
  sleepInterval = hypnos.getConfigFromSD("SD_config.json");
  // Register the ISR and attach to the interrupt
  hypnos.registerInterrupt(isrTrigger);

  Wire.begin();
  for (byte a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.print("Found device at 0x"); // Find the address of all I2C devices
      Serial.println(a, HEX);
    }
  }

  // Oxygen sensor init
  if (!oxygen.begin(Oxygen_IICAddress)) {
    Serial.println("I2C device number error!");
    delay(1000);
  } else {
    O2_sensor_good = true;
  }
  Serial.println("Oxygen sensor OK");
  /* ---------- ONE-TIME CALIBRATION ----------
     Run once in clean outdoor air, then
     comment this line out. Don’t overwrite
     the key on every reboot.  */
  //oxygen.calibrate(20.9);

  manager.initialize();

    // Gets sleep interval from SD card
  sleepInterval = hypnos.getConfigFromSD("SD_config.json");
    // Register the ISR and attach to the interrupt
  hypnos.registerInterrupt(isrTrigger);

}

bool checked_sensors = false; 

void loop() {
  // CHECK SENSORS
  // ===========================
  if (checked_sensors == false) {
    checkSensors();
    checked_sensors = true;
  }
  delay(500);
  // ===========================

                                                      // CALIBRATIONS --- bucket to bucket
                                                      // ================================
                                            // IDEA: Maybe use AT+ commands to cycle between calibrations
  // EC CALIBRATION                                  
  //====================================================================================
  // Set constants, these should be changed to match the intended use

    // Experimentally determined EC and Turbidity calibration coefficients
    // These are different for each Smart Rock, insert the proper values from calibration
  float EC_slope = 0.00;      // EC calibration slope 
  float EC_intercept = 0.00;  // EC calibration y-intercept 
  float Turbidity_slope = 0.00;      // Turbidity calibration slope
  float Turbidity_intercept = 0.00;  // Turbidity calibration y-intercept

    // Troubleshooting mode enables extra status prints in the serial Monitor
  bool troubleshooting_mode = 1; // 1 == on, 0 == off
  take_EC_data(EC_slope, EC_intercept, Turbidity_slope, Turbidity_intercept, troubleshooting_mode);
  //============================================================

  // O2 CALIBRATION                                  
  //====================================================================================
   // --- Read O2 concentration directly from sensor (register 0x03 = %vol * 1000) --- REMEMBER: This is according to DFROBOT's backend code
  uint16_t rawO2 = 0;
  float o2Percent = NAN;

  if (O2_sensor_good) {
    Wire.beginTransmission(Oxygen_IICAddress);
    Wire.write(0x03);
    Wire.endTransmission();

    delay(100);
    Wire.requestFrom(Oxygen_IICAddress, (uint8_t)2);
    delay(100);
  }

  if (Wire.available() == 2) {
    uint8_t msb = Wire.read();
    uint8_t lsb = Wire.read();
    rawO2 = ((uint16_t)msb << 8) | lsb;
    o2Percent = rawO2 / 1000.0;
  } else {
    Serial.println("Warning: I2C read failed, skipping measurement.");
    o2Percent = NAN;   // don’t reuse previous value
  }
  delay(100);


  // -----------------------------------------------------------------------------
  // DEFINING THE CALIBRATION CONSTANT -------------------------------------------
  // -----------------------------------------------------------------------------
  if (first_loop == true) {
    O2_offset = 20.9 - o2Percent;
    // Note: use averaging of first few samples:
    // take multiple readings, average them, then compute O2_offset
    //oxygen.calibrate(20.9, 26000);
  }
  first_loop = false;
  correctedO2 = o2Percent + O2_offset;
  // -----------------------------------------------------------------------------
  // -----------------------------------------------------------------------------
  // -----------------------------------------------------------------------------

  // // ---- Apply linear correction: scale 26% (or any other value above or below 20.9%) reading to 20.9% ----
  // if (first_loop) O2_scaling_factor = o2Percent;
  // float correctedO2 = (o2Percent / O2_scaling_factor) * 20.9; // Fix this so that this works with whatever value the O2 sensor reads initially (for some period of time, take an average)

  // ---- Print / log ----
  Serial.print("Raw O2 register: ");
  Serial.println(rawO2);
  Serial.print("Raw O2 (% vol): ");
  Serial.println(o2Percent);
  Serial.print("O2 Offset: ");
  Serial.println(O2_offset);
  Serial.print("Corrected O2 (% vol): ");
  Serial.println(correctedO2);

  // Use this instead of getOxygenData()
  manager.measure();
  manager.package();
  manager.addData("DFROBOT", "O2 Vol %", correctedO2);
  manager.addData("DFROBOT", "Raw O2 %", rawO2);
  manager.addData("DFROBOT", "O2 Offset%", O2_offset);

  manager.addData("MS5803", "Pressure", ms.getPressure());
  manager.addData("MS5803", "Temperature", ms.getTemperature());
  manager.display_data(); 
  //manager.display_data();
  hypnos.logToSD();

  hypnos.setInterruptDuration(sleepInterval); // this variable is now USER SET <---- !!! 
  hypnos.reattachRTCInterrupt();

  // Serial.print("CURRENT TIME ELAPSED SINCE START (s): ");
  // Serial.println(startTime);

  hypnos.sleep(false);
  //==================================================================================== 



}

void isrTrigger(){
  hypnos.wakeup();
}


