// This is the Active code for BWSC2027
// Utalises xbee protocol
// 4 bit-7 seg
// MCP2515 Can decoding
// Tritrium Wavesculptor 22
// Merand Motor

// updated on: 15/12/2026

// battery temp warning at 43 not 45, gives warning before problem not during problem
// warnings at >4.4V and <2.8V. warn before fault.
// temp battery flag variable used to recheck battery state everytime a can message comes in, then temp_battery_flag sets the actual battery flag... therefor the battery flag can be set back to 0 if battery state is safe
// #define for printing, speeds loops when define debug is off
// define for variables 

// Updated by: BBJ




// ----- LIBRARYS -----
#include <SPI.h>
#include <mcp2515.h>
#include <Adafruit_LEDBackpack.h>
#include "Ticker.h"
#include <Wire.h>
#include <Adafruit_GFX.h>

// ----- DEFINE CONSTANTS -----
// Every fixed value in the code is set here, so it only needs changing in one place.

// ---- Debug printing -------
// Remove the // from the line below to print to the serial monitor (115200 baud). Keep it OFF for driving, as printing slows the loop down.
// #define DEBUG

#ifdef DEBUG
#define DEBUG_BEGIN(baud) Serial.begin(baud)
#define DEBUG_PRINT(x) Serial.print(x)
#define DEBUG_PRINTLN(x) Serial.println(x)
#define DEBUG_FLUSH() Serial.flush()
#else  // DEBUG is off, so these do nothing
#define DEBUG_BEGIN(baud) do {} while (0)
#define DEBUG_PRINT(x) do {} while (0)
#define DEBUG_PRINTLN(x) do {} while (0)
#define DEBUG_FLUSH() do {} while (0)
#endif

// ---- Car -------
#define WHEEL_DIA 0.558               // Meters
#define MARAND_TRITIUM_AC_LIMIT 60.0  //Max Bus Current (Amps) Set in Tritium Configuration as well
#define MAX_BUS_CURRENT 1.0           // Bus current limit sent to the tritium, as a fraction (1.0 = 100%)

// ---- Dashboard pots -------
#define POT_FULL_SCALE 800.0  // Pot reading that counts as 100%. 800 Used as when read pot would not give full output as they are connected in Parallel
#define MAX_SET_SPEED_MS 30.0 // Set speed when the speed pot is at 100% (m/s), 30 m/s = 108 km/h

// ---- Unit conversions -------
#define PI_VALUE 3.1415
#define SECONDS_PER_MINUTE 60
#define MS_TO_KMH 3.6  // m/s to km/h

// ---- Battery warning limits -------
#define BATTERY_TEMP_MAX 43          // Degrees C, warning above this
#define CELL_VOLTAGE_MAX 4.4        // Volts, warning if the highest cell is above this
#define CELL_VOLTAGE_MIN 2.8        // Volts, warning if the lowest cell is below this
#define CELL_COUNTS_PER_VOLT 10000.0 // The orion sends cell voltages in steps of 0.0001 V

// ---- Tritium cooling fan -------
#define FAN_ON_TEMP 45          // Degrees C, fan is off below this
#define FAN_RAMP_TEMP 65        // Degrees C, at or above this the fan uses the slope and offset below
#define FAN_RAMP_SLOPE 0.05
#define FAN_RAMP_OFFSET 2.25
#define FAN_PWM_OFF 0
#define FAN_PWM_MAX 255         // 100% is 255

// ---- Pins -------
#define SPEED_POT_PIN A0
#define CURRENT_POT_PIN A1
#define ACCELERATOR_POT_PIN A3  //input pin for the accelerator hall sensor
#define PWM_FAN_PIN 10          // pwm for tritium cooling fan
#define ACCELERATOR_PIN 33
#define BRAKE_PRESSED_PIN 37
#define BRAKE_NOT_PRESSED_PIN 39
#define REVERSE_PIN 41
#define REGEN_PIN 43
#define IGNITION_PIN 45
#define CAN_CS_PIN 53           // MCP2515 chip select

// ---- Timers (ms) -------
#define DRIVE_COMMAND_MS 100      // Set -- how often the speed and current are sent to the tritium
#define DISPLAY_UPDATE_MS 200     // Can Be Whatever -- how often the 7 seg is updated
#define TELEM_MESSAGE_MS 1000     // Can Be Whatever -- how often the telemetry message is sent
#define STARTUP_DELAY_MS 1000     // Time to let users read the initalization messages

// ---- Serial & CAN settings -------
#define SERIAL_BAUD 115200
#define CAN_BITRATE CAN_125KBPS
#define CAN_CLOCK MCP_8MHZ
#define CAN_MESSAGE_BYTES 8       // Data bytes in every message we send
#define CAN_MAX_READS 10          // Most messages read in one go, so a CAN fault can never hold up the drive commands
#define CAN_ID_MASK 0x7FF         // Filters must match every bit of the CAN ID

// ---- CAN ID's -------
#define DrC22_POTENTIOMETER_ID 0x101
#define DrC22_BUS_ID 0x102
#define DrC_TELEM_ID 0x500
#define TRITIUM22_BUS_MEASUREMENT_ID 0x302
#define TRITIUM22_VELOCITY_ID 0x303
#define TRITIUM22_TEMP_ID 0x30b
#define ORION_TEMP_ID 0x701
#define ORION_VOLTAGE_ID 0x702

// ---- 7-seg settings -------

#define DISPLAY_ADDR 0x70      // The address of the I2C based 7seg
#define DISPLAY_BRIGHTNESS 5   // the displays brightness from 0 to 15
#define DISPLAY_RETRY_MS 2000  // The time it takes for the DRC to attempt a reconnect with the display.
#define CAN_STALL_MS 1000      // if no speed recived form CAN for 1second will display '--' so the driver knows its an unreliable speed
#define DISPLAY_TEST_MS 1000   // how long the startup self test lights every segment
#define COLON_FLASH_MS 500     // battery warning colon is on for this long, then off for this long
#define DISPLAY_MAX_KMH 150    // speeds shown cannot exceed this (removes noise values)
#define I2C_TIMEOUT_US 3000    // give up on an I2C transfer after this long (microseconds)
#define SEG_ALL_ON 0xFF        // all 8 bits on = every segment in that position
#define SEG_DASH 0x40          // '-'
#define SEG_DASH_DOT 0xC0      // '-' with the decimal point on


// ----- MCP2515 Transiver (CAN) -----
MCP2515 mcp2515(CAN_CS_PIN);

// ---- Intalize instance of 4bit 7-segment display -------
Adafruit_7segment LEDDisplay = Adafruit_7segment();

// ----- Tickers (Functions that run at set time intervals) -----
Ticker timer(&setDriverControls22, DRIVE_COMMAND_MS, 0);  // Set -- update set speed????
Ticker timer3(&dispSpeed, DISPLAY_UPDATE_MS, 0);           // Can Be Whatever -- Timer to update the 7 seg speed
Ticker timer5(&TelemCANMsg, TELEM_MESSAGE_MS, 0);        // Can Be Whatever -- Sends messages to CAN Network?

// ----- Set Important Variables to zero -----
float pot_speed_reading = 0;  // From Pot
float pot_current_Read = 0;   // From Pot
float pot_accelerator = 0;    //variable to store the value coming from the accelerator hall sensor
float raw_current = 0;        //variable to store raw value from dash current pot - only needed for the accelerator mapping function at the very bottom (hall effect sensor code)
float send_Current = 0;
float send_Speed = 0;

// ----- Set Other Variables to zero -----
float pot_speed_reading_ms = 0;
float pot_speed_reading_kmh = 0;
float Sent_Speed_RPM = 0;
float actualspeed_ms = 0;
float actualspeedrpm = 0;
float actualspeedkmh = 0;
float Marand_SendAmps = 0;

// ----- Set Boolean & CAN Variables -----
bool ignition = 0;
bool regen = 0;
bool rev = 0;
bool brake = 0;
bool digital_accel = 0;
bool Battery_Flag = 0;
bool regenactive = 0;
bool displayStart = 0;  //Sets to 1 once connected to the display

float lowcell_voltage = 0;
float highcell_voltage = 0;
float motor_temp = 0;
float heat_sink_temp = 0;
float battery_temp = 0;

// ----- CAN Struct Frames -----
struct can_frame DriverControls_WS22;  // CAN Message to WS22
struct can_frame busCurrent_WS22;      // CAN Message Bus Current WS22
struct can_frame msgReceived;          // Where Message is initally stored
struct can_frame TelemMessages;        // Telemetry Messages

// ----- IMPORTANT CAN STUFF -----
uint8_t conv_bytes[sizeof(float)];  //for conversion of float to bytes
uint8_t byte_buffer[11];            //for CAN messages in byte format to be transmitted. 11 is the max size.

// ---- Initalize 7seg variables -----
unsigned long lastDisplayRetry = 0;
unsigned long lastVelocityMsg = 0;

///////////////////////////
//// ----- SETUP ----- ////
///////////////////////////
void setup() {

  DEBUG_BEGIN(SERIAL_BAUD);

  // ----- SET UP DIGITAL PINS -----
  pinMode(IGNITION_PIN, INPUT_PULLUP);  // IGNITION
  pinMode(REGEN_PIN, INPUT_PULLUP);  // REGEN
  pinMode(REVERSE_PIN, INPUT_PULLUP);  // REVERSE
  pinMode(BRAKE_PRESSED_PIN, INPUT_PULLUP);  // BRAKE PRESSED
  pinMode(BRAKE_NOT_PRESSED_PIN, INPUT_PULLUP);  // BRAKE NOT PRESSED
  pinMode(ACCELERATOR_PIN, INPUT_PULLUP);  // ACCELERATOR
  pinMode(PWM_FAN_PIN, OUTPUT);        // pwm for tritium cooling fan.

  // ----- INITIALIZE 7Seg & WAIT -----
  //---- Start I2C hardware --------
  DEBUG_PRINTLN("Step 1: about to start I2C");  //debug line
  DEBUG_FLUSH();                                 //debug line
  Wire.begin();
  // setWireTimeout = if any I2C transfer takes over 3 ms, give up instead of freezing forever;
  // "true" = also reset the I2C hardware so the bus can recover. Protects the drive controls.
  Wire.setWireTimeout(I2C_TIMEOUT_US, true);

  // ----- Start display -----------

  DEBUG_PRINTLN("Step 2: I2C started looking for display");

  // ------- Check 7seg states ----------

  displayStart = segStart();  // attempt to start display
  if (displayStart) {
    DEBUG_PRINTLN("7-Seg Initalized");
    displaySelfTest();  // lights all segments for 1 second
  } else {
    DEBUG_PRINTLN("7-Seg Failed to Initalize - will keep retrying");
  }
  delay(STARTUP_DELAY_MS);  //let users read initalization messages takes 1 second...
  // ----- START MCP2515 CHIP -----
  mcp2515.reset();
  mcp2515.setBitrate(CAN_BITRATE, CAN_CLOCK);
  if (!setCanFilters()) {
    DEBUG_PRINTLN("CAN filters failed to set");
  }
  mcp2515.setNormalMode();

  // ----- Configure Timers -----
  timer.start();
  timer3.start();
  timer5.start();
}

/////////////////////////////////
//// ----- CAN FILTERS ----- ////
/////////////////////////////////
// The MCP2515 only has 2 receive buffers, so it is set to ignore every message we dont use.
// Any new CAN ID that needs reading must be added here as well as in onCanReceived.
// ORION_TEMP_ID and ORION_VOLTAGE_ID are sent about 1 ms apart, so they must stay in different buffers or one gets lost.
bool setCanFilters() {
  bool ok = true;
  // ----- Buffer 0 (if it is full, its messages go to buffer 1 instead) -----
  ok &= mcp2515.setFilterMask(MCP2515::MASK0, false, CAN_ID_MASK) == MCP2515::ERROR_OK;
  ok &= mcp2515.setFilter(MCP2515::RXF0, false, TRITIUM22_VELOCITY_ID) == MCP2515::ERROR_OK;
  ok &= mcp2515.setFilter(MCP2515::RXF1, false, ORION_VOLTAGE_ID) == MCP2515::ERROR_OK;
  // ----- Buffer 1 (has 4 filters, the spare 2 repeat the same IDs) -----
  ok &= mcp2515.setFilterMask(MCP2515::MASK1, false, CAN_ID_MASK) == MCP2515::ERROR_OK;
  ok &= mcp2515.setFilter(MCP2515::RXF2, false, ORION_TEMP_ID) == MCP2515::ERROR_OK;
  ok &= mcp2515.setFilter(MCP2515::RXF3, false, TRITIUM22_TEMP_ID) == MCP2515::ERROR_OK;
  ok &= mcp2515.setFilter(MCP2515::RXF4, false, ORION_TEMP_ID) == MCP2515::ERROR_OK;
  ok &= mcp2515.setFilter(MCP2515::RXF5, false, TRITIUM22_TEMP_ID) == MCP2515::ERROR_OK;
  return ok;
}

/////////////////////////////////
//// ----- CAN DECODER ----- ////
/////////////////////////////////
void CANdecoder(float &variable1, float &variable2) {

  // ----- Set Up Variables for Data Frame -----
  // ----- All Data Transmitted at IEEE 754 -----
  uint32_t variable1_IEEE, variable2_IEEE;

  // ----- Extract First 4 BYTES -----
  variable1_IEEE = (((uint32_t)msgReceived.data[3] << 24) + ((uint32_t)msgReceived.data[2] << 16) + ((uint32_t)msgReceived.data[1] << 8) + (uint32_t)msgReceived.data[0]);
  // ----- Convert to IEEE 754 -----
  variable1 = *(float *)&variable1_IEEE;

  // ----- Extract Last 4 BYTES -----
  variable2_IEEE = (((uint32_t)msgReceived.data[7] << 24) + ((uint32_t)msgReceived.data[6] << 16) + ((uint32_t)msgReceived.data[5] << 8) + (uint32_t)msgReceived.data[4]);
  // ----- Convert to IEEE 754 -----
  variable2 = *(float *)&variable2_IEEE;
}

////////////////////////////////////////////////
//// ----- WHEN RECIVED A CAN MESSAGE ----- ////
////////////////////////////////////////////////

void onCanReceived() {
  // ----- temp variable to decide battery flag -----
  bool temp_Battery_Flag = 0;

  // ----- Read every waiting message, so both MCP2515 buffers get emptied -----
  for (int reads = 0; reads < CAN_MAX_READS; reads++) {
    if (mcp2515.readMessage(&msgReceived) != MCP2515::ERROR_OK) {
      break;  // nothing left to read
    }

    // ----- READ TRITIUM VELOCITY -----
    if (msgReceived.can_id == TRITIUM22_VELOCITY_ID) {
      CANdecoder(actualspeedrpm, actualspeed_ms);
      lastVelocityMsg = millis();
    }

    // ----- READ TRITUM CASE TEMP -----
    if (msgReceived.can_id == TRITIUM22_TEMP_ID) {
      CANdecoder(motor_temp, heat_sink_temp);

      if (heat_sink_temp < FAN_ON_TEMP) {
        analogWrite(PWM_FAN_PIN, FAN_PWM_OFF);
      } else if (heat_sink_temp < FAN_RAMP_TEMP) {
        analogWrite(PWM_FAN_PIN, FAN_PWM_MAX);  //100% is 255
      } else {
        analogWrite(PWM_FAN_PIN, (FAN_PWM_MAX * ((FAN_RAMP_SLOPE * heat_sink_temp) - FAN_RAMP_OFFSET)));  // seems wrong e.g. if heat_sink_temp is 50 degrees 0.05*50 = 2.5, 2.5-2.25 = 0.25, 255/0.25 = 1025 where the max is 255
      }
    }

    // ----- READ ORION TEMP MESSAGES -----
    // WORK TO BE DONE FIND MESSAGED & WHAT TO DO WITH TEMP
    if (msgReceived.can_id == ORION_TEMP_ID) {
      battery_temp = (int16_t)(((uint16_t)msgReceived.data[0] << 8) | msgReceived.data[1]);
    }

    // ----- READ ORION VOLTAGE MESSAGES -----
    if (msgReceived.can_id == ORION_VOLTAGE_ID) {
      highcell_voltage = (((uint16_t)msgReceived.data[0] << 8) | msgReceived.data[1]) / CELL_COUNTS_PER_VOLT;
      lowcell_voltage = (((uint16_t)msgReceived.data[2] << 8) | msgReceived.data[3]) / CELL_COUNTS_PER_VOLT;
    }
  }

  // ----- CHECK BATTERY LIMITS -----
  if (battery_temp > BATTERY_TEMP_MAX) {
    temp_Battery_Flag = 1;
  }
  if (highcell_voltage > CELL_VOLTAGE_MAX) {
    temp_Battery_Flag = 1;
  }
  if (lowcell_voltage < CELL_VOLTAGE_MIN) {
    temp_Battery_Flag = 1;
  }
  if (temp_Battery_Flag == 1){
    Battery_Flag = 1;
  }
  else {
    Battery_Flag = 0;
  }
}

//////////////////////////////////////////////
//// ----- SEND MESSAGES TO TRITIUM ----- ////
//////////////////////////////////////////////

void setDriverControls22() {
  // ----- CAN ID & DLC -----
  DriverControls_WS22.can_id = DrC22_POTENTIOMETER_ID;
  DriverControls_WS22.can_dlc = CAN_MESSAGE_BYTES;

  // ----- CLEAR MESSAGE -----
  for (int c = 0; c < CAN_MESSAGE_BYTES; c++) {
    DriverControls_WS22.data[c] = 0x00;
  }

  // ----- WRITE DESIRED SPEED & CURRENT -----
  // ----- BIT 00-31: RPM -----
  *(float *)(conv_bytes) = send_Speed * SECONDS_PER_MINUTE / (PI_VALUE * WHEEL_DIA);
  DriverControls_WS22.data[0] = conv_bytes[0];
  DriverControls_WS22.data[1] = conv_bytes[1];
  DriverControls_WS22.data[2] = conv_bytes[2];
  DriverControls_WS22.data[3] = conv_bytes[3];

  // ----- BIT 32-63: Set Current -----
  *(float *)(conv_bytes) = send_Current;
  DriverControls_WS22.data[4] = conv_bytes[0];
  DriverControls_WS22.data[5] = conv_bytes[1];
  DriverControls_WS22.data[6] = conv_bytes[2];
  DriverControls_WS22.data[7] = conv_bytes[3];

  // ----- SEND MESSAGE TO CAN -----
  mcp2515.sendMessage(&DriverControls_WS22);

  // ----- CAN ID & DLC -----
  busCurrent_WS22.can_id = DrC22_BUS_ID;
  busCurrent_WS22.can_dlc = CAN_MESSAGE_BYTES;

  // ----- CLEAR MESSAGE -----
  for (int c = 0; c < CAN_MESSAGE_BYTES; c++) {
    busCurrent_WS22.data[c] = 0x00;
  }

  // ----- WRITE BUS CURRENT -----
  // ----- BIT 00-31: BUS CURRENT -----
  *(float *)(conv_bytes) = MAX_BUS_CURRENT;
  busCurrent_WS22.data[4] = conv_bytes[0];
  busCurrent_WS22.data[5] = conv_bytes[1];
  busCurrent_WS22.data[6] = conv_bytes[2];
  busCurrent_WS22.data[7] = conv_bytes[3];

  // ----- SEND MESSAGE TO CAN -----
  mcp2515.sendMessage(&busCurrent_WS22);
}

////////////////////////////////////
//// ----- TELEM MESSAGES ----- ////
////////////////////////////////////

void TelemCANMsg() {

  // ----- CAN ID & DLC -----
  TelemMessages.can_id = DrC_TELEM_ID;
  TelemMessages.can_dlc = CAN_MESSAGE_BYTES;

  // ----- CLEAR MESSAGE -----
  for (int c = 0; c < CAN_MESSAGE_BYTES; c++) {
    TelemMessages.data[c] = 0x00;
  }

  // ----- WRITE DRIVER SET CURRENT & SEND CURRENT -----
  // ----- BIT 00-31: DRIVER SET CURRENT -----
  *(float *)(conv_bytes) = pot_current_Read;
  TelemMessages.data[0] = conv_bytes[0];
  TelemMessages.data[1] = conv_bytes[1];
  TelemMessages.data[2] = conv_bytes[2];
  TelemMessages.data[3] = conv_bytes[3];

  // ----- BIT 32-63: SEND Current -----
  *(float *)(conv_bytes) = send_Current;
  TelemMessages.data[4] = conv_bytes[0];
  TelemMessages.data[5] = conv_bytes[1];
  TelemMessages.data[6] = conv_bytes[2];
  TelemMessages.data[7] = conv_bytes[3];

  // ----- SEND MESSAGE TO CAN -----
  mcp2515.sendMessage(&TelemMessages);
}

/////////////////////////////////////////
//// ----- 4-BIT DISPLAY Start ----- ////
/////////////////////////////////////////
bool segStart() {                               // Used for starting the display again after a disconnect.
  bool check = LEDDisplay.begin(DISPLAY_ADDR);  //Checks if Display was correctly addressed
  if (Wire.getWireTimeoutFlag()) {              //checks timeout flag
    Wire.clearWireTimeoutFlag();                // If timed out sets check to false "meaning it failed"
    check = false;
  }
  if (check) {
    LEDDisplay.setBrightness(DISPLAY_BRIGHTNESS);  //if it didnt fail then it will set the brightness display
  }
  return check;
}

////////////////////////////////////////
//// ----- 4-BIT DISPLAY Test ----- ////
////////////////////////////////////////
void displaySelfTest() {  // as per a check by claude this is added to flash the display at the begiining to ensure all LEDs are operational and not burnt out.
  for (uint8_t pos = 0; pos <= 4; pos++) {
    LEDDisplay.writeDigitRaw(pos, SEG_ALL_ON);  // 0xFF = all 8 bits on = every segment in that position
  }
  LEDDisplay.writeDisplay();  // send it to the display
  delay(DISPLAY_TEST_MS);     // hold for 1 second to give time to check
  LEDDisplay.clear();         // blank everything in memory
  LEDDisplay.writeDisplay();  // send the blank screen
}

//////////////////////////////////////////
//// ----- 4-BIT DISPLAY Output ----- ////
//////////////////////////////////////////
void dispSpeed() {
  // The 4bit display has 5 positions to activate, 0, 1, 2, 3, 4 where 2 is the central colon.
  // Positions 0 and 1 signify the cars set speed in km/h, and the decimals of position 0 and 1 show if the car is accelerating (decimal on) or if set speed is above 100
  // Position 2 dipslays if the car has a battery warning flag
  // Positions 3 and 4 show the cars active speed in km/h, and the decimals of position 3 and 4 show if the car has regen is on (decimal on) or if the actual speed is above 100
  // Where "--" being siplayed in the actual speed section means nothing was recived from the tritium.

  unsigned long now = millis();  // check how long the arduino has been on for and saves it to now

  //------ Display On check ------

  if (!displayStart) {
    if (now - lastDisplayRetry >= DISPLAY_RETRY_MS) {
      lastDisplayRetry = now;     //sets last known attempt start to the current On time.
      displayStart = segStart();  //returns if the display started or not and attempts to start it
      if (displayStart) DEBUG_PRINTLN("7-Seg reconnected");
    }
    return;  //quits early if display wasnt on (no wasted time on usless commands)
  }

  // ----- Get Variables -----
  int actualKmh = constrain(abs(actualspeed_ms) * MS_TO_KMH, 0, DISPLAY_MAX_KMH);  // find in kmh where it cannot exceed 150 (removes noise values)
  int setKmh = constrain(pot_speed_reading_kmh, 0, DISPLAY_MAX_KMH);         //convert to int where it cannot exceed 150 (removes noise values)

  // --- Display the characters and states ------

  // writeDigitNum(position, Value to display, decimal place true or false)
  LEDDisplay.writeDigitNum(0, (setKmh / 10) % 10, !digital_accel);
  LEDDisplay.writeDigitNum(1, setKmh % 10, setKmh >= 100);

  // Colon flash if battery warning...
  LEDDisplay.drawColon(Battery_Flag && ((now / COLON_FLASH_MS) % 2));  // A slightly quicker method of instantly updating the Colon in the event of a battery fault && the now makes the colon flash.

  // check if last CAN MSG was over CAN_STALL_MS
  if (now - lastVelocityMsg > CAN_STALL_MS) {  //if CAN Failed will display '--'
    LEDDisplay.writeDigitRaw(3, regenactive ? SEG_DASH_DOT : SEG_DASH);
    LEDDisplay.writeDigitRaw(4, SEG_DASH);
  } else {
    LEDDisplay.writeDigitNum(3, (actualKmh / 10) % 10, regenactive);
    LEDDisplay.writeDigitNum(4, actualKmh % 10, actualKmh >= 100);
  }
  //Write to the display
  LEDDisplay.writeDisplay();

  // display message send check
  if (Wire.getWireTimeoutFlag()) {
    Wire.clearWireTimeoutFlag();
    displayStart = false;
    lastDisplayRetry = now;
    DEBUG_PRINTLN("7-Seg lost - will retry");
  }
}

///////////////////////////////
//// ----- Main Loop ----- ////
///////////////////////////////
void loop() {

  onCanReceived();  // read waiting CAN messages

  // ----- 800 Used as when read pot would not give full output as they are connected in Parallel -----
  pot_current_Read = analogRead(CURRENT_POT_PIN) / POT_FULL_SCALE;
  pot_speed_reading = analogRead(SPEED_POT_PIN) / POT_FULL_SCALE;

  // ----- Calc Variable -----
  pot_speed_reading_ms = pot_speed_reading * MAX_SET_SPEED_MS;
  pot_speed_reading_kmh = pot_speed_reading_ms * MS_TO_KMH;
  Sent_Speed_RPM = send_Speed * SECONDS_PER_MINUTE / (PI_VALUE * WHEEL_DIA);

  // ----- Calc Fraction of Max Current (60A) to send -----
  Marand_SendAmps = pot_current_Read * MARAND_TRITIUM_AC_LIMIT;

  // ----- SAFTEY -----
  if (Marand_SendAmps > MARAND_TRITIUM_AC_LIMIT) {
    Marand_SendAmps = MARAND_TRITIUM_AC_LIMIT;
  }

  // ----- READ INPUTS -----
  ignition = digitalRead(IGNITION_PIN);
  regen = digitalRead(REGEN_PIN);
  rev = digitalRead(REVERSE_PIN);
  brake = digitalRead(BRAKE_PRESSED_PIN);
  digital_accel = digitalRead(ACCELERATOR_PIN);

  // ----- PRINT USEFUL INFOMATION -----
  // ----- PRINT POT INFOMATION -----
  DEBUG_PRINT("Current Pot: ");
  DEBUG_PRINT(pot_current_Read);
  DEBUG_PRINT(" Speed Pot: ");
  DEBUG_PRINTLN(pot_speed_reading);

  // ----- PRINT REAL TIME INFOMATION -----
  DEBUG_PRINT("Current: ");
  DEBUG_PRINT(Marand_SendAmps);  // This is the fraction of the current otherwise you dont know what fraction is being send contiuniely, the current always gets sent at 0.0 A through the pedal
  DEBUG_PRINT(" Sent Speed: ");
  DEBUG_PRINT(Sent_Speed_RPM);
  DEBUG_PRINT("  Motor Speed (kmh): ");
  DEBUG_PRINTLN(abs(actualspeed_ms) * MS_TO_KMH);

  // ----- PRINT SWITCH INFOMATION -----
  DEBUG_PRINT("Ignition: ");
  DEBUG_PRINT(!ignition);
  DEBUG_PRINT(" Direction: ");
  DEBUG_PRINT(!rev);
  DEBUG_PRINT(" Brake: ");
  DEBUG_PRINT(!brake);
  DEBUG_PRINT(" Regen: ");
  DEBUG_PRINT(!regen);
  DEBUG_PRINT(" Acc: ");
  DEBUG_PRINTLN(!digital_accel);
  DEBUG_PRINT("Actively Reg: ");
  DEBUG_PRINTLN(regenactive);

  onCanReceived();  // again, as with DEBUG on the printing above is slow enough for the CAN buffers to fill up

  //////////////////////////////////////
  //// ----- BIG IF STATEMENT ----- ////
  //////////////////////////////////////

  // -- IF IGNITION ON --
  if (!ignition) {
    // -- IF BRAKE ON --
    if (!brake) {
      // -- Send Speed: 0.0 --
      send_Speed = 0.0;
      // -- Check if regen is on --
      if (!regen) {
        // -- Send Current to desired regen current (%) --
        send_Current = Marand_SendAmps / MARAND_TRITIUM_AC_LIMIT;
        // -- Regen Off --
      } else {
        // -- Set Both to Zero --
        send_Current = 0.0;
      }

      // -- Not Breaking --
    } else {
      // -- Accerating (digital_accel = 0) therfore (!digital_accel = 1 / True) --
      if (!digital_accel) {
        // -- Reverse --
        if (rev) {
          send_Speed = (-1) * pot_speed_reading_ms;
          send_Current = Marand_SendAmps / MARAND_TRITIUM_AC_LIMIT;
          // -- Forward --
        } else {
          send_Speed = pot_speed_reading_ms;
          send_Current = Marand_SendAmps / MARAND_TRITIUM_AC_LIMIT;
        }

        // -- Not Accelerating --
      } else {
        send_Current = 0.0;
      }
    }

  }  // -- Ignition Off --
  else {
    send_Current = 0.0;
  }

  regenactive = !regen && !brake;  // sets regen active to when the switch and break are applied


  timer.update();
  timer3.update();
  timer5.update();


}  // end main loop
