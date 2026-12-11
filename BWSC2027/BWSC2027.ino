// This is the Active code for BWSC2027
// Utalises xbee protocol
// 4 bit-7 seg
// MCP2515 Can decoding
// Tritrium Wavesculptor 22
// Merand Motor

// updated on: 11/12/2026

// Update Desc: Taken 2026 DRC Code to use as the baseline for the 2027 BWSC code and amended the following changes: 
// 8 bit 7 seg -> 4 bit new layout set speed, actual speed, colon in middle flashing means a battery warning, first decimal is accel, 2nd means actual speed is +100, 3rd is regen active, 4th is actual speed + 100 
// Changed battery_temp from bool to float --> would never produce a battery warning error as temp was always 0 or 1.
// Added a dropout feature for the display so the DRC board doesnt need to be restarted if a losse connection vibrates free
// changed regenactive to be a variable that is true only when both the regen switch and break are applied.
// fixed glitches with speed display breaking when over 100km/h or below 10km/h it should now display properly
// Added I2C timer so if 7-seg doesnt respond will still run the code which paired with the auto-reconnect may mean we dont need to cycle DRCs
// Added a startup self test to check for LED burnout
// Removed a double write to 7-seg to deload the arduino it previously ran whenever a can message was recived and when its timer went off now only when the timer is activated

// Updated by: JLCJ

// ----- LIBRARYS -----
#include <SPI.h>
#include <mcp2515.h>
#include <Adafruit_LEDBackpack.h>
#include "Ticker.h"
#include <Wire.h>
#include <Adafruit_GFX.h>

// ----- DEFINE CONSTANTS -----
#define WHEEL_DIA 0.558               // Meters
#define MARAND_TRITIUM_AC_LIMIT 60.0  //Max Bus Current (Amps) Set in Tritium Configuration as well

// ---- 7-seg settings -------

#define DISPLAY_BRIGHTNESS 5   // the displays brightness from 0 to 15
#define DISPLAY_RETRY_MS 2000  // The time it takes for the DRC to attempt a reconnect with the display.
#define CAN_STALL_MS 1000      // if no speed recived form CAN for 1second will display '--' so the driver knows its an unreliable speed


// ----- MCP2515 Transiver (CAN) -----
MCP2515 mcp2515(53);

// ---- Intalize instance of 4bit 7-segment display -------
Adafruit_7segment LEDDisplay = Adafruit_7segment();

// ----- Tickers (Functions that run at set time intervals) -----
Ticker timer(&setDriverControls22, 100, 0);  // Set -- update set speed????
Ticker timer3(&dispSpeed, 200, 0);           // Can Be Whatever -- Timer to update the 7 seg speed
Ticker timer4(&onCanReceived, 200, 0);       // Set -- Checks a can message was recived?
Ticker timer5(&TelemCANMsg, 1000, 0);        // Can Be Whatever -- Sends messages to CAN Network?

// ----- Select Input Pins -----
int SpeedPot = A0;
int CurrentPot = A1;
int AcceleratorPot = A3;  //select the input pin for the accelerator hall sensor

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
float maxBusCurrent = 1.0;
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

int pwm_fan_pin = 10;  //set as output pin in the setup.

// ----- CAN Struct Frames -----
struct can_frame DriverControls_WS22;  // CAN Message to WS22
struct can_frame busCurrent_WS22;      // CAN Message Bus Current WS22
struct can_frame msgReceived;          // Where Message is initally stored
struct can_frame TelemMessages;        // Telemetry Messages

// ----- IMPORTANT CAN STUFF -----
uint8_t conv_bytes[sizeof(float)];  //for conversion of float to bytes
uint8_t byte_buffer[11];            //for CAN messages in byte format to be transmitted. 11 is the max size.

// ----- CAN ID's -----
const uint16_t DrC22_POTENTIOMETER_ID = 0x101;
const uint16_t DrC22_BUS_ID = 0x102;

const uint16_t DrC_TELEM_ID = 0x500;

const uint16_t TRITIUM22_BUS_MEASUREMENT_ID = 0x302;
const uint16_t TRITIUM22_VELOCITY_ID = 0x303;
const uint16_t TRITIUM22_TEMP_ID = 0x30b;

const uint16_t ORION_TEMP_ID = 0x701;
const uint16_t ORION_VOLTAGE_ID = 0x702;

// ---- Initalize 7seg variables -----
const uint8_t DISPLAY_ADDR = 0x70;  // The address of the I2C based 7seg
unsigned long lastDisplayRetry = 0;
unsigned long lastVelocityMsg = 0;

///////////////////////////
//// ----- SETUP ----- ////
///////////////////////////
void setup() {

  Serial.begin(9600);

  // ----- SET UP DIGITAL PINS -----
  pinMode(45, INPUT_PULLUP);  // IGNITION
  pinMode(43, INPUT_PULLUP);  // REGEN
  pinMode(41, INPUT_PULLUP);  // REVERSE
  pinMode(37, INPUT_PULLUP);  // BRAKE PRESSED
  pinMode(39, INPUT_PULLUP);  // BRAKE NOT PRESSED
  pinMode(33, INPUT_PULLUP);  // ACCELERATOR
  pinMode(10, OUTPUT);        // pwm for tritium cooling fan.

  // ----- INITIALIZE 7Seg & WAIT -----
  //---- Start I2C hardware --------
  Serial.println("Step 1: about to start I2C");  //debug line
  Serial.flush();                                //debug line
  Wire.begin();
  // setWireTimeout = if any I2C transfer takes over 3 ms, give up instead of freezing forever;
  // "true" = also reset the I2C hardware so the bus can recover. Protects the drive controls.
  Wire.setWireTimeout(3000, true);

  // ----- Start display -----------

  Serial.println("Step 2: I2C started looking for display");

  // ------- Check 7seg states ----------

  displayStart = segStart();  // attempt to start display
  if (displayStart) {
    Serial.println("7-Seg Initalized");
    displaySelfTest();  // lights all segments for 1 second
  } else {
    Serial.println("7-Seg Failed to Initalize - will keep retrying");
  }
  delay(1000);  //let users read initalization messages takes 1 second...
  // ----- START MCP2515 CHIP -----
  mcp2515.reset();
  mcp2515.setBitrate(CAN_125KBPS, MCP_8MHZ);
  mcp2515.setNormalMode();

  // ----- Configure Timers -----
  timer.start();
  timer3.start();
  timer4.start();
  timer5.start();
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
  // ----- If CAN Message with no Error -----
  if (mcp2515.readMessage(&msgReceived) == MCP2515::ERROR_OK) {
    Serial.println("CAN ID MESSAGE RECIVED");

    // ----- Prints CAN Message Bit By Bit in HEX -----
    for (int i = 0; i < msgReceived.can_dlc; i++) {
      Serial.println(msgReceived.data[i], HEX);
      Serial.print(" ");
    }
  }

  // ----- READ TRITIUM VELOCITY -----
  if (msgReceived.can_id == TRITIUM22_VELOCITY_ID) {
    CANdecoder(actualspeedrpm, actualspeed_ms);
    lastVelocityMsg = millis();
  }

  // ----- READ TRITUM CASE TEMP -----
  if (msgReceived.can_id == TRITIUM22_TEMP_ID) {
    CANdecoder(motor_temp, heat_sink_temp);

    if (heat_sink_temp < 45) {
      analogWrite(pwm_fan_pin, 0);
    } else if (heat_sink_temp < 65) {
      analogWrite(pwm_fan_pin, 255);  //100% is 255
    } else {
      analogWrite(pwm_fan_pin, (255 * ((0.05 * heat_sink_temp) - 2.25)));  // seems wrong e.g. if heat_sink_temp is 50 degrees 0.05*50 = 2.5, 2.5-2.25 = 0.25, 255/0.25 = 1025 where the max is 255
    }
  }

  // ----- READ ORION TEMP MESSAGES -----
  // WORK TO BE DONE FIND MESSAGED & WHAT TO DO WITH TEMP
  if (msgReceived.can_id == ORION_TEMP_ID) {
    battery_temp = msgReceived.data[4];
  }
  if (battery_temp > 45) {
    Battery_Flag = 1;
  }

  // ----- READ ORION VOLTAGE MESSAGES -----
  if (msgReceived.can_id == ORION_VOLTAGE_ID) {
    lowcell_voltage = (((msgReceived.data[1] << 8) + msgReceived.data[0])) / 10000.0;
    highcell_voltage = (((msgReceived.data[3] << 8) + msgReceived.data[2])) / 10000.0;
  }
  if (highcell_voltage > 4.45) {
    Battery_Flag = 1;
  }
  if (lowcell_voltage < 2.75) {
    Battery_Flag = 1;
  }
}

//////////////////////////////////////////////
//// ----- SEND MESSAGES TO TRITIUM ----- ////
//////////////////////////////////////////////

void setDriverControls22() {
  // ----- CAN ID & DLC -----
  DriverControls_WS22.can_id = DrC22_POTENTIOMETER_ID;
  DriverControls_WS22.can_dlc = 8;

  // ----- CLEAR MESSAGE -----
  for (int c = 0; c < 8; c++) {
    DriverControls_WS22.data[c] = 0x00;
  }

  // ----- WRITE DESIRED SPEED & CURRENT -----
  // ----- BIT 00-31: RPM -----
  *(float *)(conv_bytes) = send_Speed * 60 / (3.1415 * WHEEL_DIA);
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
  busCurrent_WS22.can_dlc = 8;

  // ----- CLEAR MESSAGE -----
  for (int c = 0; c < 8; c++) {
    busCurrent_WS22.data[c] = 0x00;
  }

  // ----- WRITE BUS CURRENT -----
  // ----- BIT 00-31: BUS CURRENT -----
  *(float *)(conv_bytes) = maxBusCurrent;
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
  TelemMessages.can_dlc = 8;

  // ----- CLEAR MESSAGE -----
  for (int c = 0; c < 8; c++) {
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
    LEDDisplay.writeDigitRaw(pos, 0xFF);  // 0xFF = all 8 bits on = every segment in that position
  }
  LEDDisplay.writeDisplay();  // send it to the display
  delay(1000);                // hold for 1 second to give time to check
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
      if (displayStart) Serial.println("7-Seg reconnected");
    }
    return;  //quits early if display wasnt on (no wasted time on usless commands)
  }

  // ----- Get Variables -----
  int actualKmh = constrain(abs(actualspeed_ms) * 3.6, 0, 150);  // find in kmh where it cannot exceed 150 (removes noise values)
  int setKmh = constrain(pot_speed_reading_kmh, 0, 150);         //convert to int where it cannot exceed 150 (removes noise values)

  // --- Display the characters and states ------

  // writeDigitNum(position, Value to display, decimal place true or false)
  LEDDisplay.writeDigitNum(0, (setKmh / 10) % 10, !digital_accel);
  LEDDisplay.writeDigitNum(1, setKmh % 10, setKmh >= 100);

  // Colon flash if battery warning...
  LEDDisplay.drawColon(Battery_Flag && ((now / 500) % 2));  // A slightly quicker method of instantly updating the Colon in the event of a battery fault && the now makes the colon flash.

  // check if last CAN MSG was over CAN_STALL_MS
  if (now - lastVelocityMsg > CAN_STALL_MS) {  //if CAN Failed will display '--'
    LEDDisplay.writeDigitRaw(3, regenactive ? 0xC0 : 0x40);
    LEDDisplay.writeDigitRaw(4, 0x40);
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
    Serial.println("7-Seg lost - will retry");
  }
}

///////////////////////////////
//// ----- Main Loop ----- ////
///////////////////////////////
void loop() {

  // ----- 800 Used as when read pot would not give full output as they are connected in Parallel -----
  pot_current_Read = analogRead(CurrentPot) / 800.0;
  pot_speed_reading = analogRead(SpeedPot) / 800.0;

  // ----- Calc Variable -----
  pot_speed_reading_ms = pot_speed_reading * 30.0;
  pot_speed_reading_kmh = pot_speed_reading_ms * 3.6;
  Sent_Speed_RPM = send_Speed * 60 / (3.1415 * WHEEL_DIA);

  // ----- Calc Fraction of Max Current (60A) to send -----
  Marand_SendAmps = pot_current_Read * MARAND_TRITIUM_AC_LIMIT;

  // ----- SAFTEY -----
  if (Marand_SendAmps > MARAND_TRITIUM_AC_LIMIT) {
    Marand_SendAmps = MARAND_TRITIUM_AC_LIMIT;
  }

  // ----- READ INPUTS -----
  ignition = digitalRead(45);
  regen = digitalRead(43);
  rev = digitalRead(41);
  brake = digitalRead(37);
  digital_accel = digitalRead(33);

  // ----- PRINT USEFUL INFOMATION -----
  // ----- PRINT POT INFOMATION -----
  Serial.println("--------------------------------------------------------------------------------------");
  Serial.print("Current Pot: ");
  Serial.print(pot_current_Read);
  Serial.print(" Speed Pot: ");
  Serial.println(pot_speed_reading);

  // ----- PRINT REAL TIME INFOMATION -----
  Serial.print("Current: ");
  Serial.print(Marand_SendAmps);  // This is the fraction of the current otherwise you dont know what fraction is being send contiuniely, the current always gets sent at 0.0 A through the pedal
  Serial.print(" Sent Speed: ");
  Serial.print(Sent_Speed_RPM);
  Serial.print("  Motor Speed (kmh): ");
  Serial.println(abs(actualspeed_ms) * 3.6);

  // ----- PRINT SWITCH INFOMATION -----
  Serial.print("Ignition: ");
  Serial.print(!ignition);
  Serial.print(" Direction: ");
  Serial.print(!rev);
  Serial.print(" Brake: ");
  Serial.print(!brake);
  Serial.print(" Regen: ");
  Serial.print(!regen);
  Serial.print(" Acc: ");
  Serial.println(!digital_accel);
  Serial.print("Actively Reg: ");
  Serial.println(regenactive);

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
  timer4.update();
  timer5.update();


}  // end main loop
