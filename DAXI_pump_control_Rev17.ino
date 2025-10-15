/*
  DAXI automatic dish refil code; also checks for thermal runaway of the heater
  ERRORS:
  matrix danger should be fixed in REV13

  REVISIONS:
  Rev 11 - working, still needs safety cutoff working and testing of all the pump functions. Tested the active threshold for WET and it works very well
  Rev 12 - added matrix LED display to show what state the device is in. DRY sensing tested and works well. Added a room offset as there seems to be a room temp offset error of around 1.5-2c
         - added the safety code for average temp of the safety sensor, not instant yet
  Rev 13 - safety SOFT average tested, matrix error should be fixed
  Rev 14 - adding undertemp code
  Rev 15 - the heater element is now in the dish, outlet port on the pump is now #4 not #6. #6 is plumbed to the falcon tube for initialization. Slowed down the pump dispense speed to 50 from 100
  Rev 16 - installing the thermal runaway part of the system, internal dish safety sensor, wiring to the power relay and enabling the code
  Rev 17 - the time wait while the dish heats up needs to be 8 minutes for the new heating element which is slower. Line 419
  Rev 18


  NEED TO DO:
  Check the dispense water function works correctly, not sure it does. Run it manually with the pump connected - SO FAR WORKS - more testing on the microscope required
  Need to add some kind of check on the REF temp, vs room. If the heater is faulty etc. It can't run or start dispensing liquid - COMPLETE
  boolean on the safety and fill, can't allow pump filling ops if the overtemp is TRUE - COMPLETE
  Read one value for sensors at the start and populate all the arrays with that value, rather than fixed values trying to guess - COMPLETE
  Offset issues, check for value offsets on sensors that should match
  Check on the water temperature absolute value, is it within bounds? - overtemp is covered so add undertemp
  should it dispense 1ml or 1.5ml instead of 0.5ml?

*/

// matrix:
#include "Arduino_LED_Matrix.h"
ArduinoLEDMatrix matrix;

// TEST REMOVE
float test = 0;

// thermistor integer reading from analog ports
int read_wet_upper = 0; // int read for the upper sensor normally WET
int read_dry_upper = 0; // int read for the normall DRY upper sensor
int read_safe = 0; // int read for the safety sensor measuring the heater temp
int read_ref_temp = 0; // the reference thermistor which is located right next to the control thermistor
int read_room_temp = 0; // the room temperature thermistor
int room_offset = 100; // int value, add this to the room temp reading as there is an offset error otherwise, have to adjust this in the lab

// calculated floats from temperature reads
float upper_wet_temp = 0; // upper thermistor temperature, normally WET and tracks ref
float safety_temp = 0; // rear safety thermistor
float upper_dry_temp = 0; // upper thermistor tempeature, normally DRY and tracks room temp
float ref_temp = 0; // reference temperature, tracks water temp and the controller temperature
float room_temp = 0; // the room temperature calculated

// delta values between sensors, floats
float t_delta_upp_wet_ref = 0.0; // delta of the REF to the upper WET sensor, this value should be low if the dish is correctly filled
float t_delta_upp_dry_ref = 0.0; // delta of the REF to the upper DRY sensor, this value should normally be higher, if it goes low the dish has too much water
float t_delta_upp_wet_dry = 0.0; // delta of the WET upper sensor to the DRY upper sensor, this value should normally be higher, if it goes low the dish has too much water
float t_delta_room_ref = 0.0; // delta of the room temperature to the reference thermistor, used for the calculated threshold
float t_delta_safe_ref = 0.0; // delta of the REF to the safety sensor on the heater
// delta threshold values, floats
float wet_ok = 1.6; // if the delta between WET and REF is less than this value the dish has enough liquid
float dry_ok = 2.0; // if the delta between DRY and REF is more than this value the dish is not over filled
float safe_ok = 10.0; // if the delta between REF and the safety sensor is less than this there is no overheating condition
float room_ref_wet = 0.05; // this is a scalar value used to calculate the floating active threshold for wet. The threshold = (delta room to ref) * room_ref_wet. EG REF=29.5c, ROOM=21.5c, room_ref_wet=0.2. threshold = (29.5-19.5)*0.2 = 1.6c
// was 0.2 in REV13. Reducing it. Looks like 0.05 to 0.2 is the range to consider
float room_ref_dry = 0.035; // this is a scalar value used to calculate the floating active threshold for dry. The threshold = (delta room to ref) * room_ref_dry. EG REF=29.5c, ROOM=21.5c, room_ref_dry=0.25. threshold = (29.5-19.5)*0.25 = 2.0c
// was 0.25 in REV13. Might need updating
float active_wet_thresh = 1.6; // active wet to ref threshold, this is calculated from room_ref and delta room/ref as explained above
float active_dry_thresh = 2.0; // active dry to ref threshold, this is calculated from room_ref and delta room/ref as explained above

// safety values:
float temp_hard_safe = 15.0; // delta between the liquid (REF) temperature and the outside heating element sensor maximum HARD limit. This means if this value is ever exceeded even for 1 sample the heater controller is turned OFF. 25 centigrade
float temp_soft_safe = 12.0; // delta between the liquid (REF) temperature and the outside heating element sensor maximum SOFT limit. This if the 3 minute average delta exceeds this value the heater controller is turned OFF. 18.0c
// undertemp values:
float temp_cold = 26.0; // if the temperature goes under this value the dish is considered undertemp, set the boolean true

// booleans
bool startup = true; // used to run the initialize ONCE on startup
// temperature booleans
bool overtemp = false; // the heater is over the safety threshold and needs turning off
bool liquid_low = false; // the liquid level is low and requires a top up
bool liquid_over = false; // the liquid level is over the max 
bool undertemp = false; // the liquid is under the minimum temperature
// threshold booleans
bool active_preset = true; // sets if the system uses active thresholds from room to liquid measurement or if it uses fixed coded delta T's to define levels

// Averaging variables and arrays
// at 1 second timer, these are 1 minute averages
unsigned int ref_t_value[60]; // reference temperature
unsigned int upp_w_value[60]; // upper WET sensor
unsigned int upp_d_value[60]; // upper DRY sensor
// safety array
unsigned int safe_value[60]; // safety sensor
// array size
int array_size = 59; // size of the arrays for the 3 sensors. Remember starts at ZERO 
// average variables
unsigned int av_ref = 0; // reference sensor sum for averaging, average
unsigned int av_upp_w = 0; // upper wet sensor sum for averaging, average
unsigned int av_upp_d = 0; // upper dry sensor sum for av, average
unsigned int av_safe = 0; // safety sum for av, average
// counter for averaging
int av_count = 0;

// timer values
int serial_delay = 100; // serial delay
int pump_valve_delay = 4000; // delay for port switch, 4 seconds
int main_timer =1000; // main loop timer/clock normally 1 second
int dec_timer = 180; // number of seconds a boolean change has to occur before it is actionable, 3 mins
int dec_counter = 0; // counter for the dec_timer


// setup
void setup() {
  // declare the outputs
  pinMode(13, OUTPUT); // the main LED (orange) on the arduino
  pinMode(11, OUTPUT); // control to turn off the heater controller, note TRUE is POWER OFF, FALSE is POWER ON. This is to allow the controller to be powered FIRST before the arduino

  // declare the inputs
  pinMode(A0, INPUT); // room temperature bead thermistor for a reference on the room temp
  pinMode(A1, INPUT); // the upper thermistor sensor, normally should be immersed in water. When this is detected low temp the system fills with water
  pinMode(A2, INPUT); // the safety sensor, this is on the reverse side of the other thermistors to detect if the heater goes overtemp
  pinMode(A3, INPUT); // the reference thermistor, this is next to the control thermistor. This measures the reference temp of the water which varies a little from the setpoint
  pinMode(A4, INPUT); // the overfill sensor. This is normally dry and temperature at room temp. If this temperature rises beyond a threshold then the dish is overfilled

  // set the ADC's
  delay(100);
  analogReadResolution(12); // Set ADC resolution to 12 bits (0-4095)
  delay(100);

  // start the serial ports:
  Serial1.begin(9600); // comms to the pump - this is the UART port
  delay(500); // serial startup
  Serial.begin(9600); // comms to USB
  delay(500); // serial startup
} // end of setup---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

// ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
// read and calculate the temperatures of all the thermistors
void read_temps() {
// read all the analog ports:
read_room_temp = analogRead(A0);
read_wet_upper = analogRead(A1);
read_safe = analogRead(A2);
read_ref_temp = analogRead(A3);
read_dry_upper = analogRead(A4);
read_room_temp = read_room_temp + room_offset; // add the offset to error correct
} // end of read_calc_temp

// figure out the averages of the temperatures here, using unsigned integers
void average_vals(){
// zero the previous averages
av_ref = 0; // zero average ref
av_upp_w = 0; // zero average wet
av_upp_d = 0; // zero average dry
av_safe = 0; // zero average safe

// add the new values in to the array locations, av_count:
ref_t_value[av_count] = read_ref_temp; // put the latest int value in for ref
upp_w_value[av_count] = read_wet_upper; // put the latest int value in for WET upper
upp_d_value[av_count] = read_dry_upper; // put the latest int value in for DRY upper
safe_value[av_count] = read_safe; // put the latest int value in for SAFE sensor

// sum the arrays:
for (int i = 0; i < array_size; i++) {
  av_ref = av_ref + ref_t_value[i];
  av_upp_w = av_upp_w + upp_w_value[i];
  av_upp_d = av_upp_d + upp_d_value[i];
  av_safe = av_safe + safe_value[i];
}

// divide by the array size to create the new average values
av_ref = av_ref / array_size;
av_upp_w = av_upp_w / array_size;
av_upp_d = av_upp_d / array_size;
av_safe = av_safe / array_size;

// increment the counter
av_count = av_count + 1;

// if the counter gets to 60 reset it
if (av_count == array_size){
  av_count = 0; // reset the counter for average
} // end of IF
} // end of average function

// set the booleans based off the temperature readings and deltas
void calc_set_booleans() {
// convert the INT to floating real temps:
upper_wet_temp = (-0.026*av_upp_w)+78.5; // upper_temp now in centigrade, normally WET sensor. AVERAGE
upper_dry_temp = (-0.026*av_upp_d)+78.5; // upper_temp now in centigrade, normally DRY sensor. AVERAGE
ref_temp = (-0.026*av_ref)+78.5; // ref_temp now equals the same temp as the controller and water. AVERAGE
room_temp = (-0.026*read_room_temp)+78.5; // room_temp now equals the room temperature, instantaneous value
safety_temp = (-0.026*av_safe)+78.5; // safety_temp now in centigrade, AVERAGE

// calc the deltas
// ref to safety, average
t_delta_safe_ref = safety_temp - ref_temp; // delta of the safety temp to the REF temp, this value will increase with the heater on and drop to the REF temp cycling 
// wet to ref, average
t_delta_upp_wet_ref = ref_temp - upper_wet_temp; // delta of the REF to the upper WET sensor, this value should be low if the dish is correctly filled
// dry to ref, average
t_delta_upp_dry_ref = ref_temp - upper_dry_temp; // delta of the REF to the upper DRY sensor, this value should normally be higher, if it goes low the dish has too much water
// wet to dry, average
t_delta_upp_wet_dry = upper_wet_temp - upper_dry_temp; // delta of the WET upper sensor to the DRY upper sensor, this value should normally be higher, if it goes low the dish has too much water
// ref to room temperature
t_delta_room_ref = ref_temp - room_temp; // delta of the REF temp (30c) minus the ROOM temp. Note REF is average and the room is instant temp. This is because the room temp doesn't vary quickly and the bead thermistor has more thermal mass

// Get rid of negative values:
if (t_delta_upp_wet_ref < 0)t_delta_upp_wet_ref=0;
if (t_delta_upp_dry_ref < 0)t_delta_upp_dry_ref=0;
if (t_delta_room_ref < 0)t_delta_room_ref=0;
if (t_delta_safe_ref < 0)t_delta_safe_ref=0;

// Calculate the active thresholds based off the room temperature and the ref
active_wet_thresh = (t_delta_room_ref*room_ref_wet); // calculate the threshold for wet
active_dry_thresh = (t_delta_room_ref*room_ref_dry); // calculate the threshold for dry

// if active_preset is false, then hard coded values are used to determine levels:
if (active_preset == false) {
// set flags according to the thresholds, first setting to TRUE
if(t_delta_upp_wet_ref > wet_ok)liquid_low=true; // if the WET to REF delta is bigger than wet_ok then the liquid is LOW
if(t_delta_upp_dry_ref < dry_ok)liquid_over=true; // if the DRY to REF delta is smaller than dry_ok then the liquid is too HIGH
// flags FALSE
if(t_delta_upp_wet_ref < wet_ok)liquid_low=false; // if the WET to REF delta is lower than wet_ok then the liquid is OK
if(t_delta_upp_dry_ref > dry_ok)liquid_over=false; // if the DRY to REF delta is bigger than dry_ok then the liquid is OK
} // end of active_preset false

// if active_preset is true, then derived values are used to set boolean states:
if (active_preset == true) {
// set flags according to the thresholds, first setting to TRUE
if(t_delta_upp_wet_ref > active_wet_thresh)liquid_low=true; // if the WET to REF delta is bigger than wet_ok then the liquid is LOW active
if(t_delta_upp_dry_ref < active_dry_thresh)liquid_over=true; // if the DRY to REF delta is smaller than dry_ok then the liquid is too HIGH active
// flags FALSE
if(t_delta_upp_wet_ref < active_wet_thresh)liquid_low=false; // if the WET to REF delta is lower than wet_ok then the liquid is OK active
if(t_delta_upp_dry_ref > active_dry_thresh)liquid_over=false; // if the DRY to REF delta is bigger than dry_ok then the liquid is OK active
} // end of active_preset false

// now set the safety boolean states, which are only hard coded not active threshold:
if(t_delta_safe_ref > temp_soft_safe)overtemp=true;
if(t_delta_safe_ref < temp_soft_safe)overtemp=false;

// set the undertemp boolean here:
if(ref_temp < temp_cold)undertemp=true;
if(ref_temp > temp_cold)undertemp=false;

// set the matrix LED's to display the system state:
if(overtemp == true)matrix.loadFrame(LEDMATRIX_DANGER); // display danger symbol
if(liquid_low == true || liquid_over == true && overtemp == false)matrix.loadFrame(LEDMATRIX_EMOJI_SAD); // display sad face, water is LOW or OVERFILLED, only is overtemp is FALSE
if(liquid_low == false && liquid_over == false && overtemp == false)matrix.loadFrame(LEDMATRIX_EMOJI_HAPPY); // everything is good display happy face
} // end of calc set booleans

// When one of the actionable conditions has occured, such as the level being LOW or OVERFILL this functions confirms the condition is stable over minutes
// before taking action to fill the dish or alert it is over filled
void confirm_checks(){
// if liquid is LOW or liquid is OVER or overtemp
if (liquid_low == true || liquid_over == true || overtemp == true){ // if of these are TRUE, the level being LOW or HIGH
    //if(liquid_low==true)Serial.println("Liquid low is TRUE");
    //if(liquid_over==true)Serial.println("Liquid over is TRUE");
    //if(overtemp==true)Serial.println("Overtemp is TRUE");
    ++dec_counter; // increment the counter
    if(dec_counter >= dec_timer){ // if after incrementing the counter it has reached the limit then boolean action is valid
        // actions here:
        if (liquid_low == true && liquid_over == false && overtemp == false){ // if the level is too low the dish needs more liquid adding, make sure other flags are FALSE
          dispense_water(); // dispense water to the dish
        }
        if (liquid_over == true && liquid_low == false && overtemp == false){ // if the level is too high? not sure of action here? other flags FALSE
          // what to do if liquid is over?
        }
        if (overtemp == true){ // overtemp average is over the limit, the system needs to be shut off, does it matter what the other flags are? 
          // safety triggered, shut down the temperature controller:
          system_shutoff(); // shut off
        }
        dec_counter = 0; // reset the counter
    } // end of IF
} // end of IF

// if false reset the counter again
if (liquid_low == false && liquid_over == false && overtemp == false){ // if all are FALSE, reset the counter and do nothing else
dec_counter = 0; // reset the counter
} // end of IF
} // end of confirm_checks

// pump dispense here, just dispenses a full syringe
// the system then goes back to normal and if the level is low this will be repeated again, until the level low is FALSE
// does not assume the pump is ready to dispense so sends fill pump commands first
void dispense_water() {
// check the booleans are correct first:
Serial.println("Replenish the dish liquid level");
delay(serial_delay);
refil_pump(); // makes sure the pump is full
empty_syringe(); // empty the syringe full volume
delay(serial_delay);
refil_pump(); // fill the pump
empty_syringe(); // empty out the syringe
} // end of dispense water

// check the booleans and either top up the dish or switch off the heater
void system_shutoff() {
// if the safety limit has been passed, switch off the heater
  digitalWrite(11, true); // activate the relay to SHUT OFF the temp controller
  while(1){
    Serial.println("The heater passed the threshold of safety and has been disabled to prevent thermal runaway");
    delay(20000);
  } // endless while loop
} // end of the system_shutoff


// sends data through the USB port to inform the parameters, this only runs on a slow period
void inform_status() {
Serial.println(" ");
Serial.println("--------------------------------------------------------------------------------------");
Serial.print("Liquid temp: ");
Serial.print(av_ref);
Serial.print("   ");
//
Serial.print("Room temp: ");
Serial.println(room_temp);
//
Serial.print("Safety temp: ");
Serial.print(safety_temp);
Serial.print("   ");
//
Serial.print("Ref to Safety delta: ");
Serial.println(t_delta_safe_ref);
//
Serial.print("Ref to WET delta: ");
Serial.print(t_delta_upp_wet_ref);
Serial.print("   ");
//
Serial.print("Ref to DRY delta: ");
Serial.println(t_delta_upp_dry_ref);
//
Serial.println("--------------------------------------------------------------------------------------");
Serial.println(" ");
} // end of inform status




void plot(){

Serial.print("WAT:");
Serial.print(ref_temp);  // ref temperature the main heater set temperature of the water at the bottom of the dish
//
Serial.print(",");
//
Serial.print("RM:");
Serial.print(room_temp); // room temp of the ambient air temp
//
Serial.print(",");
//
Serial.print("REFDRY:");
Serial.print(t_delta_upp_dry_ref*10); // this is the delta temp between the upper DRY sensor which should be lower than the water and the ref temp
//
Serial.print(",");
//
Serial.print("REFWET:");
Serial.print(t_delta_upp_wet_ref*10); // average of the WET upper sensor, this should normally be wet and very little delta between this and water temp
//
Serial.print(",");
//
Serial.print("actWET:");
Serial.print(active_wet_thresh*10); // threshold where WET sensor is considered WET or DRY. if REFWET passes this the dish is LOW on liquid
//
Serial.print(",");
//
Serial.print("actDRY:");
Serial.print(active_dry_thresh*10); // threshold where DRY sensor is considered WET or DRY. if REFDRY passes this the dish is over filled
//
Serial.println(",");
//Serial.println(t_delta_upp_wet_dry);

} // end plot


// main loop
// ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
void loop() {
  // if this is power up, initialize the system
  if (startup == true) { // if startup is not false
  init_system_start(); // initialize the pump and valve
  //Read analog inputs and use to populate the average arrays
  ref_t_value[0] = analogRead(A3); // reference temp
  upp_w_value[0] = analogRead(A1); // upper wet sensor
  upp_d_value[0] = analogRead(A4); // upper dry sensor
  safe_value[0] = analogRead(A2); // safety sensor
  // populate arrays with nominal values:
  for (int i = 0; i < array_size; i++) {
    ref_t_value[i] = ref_t_value[0]; // reference temperature, start 32c 1780
    upp_w_value[i] = upp_w_value[0]; // upper WET sensor, start 32c 1780
    upp_d_value[i] = upp_d_value[0]; // upper DRY sensor, start 16c 2400
    safe_value[i] = upp_d_value[0]; // safety sensor, start 35c 1670
  } // end of for
    matrix.begin(); // start the LED matrix
    Serial.println("Running the initialize at the start"); // Print init message
    startup=false;
  } // end of startup/initialize

  // Main code loop here:
  // read the temperatures, 
  read_temps();
   // create the rolling average
  average_vals();
  // calculate and set the booleans
  calc_set_booleans();
  // if any states change confirm over time, take action
  confirm_checks();
  // plot the values on the arduino IDE
  plot();

  // main timer delay for loop:
  delay(main_timer);
} // end of loop


// initialize the system on POWER UP
void init_system_start() 
{
startup = false; // 
// initialize the pump
init_pump();
// check the syringe is full
refil_pump();
// now read the temperatures and define the check values
delay(3000); // wait 3 seconds
Serial.println("Pump init complete, now waiting for 8 minutes for the temperature to equilibrate");
delay(480000); // wait 3 minutes for Rev16. Rev17 requires 8 minutes with the new slower lower power heater
Serial.println("Finished the initialization and wait time for temperature");
} // end of init system

// initialize the pump
void init_pump() {
Serial.println("Initialize pump");
delay(serial_delay);
Serial1.println("/1I1R"); // make sure at PORT1 if the pump has been left on, otherwise will pump to the dish
delay(pump_valve_delay);
Serial1.println("/1ZR"); // /1ZR initialize the pump
delay(25000); // 25 second delay
Serial1.println("/1V900"); // make sure the syringe is at the normal (fast) speed
delay(serial_delay);
} // end of init_pump

// go to the input valve position
void input_pump() {
Serial.println("Go to input port");
delay(serial_delay);
Serial1.println("/1I1R"); //
delay(pump_valve_delay);
} // end of input_pump

// go to the output valve position
void output_pump() {
Serial.println("Go to output port");
delay(serial_delay);
Serial1.println("/1I4R"); //
delay(pump_valve_delay);
} // end of output_pump

// refil the syringe
void refil_pump() {
input_pump(); // go to input
fill_syringe(); // fill 
output_pump(); // output
} // end of refil

// refil the syringe to full
void fill_syringe() {
Serial.println("Refil the syringe");
Serial1.println("/1V900R"); // set the syringe speed to max which is 900
delay(serial_delay);
Serial1.println("/1A3000R"); // refil 3000, 500uL
delay(7000); // NOM 7000
} // end of fill syringe

// dispense full syringe
void empty_syringe() {
Serial.println("Empty syringe");
Serial1.println("/1V50R"); // slow the pump, 50 in REV15, 100 for REV14
delay(1000);
Serial1.println("/1A0R");
delay(124000); // 124 seconds to dispense the syringe volume
}
