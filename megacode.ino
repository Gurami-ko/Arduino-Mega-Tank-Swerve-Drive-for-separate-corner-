
#include <math.h>
#include <string.h>

constexpr int ZERO_BTN_PIN = 15;
constexpr int ZERO_BTN_PIN1 = 14;
volatile bool zeroing = false;

const int DIP_PIN_1 = 8;
const int DIP_PIN_2 = 9;
const int DIP_PIN_3 = 10;
const int DIP_PIN_4 = 11;

volatile int BLDC_STATE1 = 0;
volatile int BLDC_STATE2 = 0;

volatile int DC_STATE1 = 0;
volatile int DC_STATE2 = 0;

volatile int8_t hallDirection = 1;  // Default to normal

String serialBuffer = "";
// make it remember the angles'
//dip Switches

volatile float rx = 0.0;  // length in x from center to wheel
volatile float ry = 0.0;  // lenght in y from center to wheel
volatile float vy = 0.0;

// Following the Y(up) and X(left) axis convention.
constexpr float HALF_LENGTH = 0.3634;  // 28.65inch / 2 to meters in X
constexpr float HALF_WIDTH = 0.4013;   // 31.65inch / 2 to meters in Y
















//Driving State
enum DriveState {
  STATE_IDLE,
  STATE_STEERING,
  STATE_DRIVING
};
DriveState robotState = STATE_IDLE;








enum WheelPosition : uint8_t {
  POS_FRONT_LEFT = 0b0001,  // Only DIP 1 is ON
  POS_BACK_LEFT = 0b0010,   // Only DIP 2 is ON
  POS_BACK_RIGHT = 0b0100,  // Only DIP 3 is ON
  POS_FRONT_RIGHT = 0b1000  // Only DIP 4 is ON
};




volatile uint8_t dipState = 0;


//////////////////////
// ==== BLDC =======
//////////////////////
// BLDC driver pins
constexpr int EN_PIN = 12;
constexpr int FR_PIN = 13;
constexpr int SV_PIN = 6;
// those puns come from driver and connect with bldc hall sensor pins then teensy
constexpr int HALL_A = 18;
constexpr int HALL_B = 19;
constexpr int HALL_C = 20;
// approximation of total steps around the circle
constexpr int TOTAL_STEPS = 1400;
constexpr int COASTING_STEPS = 20;

volatile int bldcSteps = 0;
volatile uint8_t prevHall = 0;
















volatile float current_steer_angle = 0.0;
volatile float current_drive_velocity = 0.0;
volatile float target_steer_angle = 0.0;
volatile float target_drive_velocity = 0.0;
volatile float pending_drive_velocity = 0.0;
















// PID Gains
volatile float steer_kp = 1.0;
volatile float steer_ki = 0.0;
volatile float steer_kd = 0.0;
















volatile float drive_kp = 5.0;
volatile float drive_ki = 0;
volatile float drive_kd = 0;
















// PID State Variables
float steer_integral = 0.0;
float prev_steer_error = 0.0;
float drive_integral = 0.0;
float prev_drive_error = 0.0;
















int targetSteps = 0;
bool bldcActive = false;  // thus is so we can eather move or turn

float targetAngle = 0.0;
//////////////////////
// ==== DC =========
//////////////////////
// motor encoder and h-bridge pins
constexpr int ENCODER_A = 2;
constexpr int ENCODER_B = 3;
constexpr int PWM_PIN = 16;
constexpr int IN1 = 4;
constexpr int IN2 = 5;


















volatile float drive_control = 0.0;
volatile int32_t encoderCount = 0;
volatile int32_t prevEncoderCount = 0;
volatile uint8_t prevState = 0;
uint32_t prevTime = 0;
















float CPR = 9050;           // adjust
float wheel_radius = 0.10;  // meters
















// motor accepts pwm signals soo speed can be controlled from here with numbers 0-255
int motorSpeed = 0;
int dcState = 0;












// Timing
uint32_t prev_pid_time = 0;
constexpr uint32_t PID_INTERVAL_MICROS = 10000;  // 10,000 microseconds = 10ms (100 Hz)
uint32_t last_cmd_time = 0;
constexpr uint32_t CMD_TIMEOUT_MS = 150;












//////////////////////
// ==== HALL LUT ====
//////////////////////
// look up table for hand-made motor controller, tracking the motion of BLDC
const int8_t hallLUT[8][8] = {
  { 0, 0, 0, 0, 0, 0, 0, 0 },
  { 0, 0, 0, 1, 0, -1, 0, 0 },
  { 0, 0, 0, 0, 0, 0, 1, 0 },
  { 0, -1, 1, 0, 0, 0, 0, 0 },
  { 0, 0, 0, 0, 0, -1, 0, 0 },
  { 0, 1, 0, 0, -1, 0, 0, 0 },
  { 0, 0, -1, 0, 1, 0, 0, 0 },
  { 0, 0, 0, 0, 0, 0, 0, 0 }
};








// Wheel Encoder LUT
const int8_t quad_table[16] = {
  0, -1, +1, 0,
  +1, 0, 0, -1,
  -1, 0, 0, +1,
  0, +1, -1, 0
};








void dipSw() {
  // 1. Pack the 4 digital reads into a single 4-bit integer
  dipState = 0;




  dipState |= (!digitalRead(DIP_PIN_1)) << 0;  // Bit 0
  dipState |= (!digitalRead(DIP_PIN_2)) << 1;  // Bit 1
  dipState |= (!digitalRead(DIP_PIN_3)) << 2;  // Bit 2
  dipState |= (!digitalRead(DIP_PIN_4)) << 3;  // Bit 3




  // 2. Evaluate the state
  switch (dipState) {
    case POS_FRONT_LEFT:
      rx = -HALF_LENGTH;
      ry = -HALF_WIDTH;
      BLDC_STATE1 = 1;
      BLDC_STATE2 = 0;
      DC_STATE1 = 1;
      DC_STATE2 = 0;
      //hallDirection = -1;
      break;

    case POS_BACK_LEFT:
      rx = -HALF_LENGTH;
      ry = -HALF_WIDTH;
      BLDC_STATE1 = 0;
      BLDC_STATE2 = 1;
      DC_STATE1 = 1;
      DC_STATE2 = 0;
      break;

    case POS_BACK_RIGHT:
      rx = -HALF_LENGTH;
      ry = HALF_WIDTH;
      BLDC_STATE1 = 0;
      BLDC_STATE2 = 1;
      DC_STATE1 = 0;
      DC_STATE2 = 1;
      break;

    case POS_FRONT_RIGHT:
      rx = HALF_LENGTH;
      ry = HALF_WIDTH;
      BLDC_STATE1 = 0;
      BLDC_STATE2 = 1;
      DC_STATE1 = 0;
      DC_STATE2 = 1;
      break;

    default:
      // FAILSAFE: If no switches are ON, or multiple switches are ON
      // we default to 0.0 to prevent the robot from executing dangerous math.
      rx = 0.0;
      ry = 0.0;
      Serial.println("WARNING: Invalid DIP Switch Configuration!");
      break;
  }
}
//////////////////////
// ==== ISR =========
//////////////////////
// attach interrupt with hall sensor pins so we would not skip any state
// this function reads 3 hall states, figures out new state, uses lookup table to determine direction and
// adds or subtracts step of rotation
void hallISR() {








  if (zeroing) return;
  uint8_t curr =
    (digitalRead(HALL_A) << 2) | (digitalRead(HALL_B) << 1) | (digitalRead(HALL_C));
















  if (curr == prevHall || curr == 0 || curr == 7) return;  // here we ignore usless states like 0, 7 or states that did not change from previous












  bldcSteps += hallLUT[prevHall][curr] * hallDirection;  // based on lookup table add or subtract step depending on which direction it moves
  prevHall = curr;
}
















void encoderISR() {
  uint8_t currentState = ((digitalRead(ENCODER_A) << 1) | (digitalRead(ENCODER_B)));
















  uint8_t index = (prevState << 2) | currentState;
















  encoderCount += quad_table[index];
















  prevState = currentState;
}
















//velcity update function
















void updateDriveVelocity() {
  uint32_t now = micros();
  uint32_t elasped = now - prevTime;
  prevTime = now;
















  int32_t counts;
















  noInterrupts();
  counts = encoderCount;
  interrupts();
















  int32_t dcount = counts - prevEncoderCount;
  prevEncoderCount = counts;
















  if (elasped == 0) return;
















  float dt = elasped / 1000000.0;  // getting it in seconds
















  float rev = (float)dcount / CPR;
  float distance = rev * 2.0 * PI * wheel_radius;
















  current_drive_velocity = distance / dt;
}
















void handleSerial(String cmd);


















//////////////////////
// ==== SETUP ======
//////////////////////
















void setup() {
  Serial.begin(115200);
















  //  zero button to rotate steer bldc
  pinMode(ZERO_BTN_PIN, INPUT_PULLUP);
  pinMode(ZERO_BTN_PIN1, INPUT_PULLUP);
















  pinMode(DIP_PIN_1, INPUT_PULLUP);
  pinMode(DIP_PIN_2, INPUT_PULLUP);
  pinMode(DIP_PIN_3, INPUT_PULLUP);
  pinMode(DIP_PIN_4, INPUT_PULLUP);
















  dipSw();  // reading the dip switches and configuring the location of wheel.




















  pinMode(EN_PIN, OUTPUT);
  pinMode(FR_PIN, OUTPUT);
  pinMode(SV_PIN, OUTPUT);
















  pinMode(HALL_A, INPUT);
  pinMode(HALL_B, INPUT);
  pinMode(HALL_C, INPUT);
















  pinMode(ENCODER_A, INPUT);
  pinMode(ENCODER_B, INPUT);
















  //digitalWrite(EN_PIN, HIGH);
  drive_control = 0.0;
















  attachInterrupt(digitalPinToInterrupt(HALL_A), hallISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(HALL_B), hallISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(HALL_C), hallISR, CHANGE);
































  attachInterrupt(digitalPinToInterrupt(ENCODER_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B), encoderISR, CHANGE);
















































  prevHall =  // get the initiall reading from hall sensors
    ((digitalRead(HALL_A)) << 2) | ((digitalRead(HALL_B)) << 1) | (digitalRead(HALL_C));
















  prevState = (digitalRead(ENCODER_A) << 1) | digitalRead(ENCODER_B);
















  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(PWM_PIN, OUTPUT);
  //|^motor pins two that come from h-bridge
  // typical arduino PWM is 490HZ, but we want to controll motor smothly so increase the frequency of PWM output
  // on teensy we can go as high as 100khz if needed
  //analogWriteFrequency(PWM_PIN, 20000);
  digitalWrite(EN_PIN, LOW);  // enable motor driver
  prevTime = micros();
}
















//////////////////////
// ==== DC DRIVE ====
//////////////////////
















// void driveDC(int state) {
//   if (state == 1) { //forward
//     digitalWrite(IN1, LOW);
//     digitalWrite(IN2, HIGH);
//     analogWrite(PWM_PIN, motorSpeed);
//   } else if (state == 2) { // backwards
//     digitalWrite(IN1, HIGH);
//     digitalWrite(IN2, LOW);
//     analogWrite(PWM_PIN, motorSpeed);
//   } else {
//     analogWrite(PWM_PIN, 0);
//     digitalWrite(IN1, LOW);
//     digitalWrite(IN2, LOW);
//   }
// }
















//////////////////////
// ==== BLDC ========
//////////////////////
















void feedbackControl() {
















  if (digitalRead(ZERO_BTN_PIN) == LOW) {  // If button is pressed (connected to GND)
    zeroing = true;








    analogWrite(SV_PIN, 100);
    digitalWrite(FR_PIN, BLDC_STATE1);








    analogWrite(PWM_PIN, 0);
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);








    // Stop everything BEFORE reset
    delay(50);








    noInterrupts();
    bldcSteps = 0;
    interrupts();








    // reset control state
    steer_integral = 0.0;
    prev_steer_error = 0.0;
    target_steer_angle = 0.0;
    current_steer_angle = 0.0;








    zeroing = false;
    return;
  }
  if (digitalRead(ZERO_BTN_PIN1) == LOW) {  // If button is pressed (connected to GND)

    zeroing = true;








    analogWrite(SV_PIN, 100);
    digitalWrite(FR_PIN, BLDC_STATE2);








    analogWrite(PWM_PIN, 0);
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);








    // Stop everything BEFORE reset
    delay(50);








    noInterrupts();
    bldcSteps = 0;
    interrupts();








    // reset control state
    steer_integral = 0.0;
    prev_steer_error = 0.0;
    target_steer_angle = 0.0;
    current_steer_angle = 0.0;








    zeroing = false;
    return;
  }
















  float dt = PID_INTERVAL_MICROS / 1000000.0;  // (100Hz loop)
















  noInterrupts();
  int steps = bldcSteps;
  interrupts();
















  current_steer_angle = (float)(steps) * (360.0 / TOTAL_STEPS);
















  float steer_error = target_steer_angle - current_steer_angle;








  // Calculate Integral & Derivative
  steer_integral += steer_error * dt;
  steer_integral = constrain(steer_integral, -50.0, 50.0);  // Anti-windup
  if (dt == 0) return;
  float steer_derivative = (steer_error - prev_steer_error) / dt;
  prev_steer_error = steer_error;

  // steering control
  float steer_control = (steer_kp * steer_error) + (steer_ki * steer_integral) + (steer_kd * steer_derivative);
  float steer_pwm = fabs(steer_control);
  // float steer_error = target_steer_angle - current_steer_angle;
  // float steer_control = steer_kp * steer_error;
  // float steer_pwm = fabs(steer_control);

  // steering logic
  if (fabs(steer_error) < 2.0) {  // 3 degree deadband
    steer_pwm = 0;
    target_drive_velocity = pending_drive_velocity;
    robotState = STATE_DRIVING;
  } else if (steer_pwm < 90) {
    steer_pwm = 90;
    target_drive_velocity = 0.0;
  } else if (steer_pwm > 255.0) {
    steer_pwm = 255.0;
    target_drive_velocity = 0.0;
  }




  if (steer_control * hallDirection > 0.0) {
    digitalWrite(FR_PIN, BLDC_STATE1);
  } else {
    digitalWrite(FR_PIN, BLDC_STATE2);
  }




  analogWrite(SV_PIN, (int)(steer_pwm));












  // if (robotState == STATE_STEERING) {
  //   if (fabs(steer_error) < 3.0) {

  //   } else {
  //       // Keep drive stopped while steering
  //       // analogWrite(PWM_PIN, 0);
  //       // digitalWrite(IN1, LOW);
  //       // digitalWrite(IN2, LOW);
  //       target_drive_velocity = 0.0;
  //   }
  // }
































  float drive_error = target_drive_velocity - current_drive_velocity;
  // float drive_error = target_drive_velocity - current_drive_velocity;
  // float drive_control = drive_kp * drive_error;
  // float drive_pwm = fabs(drive_control);
















  // Calculate Integral & Derivative
  drive_integral += drive_error * dt;
  drive_integral = constrain(drive_integral, -150.0f, 150.0f);
  if (dt == 0) return;
  float drive_derivative = (drive_error - prev_drive_error) / dt;
  prev_drive_error = drive_error;
















  float drive_control_mod = (drive_kp * drive_error);  //(drive_ki * drive_integral); //(drive_kd * drive_derivative);
  drive_control = drive_control + drive_control_mod;
















  if (drive_control < -255) drive_control = -255;  // overcome stiction
  if (drive_control > 255) drive_control = 255;
















  float drive_pwm = fabs(drive_control);
















  analogWrite(PWM_PIN, (int)drive_pwm);

  if (fabs(drive_error) <= 0.1) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
  } else if (drive_control > 0.0) {
    digitalWrite(IN1, DC_STATE1);
    digitalWrite(IN2, DC_STATE2);
  } else {
    digitalWrite(IN1, DC_STATE2);
    digitalWrite(IN2, DC_STATE1);
  }
  // Serial.print(" ");
  // Serial.print(current_steer_angle);
  // Serial.print(" ");
  // Serial.print(steer_control);
  // Serial.print(" ");
  // Serial.println(steer_pwm);

  // Serial.print(target_steer_angle);
  // Serial.print(" ");
  // Serial.print(current_steer_angle);
  // Serial.print(" ");
  // Serial.print(steer_control);
  // Serial.print(" ");
  Serial.println(steer_pwm);
  Serial.print("T_Angle: ");
  Serial.print(target_steer_angle);
  Serial.print(" C_Angle: ");
  Serial.print(current_steer_angle);
  Serial.print(" | T_Vel: ");
  Serial.print(target_drive_velocity);
  Serial.print(" C_Vel: ");
  Serial.println(current_drive_velocity);
  // Serial.println(bldcSteps);
}
















//////////////////////
// // ==== SERIAL ======
//   } else if (id.equals("BR")) {
//     rx = -1.0;
//     ry = 1.0;
//   } else if (id.equals("BL")) {
//     rx = -1.0;
// //////////////////////
















void readSerial() {  // non-blocking serial read logic
  while (Serial.available() > 0) {
    char inChar = (char)Serial.read();

    // If we hit a newline, the command string is complete
    if (inChar == '\n') {
      handleSerial(serialBuffer);
      serialBuffer = "";  // Clear the buffer for the next incoming command
    } else if (inChar != '\r') {
      serialBuffer += inChar;  // Append valid characters
    }
  }
}
































// Command sends to robot is id vx and wz
void handleSerial(String cmd) {
















  // belove we chack corner and initiallize its coordinates
  cmd.trim();
















  if (cmd.length() < 5) return;

















  // Look for spaces to split the command safely
  int firstSpace = cmd.indexOf(' ');
  int secondSpace = cmd.indexOf(' ', firstSpace + 1);

  // Extract variables safely using the spaces
  String id = cmd.substring(0, firstSpace);
  float vx = cmd.substring(firstSpace + 1, secondSpace).toFloat();
  float wz = cmd.substring(secondSpace + 1).toFloat();

  if (!id.equals("DS")) return;
















  // if (id.equals("FR")) {
  //   rx =  HALF_LENGTH; ry = -HALF_WIDTH;
  // } else if (id.equals("FL")) {
  //   rx =  HALF_LENGTH; ry =  HALF_WIDTH;
  // } else if (id.equals("BR")) {
  //   rx = -HALF_LENGTH; ry = -HALF_WIDTH;
  // } else if (id.equals("BL")) {
  //   rx = -HALF_LENGTH; ry =  HALF_WIDTH;
  // } else return;
  float vx_wheel = vx - ry * wz;  //this and one belove are result of velocity euation: V(w)=V(b)+W(b)XR(w)
  float vy_wheel = vy + rx * wz;

  //results are angular velocities of wheels
  target_steer_angle = atan2f(vy_wheel, vx_wheel) * (180.0 / PI);  // calculates the angle of 2D vector and converts into degrees.
  pending_drive_velocity = sqrt(pow(vx_wheel, 2.0) + pow(vy_wheel, 2.0));

  if ((target_steer_angle < -45)) {
    target_steer_angle += 180.0;
    pending_drive_velocity *= -1.0;
  } else if (target_steer_angle > 45) {
    target_steer_angle -= 180.0;
    pending_drive_velocity *= -1.0;
  }

  target_drive_velocity = 0.0;
  robotState = STATE_STEERING;
  // if (fabs(target_drive_velocity) < 0.01) {
  //   target_steer_angle = current_steer_angle;  // wherever it is
  //   steer_integral = 0.0;
  // }
}


//////////////////////
// ==== LOOP =======
//////////////////////

void loop() {
  readSerial();
  //dipSw();
  //Serial.println(dipState, BIN);
  //Serial.println(dipState);
  ///  driveDC(dcState);
  // 100 Hz fixed-frequency control loop
  uint32_t current_time = micros();
  if (current_time - prev_pid_time >= PID_INTERVAL_MICROS) {
    prev_pid_time = current_time;
    updateDriveVelocity();
    feedbackControl();
  }
  //updateBLDC();
}
