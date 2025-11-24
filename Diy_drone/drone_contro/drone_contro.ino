#include <espnow_ROBOT.h>

ESPNOW_ROBOT ROBOT;


typedef struct __attribute__((packed)) {
  uint8_t Header[2];

  union {
    uint8_t moveBtnByte;
    struct {
      uint8_t move1 : 1;
      uint8_t move2 : 1;
      uint8_t move3 : 1;
      uint8_t move4 : 1;
      uint8_t res1 : 2;
      uint8_t set1 : 1;
      uint8_t set2 : 1;
    } moveBtnBit;
  };

  union {
    uint8_t attackBtnByte;
    struct {
      uint8_t attack1 : 1;
      uint8_t attack2 : 1;
      uint8_t attack3 : 1;
      uint8_t attack4 : 1;
      uint8_t res1 : 4;
    } attackBtnBit;
  };

  int8_t stickValue[4];  //joyL_X,joyL_Y ,joyR_X,joyR_Y

  float P_Pitch;
  float P_Roll;

} ControllerData;

ControllerData data;

#include <MPU6050_E12.h>

#define I2C_SCL_Pin 10
#define I2C_SDA_Pin 11
#define freq_MPU6050 100

MPU6050 _MPU6050(I2C_SDA_Pin, I2C_SCL_Pin, freq_MPU6050);

long Part_Time = 0;

float PID_pitch;
float pid_kp_pitch = 2.5;  //The kp, ki, and kp values vary from drone to drone! Do your own testing
float pid_ki_pitch = 0.01;
float pid_kd_pitch = 1.5;
float pid_i_pitch = 0;
float pitch_setpoint = 0;
float pitch_error;
float pitch_prev_error = 0;

float PID_roll;
float pid_kp_roll = 2.5;
float pid_ki_roll = 0.01;
float pid_kd_roll = 1.5;
float pid_i_roll = 0;
float roll_setpoint = 0;
float roll_error;
float roll_prev_error = 0;

float PID_yaw;
float pid_kp_yaw = 2.0;
float pid_ki_yaw = 0.01;
float pid_kd_yaw = 0.5;
float pid_i_yaw = 0;
float yaw_setpoint = 0;
float yaw_error;
float yaw_prev_error = 0;

int throttle = 0;

int esc1 = 0;
int esc2 = 0;
int esc3 = 0;
int esc4 = 0;

#define LF 0
#define RF 1
#define RB 2
#define LB 3

#define LF_pin 4
#define RF_pin 5
#define RB_pin 6
#define LB_pin 3

/* 
                ↑ Forward (Pitch +)
                |
     (esc1)     ^      (esc2)
   Left Front   |    Right Front
      CCW       x       CW
                |
(Roll +)   <-y- -        (Roll -)        yaw + = CW
                                         yaw - = CCW
     (esc4)            (esc3) 
   Left  back        Right back
      CW                CCW
                |
                ↓ Backward (Pitch -)
*/
void OnDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) {
  memcpy(&data, incomingData, sizeof(data));

  // Serial.print("LX: ");
  // Serial.print(data.stickValue[0]);
  // Serial.print(" | LY: ");
  // Serial.print(data.stickValue[1]);
  // Serial.print(" | RX: ");
  // Serial.print((data.stickValue[2]+127));
  // Serial.print(" | RY: ");
  // Serial.print(data.stickValue[3]);
  // Serial.print(" ||| ");
  // Serial.print(data.moveBtnBit.move1);
  // Serial.print(" | ");
  // Serial.print(data.moveBtnBit.move2);
  // Serial.print(" | ");
  // Serial.print(data.moveBtnBit.move3);
  // Serial.print(" | ");
  // Serial.print(data.moveBtnBit.move4);
  // Serial.print(" | ");
  // Serial.print(data.moveBtnBit.set1);
  // Serial.print(" | ");
  // Serial.print(data.moveBtnBit.set2);
  // Serial.print(" | ");

  // Serial.print(data.attackBtnBit.attack1);
  // Serial.print(" | ");
  // Serial.print(data.attackBtnBit.attack2);
  // Serial.print(" | ");
  // Serial.print(data.attackBtnBit.attack3);
  // Serial.print(" | ");
  // Serial.println(data.attackBtnBit.attack4);
}

void setup() {
  pinMode(9 ,OUTPUT);
  
  ROBOT.Setup_receive_ESPNOW();

  _MPU6050.MPU_init();
  _MPU6050.gyro_calib();

  _MPU6050.dir_Deg = 0.003;

  ledcSetup(LF, 8000, 8);
  ledcSetup(RF, 8000, 8);
  ledcSetup(RB, 8000, 8);
  ledcSetup(LB, 8000, 8);

  ledcAttachPin(LF_pin, LF);
  ledcAttachPin(RF_pin, RF);
  ledcAttachPin(RB_pin, RB);
  ledcAttachPin(LB_pin, LB);

  Serial.begin(115200);

  // Register callback function
  esp_now_register_recv_cb(OnDataRecv);

}

void loop() {
  if ((millis() - Part_Time) > 10) {
    Part_Time = millis();
    _MPU6050.Degree();

    if (data.attackBtnBit.attack1 == 1) {
      _MPU6050.Reset();
    }

    Serial.print(_MPU6050.Angular.Deg_x);
    Serial.print(" , ");
    Serial.print(_MPU6050.Angular.Deg_y);
    Serial.print(" , ");
    Serial.print(_MPU6050.Angular.Deg_z);

    if (data.attackBtnBit.attack3 == 1) {
      // throttle = data.stickValue[2] + 127;
      throttle = (uint8_t)(data.stickValue[0]) * 2;
      // pid_kp_yaw = data.P_Pitch;
      // pid_kp_pitch = data.P_Pitch;
      // pid_kp_roll = data.P_Roll;

      PID();

      esc1 = throttle - PID_pitch - PID_roll - PID_yaw;
      esc2 = throttle - PID_pitch + PID_roll + PID_yaw;
      esc3 = throttle + PID_pitch + PID_roll - PID_yaw;
      esc4 = throttle + PID_pitch - PID_roll + PID_yaw;


      // esc2 = throttle - PID_pitch + PID_roll + PID_yaw;  // Front Right (CW)
      // esc3 = throttle + PID_pitch + PID_roll - PID_yaw;  // Rear Right (CCW)
      // esc4 = throttle + PID_pitch - PID_roll + PID_yaw;  // Rear Left (CW)
      // esc1 = throttle - PID_pitch - PID_roll - PID_yaw;  // Front Left (CCW)

      if (esc1 < 0) esc1 = 0;  //Set limits
      else if (esc1 > 250) esc1 = 250;
      if (esc2 < 0) esc2 = 0;
      else if (esc2 > 250) esc2 = 250;
      if (esc3 < 0) esc3 = 0;
      else if (esc3 > 250) esc3 = 250;
      if (esc4 < 0) esc4 = 0;
      else if (esc4 > 250) esc4 = 250;

      ledcWrite(LF, esc1);
      ledcWrite(RF, esc2);
      ledcWrite(RB, esc3);
      ledcWrite(LB, esc4);

      // ledcWrite(LF, 50);
      // ledcWrite(RF, 50);
      // ledcWrite(RB, 50);
      // ledcWrite(LB, 50);
    } else {
      ledcWrite(LF, 0);
      ledcWrite(RF, 0);
      ledcWrite(RB, 0);
      ledcWrite(LB, 0);

      pitch_error = 0;
      pitch_prev_error = 0;
      pid_ki_pitch = 0;
      PID_pitch = 0;

      roll_error = 0;
      roll_prev_error = 0;
      pid_ki_roll = 0;
      PID_roll = 0;

      yaw_error = 0;
      yaw_prev_error = 0;
      pid_ki_yaw = 0;
      PID_yaw = 0;

      esc1 = 0;
      esc2 = 0;
      esc3 = 0;
      esc4 = 0;
    }

    // Serial.print(" | esc1 = ");
    // Serial.print(esc1);
    // Serial.print("| esc2 = ");
    // Serial.print(esc2);
    // Serial.print("| esc3 = ");
    // Serial.print(esc3);
    // Serial.print("| esc4 = ");
    // Serial.print(esc4);

    // Serial.print(throttle);
    Serial.println("");
  }
}

void PID() {
  pitch_error = pitch_setpoint - _MPU6050.Angular.Deg_x;
  pid_i_pitch += pid_ki_pitch * pitch_error;
  PID_pitch = (pid_kp_pitch * pitch_error) + pid_i_pitch + (pid_kd_pitch * (pitch_error - pitch_prev_error));
  pitch_prev_error = pitch_error;
  if (PID_pitch < -120) PID_pitch = -120;
  else if (PID_pitch > 120) PID_pitch = 120;

  roll_error = roll_setpoint - _MPU6050.Angular.Deg_y;
  pid_i_roll += pid_ki_roll * roll_error;
  PID_roll = (pid_kp_roll * roll_error) + pid_i_roll + (pid_kd_roll * (roll_error - roll_prev_error));
  roll_prev_error = roll_error;
  if (PID_roll < -120) PID_roll = -120;
  else if (PID_roll > 120) PID_roll = 120;

  yaw_error = yaw_setpoint - _MPU6050.Angular.Deg_z;
  pid_i_yaw += pid_ki_yaw * yaw_error;
  PID_yaw = (pid_kp_yaw * yaw_error) + pid_i_yaw + (pid_kd_yaw * (yaw_error - yaw_prev_error));
  yaw_prev_error = yaw_error;
  if (PID_yaw < -120) PID_yaw = -120;
  else if (PID_yaw > 120) PID_yaw = 120;
}
