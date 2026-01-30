#include<Wire.h>

// ==================== 硬件引脚定义 ====================
// 仨超声波雷达引脚
const int trigPin_front = 10;
const int echoPin_front = 11;//前

const int trigPin_left = 12;
const int echoPin_left = 13;//左

const int trigPin_right = 2;
const int echoPin_right = 3;//右

// 定义L9110s电机驱动引脚（6、7、8、9 支持PWM）
const int motorLeftA = 6;              
const int motorLeftB = 7;
const int motorRightA = 8;
const int motorRightB = 9;

// MPU6050 IIC地址
#define MPU6050_ADDR 0x68
// MPU6050 加速度寄存器地址
#define ACCEL_XOUT_H 0x3B

// ==================== 全局变量 ====================
float distLeft = 0.0, distRight = 0.0, distFront = 0.0;  // 雷达距离
float ax = 0.0, ay = 0.0, az = 0.0;    // 三轴加速度（单位：g）
String obstacleCmd = "STOP";           // 避障指令
const float SAFE_DIST = 30.0;          // 安全距离（cm）
const uint8_t GYRO_XOUT_H = 0x43;      // 陀螺仪数据寄存器起始地址
const float GYRO_SENSITIVITY = 131.0;  // 陀螺仪量程灵敏度系数（默认 ±250 °/s）
const float ACCEL_SENSITIVITY = 16384.0; // 定义正确的加速度灵敏度

const int wallThreshold = 15;          // 贴墙距离(cm)
const int obstacleThreshold = 20;      // 前方避障距离(cm)
int carSpeed = 150;                    // PWM调速值(0-255)，可根据需求修改

double averX=0,averY=0,averZ=0;//校准调试变量
double i=0;
// ==================== 自定义函数 陀螺仪读数 ====================
void mpu6050_write(uint8_t reg, uint8_t data) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission();
}

uint8_t mpu6050_read(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) { 
    return 0; 
  }
  Wire.requestFrom(MPU6050_ADDR, len);
  uint8_t i = 0;
  while (Wire.available() && i < len) {
    buf[i++] = Wire.read();
  }
  return i;
}

// =============== 初始化函数 ================
void setup() {
  Serial.begin(115200);
  while (!Serial);

  // 初始化雷达引脚  
  pinMode(trigPin_front, OUTPUT);
  pinMode(echoPin_front, INPUT);
  pinMode(trigPin_left, OUTPUT);
  pinMode(echoPin_left, INPUT);
  pinMode(trigPin_right, OUTPUT);
  pinMode(echoPin_right, INPUT);

  // 初始化电机引脚
  pinMode(motorLeftA, OUTPUT);
  pinMode(motorLeftB, OUTPUT);
  pinMode(motorRightA, OUTPUT);
  pinMode(motorRightB, OUTPUT);

  // I2C 总线初始化
  Wire.begin();

  // MPU6050 初始化
  mpu6050_write(0x6B, 0x00); // 唤醒 MPU6050
  mpu6050_write(0x1B, 0x00); // 配置陀螺仪量程

  Serial.println("传感器初始化成功！");
  delay(100);
}

// ==================== 超声波测距函数 ====================
float get_dis(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, 20000);  
  float distance = duration * 0.034 / 2;

  if (distance < 2 || distance > 450) {
    return 0.0;
  }
  return distance;
}

// ==================== 读取 MPU6050 加速度 ====================
void readMPU6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(ACCEL_XOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDR, 6, true);

  int16_t axRaw = Wire.read() << 8 | Wire.read();
  int16_t ayRaw = Wire.read() << 8 | Wire.read();
  int16_t azRaw = Wire.read() << 8 | Wire.read();

  ax = (float)axRaw / ACCEL_SENSITIVITY;
  ay = (float)ayRaw / ACCEL_SENSITIVITY;
  az = (float)azRaw / ACCEL_SENSITIVITY;
}

// ==================== 小车运动逻辑 ====================
void moveForward() {
  analogWrite(motorLeftA, 235);
  analogWrite(motorLeftB, 0);
  analogWrite(motorRightA, carSpeed-35);
  analogWrite(motorRightB, 0);
}

void moveBack(){
  analogWrite(motorLeftA,carSpeed);
  analogWrite(motorLeftB,0);
  analogWrite(motorRightA,carSpeed);
  analogWrite(motorRightB,0);
}

void turnLeft() {
  analogWrite(motorLeftA, 0);         // 左电机停止
  analogWrite(motorLeftB, 0);  // 左电机反转
  analogWrite(motorRightA, carSpeed); // 右电机正转
  analogWrite(motorRightB, 0);
  delay(100); // 左转时间，可调整
}


void turnRight() {
  analogWrite(motorLeftA, carSpeed);  // 左电机正转
  analogWrite(motorLeftB, 0);
  analogWrite(motorRightA, 0);        // 右电机停止
  analogWrite(motorRightB, 0); // 右电机反转
  delay(100); // 右转时间，可调整
}

void stopCar() {
  analogWrite(motorLeftA, 0);
  analogWrite(motorLeftB, 0);
  analogWrite(motorRightA, 0);
  analogWrite(motorRightB, 0);
}

// ==================== 避障决策函数==================== 

// ==================== 执行运动指令 ====================

// ===================== 循环函数 ====================
void loop() {


  // 读取三雷达数据
  float dist_front = get_dis(trigPin_front, echoPin_front);
  float dist_left = get_dis(trigPin_left, echoPin_left);
  float dist_right = get_dis(trigPin_right, echoPin_right);


  //避障决策
   if(dist_front<5){
  moveBack();
  delay(500);
  }
  if (dist_front < obstacleThreshold) {
    stopCar();
    delay(100);
    if (dist_left > dist_right) {
      turnLeft();
    } else {
      turnRight();
    }
  } 
  else {
    moveForward();
  }


  //读取陀螺仪数据 
  uint8_t buf[6];
  int16_t gyro_x, gyro_y, gyro_z;
  float gyro_x_dps, gyro_y_dps, gyro_z_dps;

  if (mpu6050_read(GYRO_XOUT_H, buf, 6) != 6) {
    Serial.println("读取陀螺仪数据失败！");
    delay(1000);
    return;
  }

  gyro_x = (int16_t)(buf[0] << 8 | buf[1]);
  gyro_y = (int16_t)(buf[2] << 8 | buf[3]);
  gyro_z = (int16_t)(buf[4] << 8 | buf[5]);

  gyro_x_dps = gyro_x / GYRO_SENSITIVITY;
  gyro_y_dps = gyro_y / GYRO_SENSITIVITY;
  gyro_z_dps = gyro_z / GYRO_SENSITIVITY;

  // 读取 MPU6050 加速度数据
  readMPU6050();

  //输出数据
  Serial.print(dist_front);
  Serial.print(",");
  Serial.print(dist_left);
  Serial.print(",");
  Serial.print(dist_right);
  Serial.print(",");
  Serial.print(ax, 3);
  Serial.print(",");
  Serial.print(ay, 3);
  Serial.print(",");
  Serial.print(az, 3);
  Serial.print(",");
  Serial.print(gyro_x_dps, 2);
  Serial.print(",");
  Serial.print(gyro_y_dps, 2);
  Serial.print(",");
  Serial.print(gyro_z_dps, 2);
  Serial.print(",");
  Serial.println(obstacleCmd);
/*  i++;
  averX+=ax;
  averY+=ay;
  averZ+=az;
  Serial.print(averX/i,4);
  Serial.print(",");
  Serial.print(averY/i,4);
  Serial.print(",");
  Serial.println(averZ/i,4);
*/
  delay(50);
}