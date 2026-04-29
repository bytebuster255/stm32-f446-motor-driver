#include <Arduino.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/int32.h>
#include <geometry_msgs/msg/twist.h> 

// =========================
// DONANIM PİNLERİ
// =========================
#define LED_PIN           LED_BUILTIN

// SOL TARAF MOTORLARI 
// Motor 1 
#define ENCODER1_PIN      D5
#define DIR1_PIN          D6
#define PWM1_PIN          D7

// Motor 3 
#define ENCODER3_PIN      D8
#define DIR3_PIN          D11
#define PWM3_PIN          D12

// SAĞ TARAF MOTORLARI
// Motor 2 
#define ENCODER2_PIN      D2
#define DIR2_PIN          D4
#define PWM2_PIN          D3

// Motor 4 
#define ENCODER4_PIN      A5
#define DIR4_PIN          A4
#define PWM4_PIN          A3

// =========================
// MICRO-ROS AYARLARI
// =========================
#define SERIAL_BAUDRATE   115200
#define TIMER_TIMEOUT_MS  100
#define EXECUTOR_SPIN_NS  RCL_MS_TO_NS(50)

#define RCCHECK(fn)    { rcl_ret_t rc = (fn); if (rc != RCL_RET_OK) { error_loop(); } }
#define RCSOFTCHECK(fn){ rcl_ret_t rc = (fn); (void)rc; }

rcl_publisher_t publisher_enc1;
rcl_publisher_t publisher_enc2;
rcl_publisher_t publisher_enc3;
rcl_publisher_t publisher_enc4;

rcl_subscription_t subscriber_cmd_vel; 

std_msgs__msg__Int32 msg_enc1;
std_msgs__msg__Int32 msg_enc2;
std_msgs__msg__Int32 msg_enc3;
std_msgs__msg__Int32 msg_enc4;
geometry_msgs__msg__Twist msg_twist; 

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

volatile long encoderCount1 = 0;
volatile long encoderCount2 = 0;
volatile long encoderCount3 = 0;
volatile long encoderCount4 = 0;

void error_loop() {
  pinMode(LED_PIN, OUTPUT);
  analogWrite(PWM1_PIN, 0);
  analogWrite(PWM2_PIN, 0);
  analogWrite(PWM3_PIN, 0);
  analogWrite(PWM4_PIN, 0);
  while (1) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    delay(100);
  }
}


void encoder1ISR() {
  if (digitalRead(DIR1_PIN) == LOW) encoderCount1++;
  else                              encoderCount1--;
}

void encoder2ISR() {
  if (digitalRead(DIR2_PIN) == HIGH) encoderCount2++;
  else                               encoderCount2--;
}

void encoder3ISR() {
  if (digitalRead(DIR3_PIN) == LOW) encoderCount3++;
  else                              encoderCount3--;
}

void encoder4ISR() {
  if (digitalRead(DIR4_PIN) == HIGH) encoderCount4++;
  else                               encoderCount4--;
}


void set_motor1_speed(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed == 0) { analogWrite(PWM1_PIN, 0); return; }
  
  if (speed > 0) digitalWrite(DIR1_PIN, LOW);
  else           digitalWrite(DIR1_PIN, HIGH);
  
  analogWrite(PWM1_PIN, abs(speed));
}

void set_motor2_speed(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed == 0) { analogWrite(PWM2_PIN, 0); return; }
  
  if (speed > 0) digitalWrite(DIR2_PIN, HIGH); 
  else           digitalWrite(DIR2_PIN, LOW); 
  
  analogWrite(PWM2_PIN, abs(speed));
}

void set_motor3_speed(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed == 0) { analogWrite(PWM3_PIN, 0); return; }
  
  if (speed > 0) digitalWrite(DIR3_PIN, LOW);
  else           digitalWrite(DIR3_PIN, HIGH);
  
  analogWrite(PWM3_PIN, abs(speed));
}

void set_motor4_speed(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed == 0) { analogWrite(PWM4_PIN, 0); return; }
  
  if (speed > 0) digitalWrite(DIR4_PIN, HIGH); 
  else           digitalWrite(DIR4_PIN, LOW); 
  
  analogWrite(PWM4_PIN, abs(speed));
}

// ========================================
// ROS 2 CALLBACKLERİ (TANK DÖNÜŞÜ KİNEMATİĞİ)
// ========================================

void subscription_callback_cmd_vel(const void * msgin) {
  const geometry_msgs__msg__Twist * msg = (const geometry_msgs__msg__Twist *)msgin;
  
  float linear_x = msg->linear.x;   
  float angular_z = msg->angular.z; 

  float linear_scale = 255.0; 
  float angular_scale = 150.0; 

  int left_speed  = (int)((linear_x * linear_scale) - (angular_z * angular_scale));
  int right_speed = (int)((linear_x * linear_scale) + (angular_z * angular_scale));

  set_motor1_speed(left_speed);
  set_motor3_speed(left_speed);
  
  set_motor2_speed(right_speed);
  set_motor4_speed(right_speed);
}

void timer_callback(rcl_timer_t * timer_ptr, int64_t last_call_time) {
  (void)last_call_time;
  if (timer_ptr == NULL) return;

  noInterrupts();
  long enc1 = encoderCount1;
  long enc2 = encoderCount2;
  long enc3 = encoderCount3;
  long enc4 = encoderCount4;
  interrupts();

  msg_enc1.data = enc1;
  msg_enc2.data = enc2;
  msg_enc3.data = enc3;
  msg_enc4.data = enc4;

  RCSOFTCHECK(rcl_publish(&publisher_enc1, &msg_enc1, NULL));
  RCSOFTCHECK(rcl_publish(&publisher_enc2, &msg_enc2, NULL));
  RCSOFTCHECK(rcl_publish(&publisher_enc3, &msg_enc3, NULL));
  RCSOFTCHECK(rcl_publish(&publisher_enc4, &msg_enc4, NULL));
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  
  pinMode(PWM1_PIN, OUTPUT); pinMode(DIR1_PIN, OUTPUT); pinMode(ENCODER1_PIN, INPUT_PULLUP);
  pinMode(PWM2_PIN, OUTPUT); pinMode(DIR2_PIN, OUTPUT); pinMode(ENCODER2_PIN, INPUT_PULLUP);
  pinMode(PWM3_PIN, OUTPUT); pinMode(DIR3_PIN, OUTPUT); pinMode(ENCODER3_PIN, INPUT_PULLUP);
  pinMode(PWM4_PIN, OUTPUT); pinMode(DIR4_PIN, OUTPUT); pinMode(ENCODER4_PIN, INPUT_PULLUP);

  analogWriteFrequency(5000);
  analogWrite(PWM1_PIN, 0); analogWrite(PWM2_PIN, 0);
  analogWrite(PWM3_PIN, 0); analogWrite(PWM4_PIN, 0);

  attachInterrupt(digitalPinToInterrupt(ENCODER1_PIN), encoder1ISR, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCODER2_PIN), encoder2ISR, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCODER3_PIN), encoder3ISR, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCODER4_PIN), encoder4ISR, RISING);

  Serial.begin(SERIAL_BAUDRATE);
  delay(2000);

  set_microros_serial_transports(Serial);
  delay(200);

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "stm32_skid_steer_node", "", &support));

  RCCHECK(rclc_publisher_init_default(&publisher_enc1, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "encoder_ticks_1"));
  RCCHECK(rclc_publisher_init_default(&publisher_enc2, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "encoder_ticks_2"));
  RCCHECK(rclc_publisher_init_default(&publisher_enc3, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "encoder_ticks_3"));
  RCCHECK(rclc_publisher_init_default(&publisher_enc4, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "encoder_ticks_4"));
  
  RCCHECK(rclc_subscription_init_default(
    &subscriber_cmd_vel, 
    &node, 
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), 
    "cmd_vel"
  ));
  
  RCCHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(TIMER_TIMEOUT_MS), timer_callback));

  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));
  
  RCCHECK(rclc_executor_add_subscription(
    &executor, 
    &subscriber_cmd_vel, 
    &msg_twist, 
    &subscription_callback_cmd_vel, 
    ON_NEW_DATA
  ));
}

void loop() {
  RCSOFTCHECK(rclc_executor_spin_some(&executor, EXECUTOR_SPIN_NS));
  delay(5);
}
