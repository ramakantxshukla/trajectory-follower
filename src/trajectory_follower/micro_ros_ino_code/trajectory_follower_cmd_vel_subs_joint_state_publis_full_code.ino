#include <micro_ros_arduino.h>
#include <rmw_microros/rmw_microros.h>
#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/init_options.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <sensor_msgs/msg/joint_state.h>
#include <PID_v1.h>
#include <math.h>

// ==================== L298N H-Bridge Connection PINs (ESP32) ====================
#define L298N_enA 25  // PWM - Right Motor
#define L298N_enB 26  // PWM - Left Motor
#define L298N_in1 27  // Dir Motor A (Right)
#define L298N_in2 21  // Dir Motor A (Right)
#define L298N_in3 18  // Dir Motor B (Left)
#define L298N_in4 19  // Dir Motor B (Left)

// ==================== Wheel Encoders Connection PINs (ESP32) ====================
#define right_encoder_phaseA 33  // Interrupt capable
#define right_encoder_phaseB 32
#define left_encoder_phaseA 35   // Input only
#define left_encoder_phaseB 34   // Input only

// ==================== Robot Parameters ====================
#define WHEEL_RADIUS 0.022        // meters
#define WHEEL_SEPARATION 0.15     // meters
#define ENCODER_TICKS_PER_REV 900.0

// ==================== Timing & Safety Watchdog ====================
unsigned long last_encoder_millis = 0;
const unsigned long encoder_interval = 50;  // 100 ms (10 Hz)

bool cmd_vel_active = false;
unsigned long last_cmd_vel_millis = 0;
const unsigned long cmd_vel_timeout = 500;   // Auto-stop if no /cmd_vel for 500 ms

// ==================== Encoder & Joint State Variables ====================
volatile long right_encoder_counter = 0;
volatile long left_encoder_counter = 0;

double right_wheel_pos = 0.0;  // Accumulated angle (rad)
double left_wheel_pos = 0.0;   // Accumulated angle (rad)

// Signed targets written by /cmd_vel callback
double right_target_vel = 0.0;
double left_target_vel  = 0.0;
int last_right_dir = 0;  // -1 = rev, 0 = stopped, 1 = fwd
int last_left_dir  = 0;

// ==================== PID Variables ====================
double right_wheel_cmd_vel = 0.0;   // Desired magnitude (rad/s)
double left_wheel_cmd_vel = 0.0;    // Desired magnitude (rad/s)
double right_wheel_meas_vel = 0.0;  // Measured magnitude (rad/s)
double left_wheel_meas_vel = 0.0;   // Measured magnitude (rad/s)
double right_wheel_cmd = 0.0;       // PWM output (0-255)
double left_wheel_cmd = 0.0;        // PWM output (0-255)

double Kp_r = 4.0, Ki_r = 6.0, Kd_r = 0.0;
double Kp_l = 4.0, Ki_l = 6.0, Kd_l = 0.0;

PID rightMotor(&right_wheel_meas_vel, &right_wheel_cmd, &right_wheel_cmd_vel, Kp_r, Ki_r, Kd_r, DIRECT);
PID leftMotor(&left_wheel_meas_vel, &left_wheel_cmd, &left_wheel_cmd_vel, Kp_l, Ki_l, Kd_l, DIRECT);

// ==================== ROS 2 Variables ====================
rcl_subscription_t cmd_vel_subscriber;
rcl_publisher_t joint_state_publisher;
rcl_node_t node;
rclc_support_t support;
rcl_allocator_t allocator;
rclc_executor_t executor;

geometry_msgs__msg__Twist cmd_vel_msg;
sensor_msgs__msg__JointState joint_state_msg;

char frame_id_str[] = "base_link";
char right_joint_name[] = "wheel_right_joint";
char left_joint_name[]  = "wheel_left_joint";
rosidl_runtime_c__String joint_names[2];
double joint_positions[2]  = {0.0, 0.0};
double joint_velocities[2] = {0.0, 0.0};

// ==================== Motor Stop Helpers ====================
void stopRightMotor() {
  rightMotor.SetMode(MANUAL);
  right_wheel_cmd = 0.0;
  right_wheel_cmd_vel = 0.0;
  last_right_dir = 0;
  digitalWrite(L298N_in1, LOW);
  digitalWrite(L298N_in2, LOW);
  ledcWrite(L298N_enA, 0);
}

void stopLeftMotor() {
  leftMotor.SetMode(MANUAL);
  left_wheel_cmd = 0.0;
  left_wheel_cmd_vel = 0.0;
  last_left_dir = 0;
  digitalWrite(L298N_in3, LOW);
  digitalWrite(L298N_in4, LOW);
  ledcWrite(L298N_enB, 0);
}

// ==================== Error Handling ====================
#define LED_PIN 2

#define RCCHECK(fn) { \
  rcl_ret_t rc = fn; \
  if (rc != RCL_RET_OK) { \
    error_loop(); \
  } \
}

#define RCSOFTCHECK(fn) { \
  rcl_ret_t rc = fn; \
  (void)rc; \
}

void error_loop() {
  stopRightMotor();
  stopLeftMotor();
  while (1) {
    digitalWrite(LED_PIN, HIGH);
    delay(100);
    digitalWrite(LED_PIN, LOW);
    delay(100);
  }
}

// ==================== /cmd_vel Subscription Callback ====================
void cmd_vel_callback(const void *msgin) {
  const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;

  double linear_x  = msg->linear.x;   // m/s
  double angular_z = msg->angular.z;  // rad/s

  // Ignore NaN / Inf packets
  if (isnan(linear_x) || isinf(linear_x) || isnan(angular_z) || isinf(angular_z)) {
    return;
  }

  right_target_vel = (linear_x + (angular_z * WHEEL_SEPARATION * 0.5)) / WHEEL_RADIUS;
  left_target_vel  = (linear_x - (angular_z * WHEEL_SEPARATION * 0.5)) / WHEEL_RADIUS;

  cmd_vel_active = true;
  last_cmd_vel_millis = millis();
}

// ==================== Encoder ISRs ====================
void IRAM_ATTR rightEncoderCallback() {
  if (digitalRead(right_encoder_phaseB) == HIGH) {
    right_encoder_counter++;
  } else {
    right_encoder_counter--;
  }
}

void IRAM_ATTR leftEncoderCallback() {
  if (digitalRead(left_encoder_phaseB) == HIGH) {
    left_encoder_counter--;
  } else {
    left_encoder_counter++;
  }
}

// ==================== Setup ====================
void setup() {
  // Immediately force all motor pins OFF before Wi-Fi starts
  pinMode(L298N_in1, OUTPUT);
  pinMode(L298N_in2, OUTPUT);
  pinMode(L298N_in3, OUTPUT);
  pinMode(L298N_in4, OUTPUT);
  pinMode(LED_PIN, OUTPUT);

  digitalWrite(L298N_in1, LOW);
  digitalWrite(L298N_in2, LOW);
  digitalWrite(L298N_in3, LOW);
  digitalWrite(L298N_in4, LOW);

  ledcAttach(L298N_enA, 5000, 8);
  ledcAttach(L298N_enB, 5000, 8);
  ledcWrite(L298N_enA, 0);
  ledcWrite(L298N_enB, 0);

  // Encoders
  pinMode(right_encoder_phaseA, INPUT);
  pinMode(right_encoder_phaseB, INPUT);
  pinMode(left_encoder_phaseA, INPUT);
  pinMode(left_encoder_phaseB, INPUT);
  attachInterrupt(digitalPinToInterrupt(right_encoder_phaseA), rightEncoderCallback, RISING);
  attachInterrupt(digitalPinToInterrupt(left_encoder_phaseA), leftEncoderCallback, RISING);

  // PID setup (starts in MANUAL / disabled)
  rightMotor.SetSampleTime(50);
  leftMotor.SetSampleTime(50);
  rightMotor.SetOutputLimits(0, 255);
  leftMotor.SetOutputLimits(0, 255);
  stopRightMotor();
  stopLeftMotor();

  // ==================== Micro-ROS Setup ====================
  Serial.begin(115200);
  delay(1000);

  Serial.println("Connecting to WiFi...");
  set_microros_wifi_transports(
    "resp",
    "000000011",
    "10.69.177.25",
    8888
  );

  delay(2000);
  Serial.println("Connecting to micro-ROS agent...");

  allocator = rcl_get_default_allocator();

  rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
  RCCHECK(rcl_init_options_init(&init_options, allocator));
  RCCHECK(rcl_init_options_set_domain_id(&init_options, 25));

  RCCHECK(
    rclc_support_init_with_options(
      &support,
      0,
      NULL,
      &init_options,
      &allocator
    )
  );
  RCCHECK(rcl_init_options_fini(&init_options));

  rmw_uros_sync_session(1000);
  Serial.println("micro-ROS agent connected!");

  RCCHECK(rclc_node_init_default(&node, "motor_controller", "", &support));

  rmw_qos_profile_t best_effort_qos = rmw_qos_profile_default;
  best_effort_qos.reliability = RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
  best_effort_qos.history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
  best_effort_qos.depth = 1;

  RCCHECK(
    rclc_subscription_init(
      &cmd_vel_subscriber,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
      "/cmd_vel",
      &best_effort_qos
    )
  );

  RCCHECK(
    rclc_publisher_init(
      &joint_state_publisher,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
      "/joint_states",
      &best_effort_qos
    )
  );

  memset(&cmd_vel_msg, 0, sizeof(cmd_vel_msg));
  memset(&joint_state_msg, 0, sizeof(joint_state_msg));

  joint_state_msg.header.frame_id.data = frame_id_str;
  joint_state_msg.header.frame_id.size = strlen(frame_id_str);
  joint_state_msg.header.frame_id.capacity = strlen(frame_id_str);

  joint_names[0].data = right_joint_name;
  joint_names[0].size = strlen(right_joint_name);
  joint_names[0].capacity = sizeof(right_joint_name);

  joint_names[1].data = left_joint_name;
  joint_names[1].size = strlen(left_joint_name);
  joint_names[1].capacity = sizeof(left_joint_name);

  joint_state_msg.name.data = joint_names;
  joint_state_msg.name.size = 2;
  joint_state_msg.name.capacity = 2;

  joint_state_msg.position.data = joint_positions;
  joint_state_msg.position.size = 2;
  joint_state_msg.position.capacity = 2;

  joint_state_msg.velocity.data = joint_velocities;
  joint_state_msg.velocity.size = 2;
  joint_state_msg.velocity.capacity = 2;

  joint_state_msg.effort.data = NULL;
  joint_state_msg.effort.size = 0;
  joint_state_msg.effort.capacity = 0;

  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(
    rclc_executor_add_subscription(
      &executor,
      &cmd_vel_subscriber,
      &cmd_vel_msg,
      &cmd_vel_callback,
      ON_NEW_DATA
    )
  );

  last_encoder_millis = millis();
  Serial.println("Ready: Motors disabled until /cmd_vel arrives.");
}

// ==================== Loop ====================
void loop() {
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)));

  unsigned long current_millis = millis();
  if (current_millis - last_encoder_millis >= encoder_interval) {
    double dt = (current_millis - last_encoder_millis) / 1000.0;
    last_encoder_millis = current_millis;

    // Atomically copy and reset encoder ticks
    noInterrupts();
    long r_ticks = right_encoder_counter;
    long l_ticks = left_encoder_counter;
    right_encoder_counter = 0;
    left_encoder_counter = 0;
    interrupts();

    double r_delta_rad = ((double)r_ticks / ENCODER_TICKS_PER_REV) * (2.0 * PI);
    double l_delta_rad = ((double)l_ticks / ENCODER_TICKS_PER_REV) * (2.0 * PI);

    right_wheel_pos += r_delta_rad;
    left_wheel_pos  += l_delta_rad;

    double right_vel = r_delta_rad / dt;
    double left_vel  = l_delta_rad / dt;

    right_wheel_meas_vel = fabs(right_vel);
    left_wheel_meas_vel  = fabs(left_vel);

    // Watchdog: stop motors if /cmd_vel stopped publishing
    if (!cmd_vel_active || (current_millis - last_cmd_vel_millis > cmd_vel_timeout)) {
      cmd_vel_active = false;
      right_target_vel = 0.0;
      left_target_vel  = 0.0;
    }

    // ---- Right Motor Control ----
    if (fabs(right_target_vel) < 0.01) {
      stopRightMotor();
    } else {
      int dir = (right_target_vel > 0.0) ? 1 : -1;
      if (dir != last_right_dir) {
        rightMotor.SetMode(MANUAL);
        right_wheel_cmd = 0.0;
        digitalWrite(L298N_in1, (dir > 0) ? HIGH : LOW);
        digitalWrite(L298N_in2, (dir > 0) ? LOW : HIGH);
        last_right_dir = dir;
      }
      right_wheel_cmd_vel = fabs(right_target_vel);
      rightMotor.SetMode(AUTOMATIC);
      rightMotor.Compute();
      ledcWrite(L298N_enA, (int)right_wheel_cmd);
    }

    // ---- Left Motor Control ----
    if (fabs(left_target_vel) < 0.01) {
      stopLeftMotor();
    } else {
      int dir = (left_target_vel > 0.0) ? 1 : -1;
      if (dir != last_left_dir) {
        leftMotor.SetMode(MANUAL);
        left_wheel_cmd = 0.0;
        digitalWrite(L298N_in3, (dir > 0) ? HIGH : LOW);
        digitalWrite(L298N_in4, (dir > 0) ? LOW : HIGH);
        last_left_dir = dir;
      }
      left_wheel_cmd_vel = fabs(left_target_vel);
      leftMotor.SetMode(AUTOMATIC);
      leftMotor.Compute();
      ledcWrite(L298N_enB, (int)left_wheel_cmd);
    }

    // Stamp with synced ROS time
    if (rmw_uros_epoch_synchronized()) {
      int64_t time_ns = rmw_uros_epoch_nanos();
      joint_state_msg.header.stamp.sec = (int32_t)(time_ns / 1000000000LL);
      joint_state_msg.header.stamp.nanosec = (uint32_t)(time_ns % 1000000000LL);
    } else {
      joint_state_msg.header.stamp.sec = current_millis / 1000;
      joint_state_msg.header.stamp.nanosec = (current_millis % 1000) * 1000000;
    }

    joint_positions[0]  = right_wheel_pos;
    joint_positions[1]  = left_wheel_pos;
    joint_velocities[0] = right_vel;
    joint_velocities[1] = left_vel;

    RCSOFTCHECK(rcl_publish(&joint_state_publisher, &joint_state_msg, NULL));
  }
}