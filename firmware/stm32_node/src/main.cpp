// BUILD TEST ONLY (2026-12-16): checks that micro-ROS with the planned topics fits on the STM32F401.
// No motor/servo/IMU code yet: that comes after the build test, with the operator's OK.
// Planned topics: sub /cmd_vel (Twist), sub /zane/action (Int32: excavate/dump/stop),
//                 pub /imu/mpu6050 (Imu), pub /zane/status (Int32MultiArray).
#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <sensor_msgs/msg/imu.h>
#include <std_msgs/msg/int32.h>
#include <std_msgs/msg/int32_multi_array.h>

HardwareSerial PiSerial(PA10, PA9);   // USART1: RX=PA10 (from Pi pin 8), TX=PA9 (to Pi pin 10)

rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rclc_executor_t executor;
rcl_subscription_t cmd_sub, act_sub;
rcl_publisher_t imu_pub, status_pub;
geometry_msgs__msg__Twist cmd_msg;
std_msgs__msg__Int32 act_msg;
sensor_msgs__msg__Imu imu_msg;
std_msgs__msg__Int32MultiArray status_msg;

void cmd_cb(const void *) {}
void act_cb(const void *) {}

void setup() {
  PiSerial.begin(115200);
  set_microros_serial_transports(PiSerial);
  allocator = rcl_get_default_allocator();
  while (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) { delay(500); }
  rclc_node_init_default(&node, "zane_stm32", "", &support);
  rclc_subscription_init_default(&cmd_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel");
  rclc_subscription_init_default(&act_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "zane/action");
  rclc_publisher_init_best_effort(&imu_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu/mpu6050");
  rclc_publisher_init_default(&status_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "zane/status");
  rclc_executor_init(&executor, &support.context, 2, &allocator);
  rclc_executor_add_subscription(&executor, &cmd_sub, &cmd_msg, &cmd_cb, ON_NEW_DATA);
  rclc_executor_add_subscription(&executor, &act_sub, &act_msg, &act_cb, ON_NEW_DATA);
}

void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
}
