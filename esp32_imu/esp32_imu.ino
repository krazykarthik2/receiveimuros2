#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <sensor_msgs/msg/imu.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

rcl_publisher_t publisher;
sensor_msgs__msg__Imu msg;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
Adafruit_MPU6050 mpu;

void setup() {
  set_microros_transports();
  if (!mpu.begin()) { while(1); }
  
  // Set ranges for better precision
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);
  rclc_node_init_default(&node, "esp32_imu_node", "", &support);
  rclc_publisher_init_default(&publisher, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "/imu/data_raw");
  msg.header.frame_id.data = (char*)"imu_link";
}

void loop() {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  msg.linear_acceleration.x = a.acceleration.x;
  msg.linear_acceleration.y = a.acceleration.y;
  msg.linear_acceleration.z = a.acceleration.z;
  msg.angular_velocity.x = g.gyro.x;
  msg.angular_velocity.y = g.gyro.y;
  msg.angular_velocity.z = g.gyro.z;

  int64_t t = rmw_uros_epoch_nanos();
  msg.header.stamp.sec = t / 1000000000;
  msg.header.stamp.nanosec = t % 1000000000;

  rcl_publish(&publisher, &msg, NULL);
  delay(10);
}
