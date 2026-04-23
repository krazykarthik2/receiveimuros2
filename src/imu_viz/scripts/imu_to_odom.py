#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
import tf2_ros
import numpy as np

class ProSpecTracker(Node):
    def __init__(self):
        super().__init__('imu_to_odom')
        self.subscription = self.create_subscription(Imu, '/imu/data_raw', self.imu_callback, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # State
        self.pos, self.vel = np.zeros(3), np.zeros(3)
        self.q = np.array([1.0, 0.0, 0.0, 0.0]) # w, x, y, z
        
        # Madgwick / Calibration
        self.beta = 0.1 
        self.calib_count = 0
        self.acc_samples = []
        self.local_gravity = 9.80665 # Default
        self.last_time = None

    def madgwick_update(self, a, g, dt):
        q = self.q
        norm = np.linalg.norm(a)
        if norm == 0: return
        a /= norm

        s = np.array([
            2*(q[1]*q[3] - q[0]*q[2]) - a[0],
            2*(q[0]*q[1] + q[2]*q[3]) - a[1],
            2*(0.5 - q[1]**2 - q[2]**2) - a[2]
        ])
        J = np.array([
            [-2*q[2],  2*q[3], -2*q[0], 2*q[1]],
            [ 2*q[1],  2*q[0],  2*q[3], 2*q[2]],
            [ 0,      -4*q[1], -4*q[2], 0]
        ])
        step = J.T @ s
        step_norm = np.linalg.norm(step)
        if step_norm > 0: step /= step_norm

        q_dot = 0.5 * np.array([
            -q[1]*g[0] - q[2]*g[1] - q[3]*g[2],
             q[0]*g[0] + q[2]*g[2] - q[3]*g[1],
             q[0]*g[1] - q[1]*g[2] + q[3]*g[0],
             q[0]*g[2] + q[1]*g[1] - q[2]*g[0]
        ]) - self.beta * step

        self.q += q_dot * dt
        self.q /= np.linalg.norm(self.q)

    def imu_callback(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        if self.last_time is None: self.last_time = now; return
        dt = now - self.last_time; self.last_time = now
        if dt <= 0 or dt > 0.1: return

        acc_raw = np.array([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])
        gyro_raw = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])

        # Phase 1: Local Gravity Measurement & Orientation Initialisation
        if self.calib_count < 150:
            self.calib_count += 1
            self.acc_samples.append(np.linalg.norm(acc_raw))
            
            if self.calib_count == 1:
                norm = np.linalg.norm(acc_raw)
                if norm > 0:
                    ax, ay, az = acc_raw / norm
                    pitch = np.arctan2(-ax, np.sqrt(ay*ay + az*az))
                    roll = np.arctan2(ay, az)
                    cp, sp = np.cos(pitch*0.5), np.sin(pitch*0.5)
                    cr, sr = np.cos(roll*0.5), np.sin(roll*0.5)
                    self.q = np.array([cp*cr, cp*sr, sp*cr, -sp*sr])
            
            self.madgwick_update(acc_raw, gyro_raw, dt)
            self.pos, self.vel = np.zeros(3), np.zeros(3)
            
            if self.calib_count == 150:
                self.local_gravity = np.mean(self.acc_samples)
                self.get_logger().info(f"CONVERGED. Local Gravity: {self.local_gravity:.4f} m/s^2. LIVE.")
            return

        # Phase 2: Live Tracking
        self.madgwick_update(acc_raw, gyro_raw, dt)
        
        # Gravity subtraction using the calibrated local gravity
        w, x, y, z = self.q
        R = np.array([
            [1-2*y*y-2*z*z, 2*x*y-2*z*w, 2*x*z+2*y*w],
            [2*x*y+2*z*w, 1-2*x*x-2*z*z, 2*y*z-2*x*w],
            [2*x*z-2*y*w, 2*y*z+2*x*w, 1-2*x*x-2*y*y]
        ])
        acc_world = R @ acc_raw - np.array([0, 0, self.local_gravity])

        # Enhanced ZUPT
        if np.linalg.norm(acc_world) < 0.45:
            self.vel *= 0.1 # Instant braking
            acc_world = np.zeros(3)
        else:
            self.vel = (self.vel + acc_world * dt) * 0.98

        self.pos += self.vel * dt

        ts = self.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = ts, 'odom', 'base_footprint'
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = self.pos
        t.transform.rotation.w, t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z = self.q
        self.tf_broadcaster.sendTransform(t)

        od = Odometry()
        od.header.stamp, od.header.frame_id, od.child_frame_id = ts, 'odom', 'base_footprint'
        od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = self.pos
        od.pose.pose.orientation = t.transform.rotation
        self.odom_pub.publish(od)

def main():
    rclpy.init(); rclpy.spin(ProSpecTracker()); rclpy.shutdown()

if __name__ == '__main__':
    main()
