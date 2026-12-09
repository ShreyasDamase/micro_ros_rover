"""Quick wheel check: short turn / forward / back pulses on /cmd_vel, verified with the phone gyro.

Run:  python scripts/motor_check.py   (inside the ROS 2 env, robot on the floor with space around it)
A phase "moves" if the gyro (turns) or the command reached the robot; gyro_y ~0 during a turn = wheels not moving.
"""
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu

rclpy.init()
node = Node('motor_check')
pub = node.create_publisher(Twist, '/cmd_vel', 10)
gyro = []
node.create_subscription(
    Imu, '/asr_android_22/imu',
    lambda m: gyro.append(m.angular_velocity.y),  # phone mounted upright: yaw rate is on +y
    qos_profile_sensor_data)


def phase(name, v, w, duration):
    gyro.clear()
    t0 = time.time()
    while time.time() - t0 < duration:
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        pub.publish(cmd)
        rclpy.spin_once(node, timeout_sec=0.05)
    settled = gyro[len(gyro) // 3:]
    if not settled:
        print(f'{name:10s}: NO IMU DATA (is the phone app publishing?)')
        return
    mean = sum(settled) / len(settled)
    verdict = ''
    if w != 0.0:
        verdict = 'TURNING OK' if abs(mean) > 0.5 else 'NOT TURNING -> check battery / ESP32'
    print(f'{name:10s}: v={v:+.2f} w={w:+.1f}  mean yaw rate {mean:+.2f} rad/s  {verdict}')


phase('still', 0.0, 0.0, 1.0)
phase('turn_left', 0.0, 2.5, 1.5)
phase('stop', 0.0, 0.0, 0.5)
phase('turn_right', 0.0, -2.5, 1.5)
phase('stop', 0.0, 0.0, 0.5)
phase('forward', 0.15, 0.0, 1.0)
phase('stop', 0.0, 0.0, 0.5)
phase('back', -0.15, 0.0, 1.0)
phase('stop', 0.0, 0.0, 0.5)
node.destroy_node()
rclpy.shutdown()
