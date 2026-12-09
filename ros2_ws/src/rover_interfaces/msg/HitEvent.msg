# The robot hit something (accelerometer spike) or is stuck (turn commanded, gyro sees no rotation).
uint8 FRONT=1
uint8 BACK=2
uint8 LEFT=3
uint8 RIGHT=4
uint8 STUCK=5

std_msgs/Header header
uint8 side                        # where the obstacle is (opposite to the acceleration spike)
float32 magnitude                 # horizontal acceleration jump [m/s^2] (0 for STUCK)
