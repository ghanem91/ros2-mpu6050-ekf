# Real-time tilt estimation with an MPU6050 and ROS 2

**Ghaith Ghanem** · Arduino · Python · ROS 2 Jazzy · RViz2

[Watch the 35-second hardware demo](docs/demo.mp4) · [Run the recorded test](#replay-the-test-without-hardware) · [Connect the IMU](#run-with-hardware)

How can a robot tell a sideways push from a change in tilt? Both affect the accelerometer. This project combines angular velocity and acceleration at about 100 Hz to estimate roll and pitch. In the video, watch the blue axis as I tilt the board, slide it sideways and put it back on the laptop.

![Roll and pitch calculated from a separate 100-second handheld test](docs/motion.png)

The plot comes from a separate bench test. The first section includes slides, followed by slower tilts, faster rotations and combined motion. The final section shows the estimate returning toward its resting value. These are estimates from the sensor itself. Measuring angular accuracy during motion would require an independent reference.

## Replay the test without hardware

From the repository root, run the following with Python 3 and NumPy installed. The optional plot requires Matplotlib.

```bash
python3 examples/replay.py
python3 examples/replay.py --plot
(cd mpu6050_ekf && python3 -m unittest discover -s test -v)
```

The [recording](examples/motion.csv) contains elapsed time in nanoseconds, acceleration in m/s² and angular velocity in rad/s. A fresh filter uses the first 20 stationary samples to initialize. In this run, 10,016 inputs produced 9,997 orientation estimates, including the initialization sample. The live recorder flagged one near-limit reading on each of accelerometer X and Z. The replay retains those readings.

## How it works

1. The [Arduino sketch](firmware/MPU6050_100Hz/MPU6050_100Hz.ino) polls the sensor for fresh samples, calibrates startup offsets and sends a sequence number, microsecond tick, limit flags and six calibrated measurements over USB serial.
2. The [ROS driver](mpu6050_ekf/mpu6050_ekf/imu_station.py) maps device ticks to ROS timestamps. It publishes measurements and per-axis variances from a stationary recording.
3. The [multiplicative extended Kalman filter](mpu6050_ekf/mpu6050_ekf/attitude.py) integrates all three gyro rates into a quaternion. Its six error states describe rotation error and gyro bias. It uses the accelerometer direction to correct tilt, reducing or rejecting corrections during disturbances.
4. The [ROS node](mpu6050_ekf/mpu6050_ekf/imu_box_ekf.py) publishes the estimate and broadcasts a tilt-only transform from `world` to `imu_link`. The RViz2 model stays at a fixed position.

## Run with hardware

Use an Arduino with an MPU6050 on its I²C bus at address `0x68`, a USB data cable, and Ubuntu 24.04 with ROS 2 Jazzy Desktop, colcon, rosdep, NumPy and pyserial. The sketch uses ±2 g and ±500°/s. Match the module's power and logic levels to your board.

1. Open the sketch in Arduino IDE. Select your board and USB port, upload, then close Serial Monitor. Keep the sensor level and still with +Z up for about ten seconds after reset. Opening the serial port may reset the board again.
2. From the extracted repository root, build the package in a separate workspace. Use a fresh terminal with rosdep initialized.

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/imu_demo_ws/src
cp -r mpu6050_ekf ~/imu_demo_ws/src/
cd ~/imu_demo_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --packages-select mpu6050_ekf
source install/setup.bash
ros2 launch mpu6050_ekf imu_box.launch.py port:=/dev/ttyUSB0
```

Use the actual port if different, for example `/dev/ttyACM0`. Stop any other IMU driver or filter publishing the same topics or transform. Pass `rviz:=false` to run without a GUI or `start_station:=false` to use an existing raw publisher.

3. Check the stream in a second terminal. Stop the frequency check with Ctrl+C before starting the optional guided recording.

```bash
source ~/imu_demo_ws/install/setup.bash
ros2 topic hz /imu/data_raw
ros2 topic echo /imu/ekf/tilt_deg --once
ros2 run mpu6050_ekf record_motion
```

The recorder saves a ZIP in the current directory. The driver expects nine CSV fields at 115200 baud. An older sketch sending only six measurements will fail the packet check.

| Topic | Contents |
| --- | --- |
| `/imu/data_raw` | Calibrated acceleration and angular velocity |
| `/imu/sample_info` | ROS timestamp, sequence, device tick and near-limit flags |
| `/imu/ekf/data` | IMU message with estimated quaternion and covariance |
| `/imu/ekf/tilt_deg` | Roll in X and pitch in Y, in degrees |
| `/imu/ekf/bias` | Estimated gyro bias in rad/s |
| `/imu/ekf/status` | Initialization, fusion and recovery status |

## Limits

The IMU has no absolute heading reference. Relative yaw in the quaternion can drift. Strong shaking, clipping or sustained acceleration can temporarily disturb tilt. The sensor noise values reflect this particular board and bandwidth. Repeat stationary measurements after changing the hardware or sensor settings.
