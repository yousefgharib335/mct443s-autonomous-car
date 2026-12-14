# ESP32 dual-motor controller

The Arduino sketch controls both rear DC motors through an L298N and reads their
quadrature encoders and the MPU6050 IMU. It streams telemetry as soon as it starts.
For the bench test, connect the ESP32 directly to a laptop over USB.

## Wiring assumptions

The pin map is for a classic ESP32-WROOM-32 Dev Module. GPIO numbers are ESP32
numbers. This is the proposed ESP32 pin map for the firmware. The [Fritzing sketch](../../hardware/Pi%20and%20ESP32%20-%20Car%20Connections.fzz) shows the direct encoder and motor control connections to the ESP32 without GPIO callouts.

| Signal | Left motor | Right motor |
| --- | --- | --- |
| L298N PWM enable | GPIO21 → ENA | GPIO22 → ENB |
| L298N direction | GPIO26 → IN1, GPIO27 → IN2 | GPIO18 → IN3, GPIO19 → IN4 |
| Encoder A and B | GPIO32 and GPIO33 | GPIO34 and GPIO35 |
| Motor leads | OUT1 and OUT2 | OUT3 and OUT4 |

Remove the ENA and ENB jumpers before connecting PWM. Use pull-downs on ENA and
ENB so the driver stays disabled while the ESP32 resets. Use a shared ground
for the ESP32, encoders, and driver. Connect the battery to the driver motor
supply at a voltage suitable for the motors, and configure the module's logic
supply according to its regulator jumper. Verify the encoder supply voltage
and A/B signal type. Use 3.3 V logic at the ESP32, with level shifting for any
5 V outputs. Encoder inputs use external bias when needed. GPIO34 and GPIO35
have no internal pull-ups, and the sketch configures all A/B inputs as plain
inputs. Open-collector signals need appropriate external pull-ups on their
3.3 V side. See the [ESP32 board pinout](https://docs.espressif.com/projects/arduino-esp32/en/latest/boards/ESP32-DevKitC-1.html)
and the [L298 datasheet](https://www.st.com/resource/en/datasheet/l298.pdf).

### MPU6050 wiring

| IMU | ESP32-WROOM |
| --- | --- |
| SDA | GPIO16 (RX2) |
| SCL | GPIO17 (TX2) |
| GND | GND |
| VCC | 3V3 if the breakout supports a 3.3 V supply |
| AD0, if exposed | GND for I²C address 0x68 |

Use 3.3 V I²C signals. Check the breakout's regulator and pull-up configuration
before powering it. Power the IMU before starting the ESP32.

### IMU bench test with a laptop

1. Disconnect the motor battery. With USB unplugged, wire the IMU to the ESP32.
2. Plug the ESP32 directly into the laptop with a USB data cable. Upload the
   sketch from Arduino IDE with **ESP32 Dev Module** and the ESP32's port selected.
3. Open Arduino IDE's Serial Monitor at **115200 baud**. The ESP32 sends lines
   starting with 'I,' automatically. Leave the command field empty.
4. Keep the IMU still. Gyro readings should be near zero and the acceleration
   magnitude should be near 9.8 m/s². If you see 'ERR,IMU_INIT', check power,
   SDA, SCL, and AD0, then reset the ESP32.

## Motor bench test

Open `mct443s_motor_controller/mct443s_motor_controller.ino` in Arduino IDE and
select **ESP32 Dev Module** with Arduino-ESP32 3.x. Select the board's USB port
when ready to upload. For first movement, lift the wheels and keep the motor
power cutoff accessible.

Use Serial Monitor at **115200 baud** with **Newline** selected:

- `P 0.20 0` briefly commands the left wheel at 20% PWM duty.
- `P 0 0.20` briefly commands the right wheel at 20% PWM duty.
- `STOP` immediately disables the motor outputs. The wheels coast.
- The ESP32 disables both outputs when it goes 300 ms without a valid motion
  command. For sustained operation the serial host must resend commands periodically,
  for example at 20 Hz.

Check that positive PWM rotates each wheel forward. Adjust its `motorSign`
if needed. Rotate each wheel forward by hand and check that its encoder count
increases. If needed, change its `encoderSign`. Measure the count difference
across a known number of complete revolutions of the **wheel**, then divide by
the number of revolutions. Enter that value as `countsPerWheelRev` for each
side. The counter already uses all four quadrature edges. The counts per
rotation of the bare motor shaft can differ from the counts at the geared wheel.

Set and tune the two `kp` and `ki` pairs on the bench, starting with a small
proportional gain and zero integral gain. Both proportional gains and both
encoder counts must be set before `V` commands are accepted. This avoids
assuming the encoder resolution or gains of your motors.

## USB serial protocol

Newline-delimited ASCII. Positive commands represent forward motion for each
wheel. The Arduino serial port uses 115200 baud, 8 data bits, no parity, and
1 stop bit. The serial host should allow for a possible reset when opening the port.

| Direction | Message | Meaning |
| --- | --- | --- |
| Host → ESP32 | `P 0.20 0.20` | Signed PWM duty fractions for bench testing, limited to ±0.25 |
| Host → ESP32 | `V 2.0 2.0` | Signed wheel-speed targets in rad/s, limited to ±8.0 and 50% output duty |
| Host → ESP32 | `STOP` | Disable both outputs and clear the targets |
| ESP32 → Host | `E,ms,left_ticks,right_ticks,left_rad_s,right_rad_s` | Feedback at up to 10 Hz, with cumulative signed counts. A wheel speed is `NA` until its encoder calibration is set. |
| ESP32 → Host | `I,ms,ax,ay,az,gx,gy,gz` | IMU samples at up to 25 Hz. Acceleration is in m/s² and angular velocity is in rad/s, in the IMU board axes. |
| ESP32 → Host | `READY`, `OK,STOP`, `OK,IMU`, or `ERR,<reason>` | Status or rejection. `ERR,IMU_READ` marks a failed read. |

The ROS-to-serial bridge on the Pi is a separate piece. It should translate
`/cmd_vel` into two wheel-speed targets and use the returned encoder ticks to
publish wheel odometry. IMU frames contain acceleration and angular velocity.
The Pi must estimate orientation before publishing the quaternion consumed by
the current navigation controllers.
