# ESP32 motor and encoder bench test

This sketch drives the two rear motors through an L298N and reads their
quadrature encoders. The ESP32 connects directly to the laptop over USB.

## Pin assignments

| Signal | Left motor | Right motor |
| --- | --- | --- |
| L298N PWM enable | GPIO21 → ENA | GPIO22 → ENB |
| L298N direction | GPIO26 → IN1, GPIO27 → IN2 | GPIO18 → IN3, GPIO19 → IN4 |
| Encoder A and B | GPIO32 and GPIO33 | GPIO34 and GPIO35 |
| Motor leads | OUT1 and OUT2 | OUT3 and OUT4 |

GPIO16 and GPIO17 are reserved for the IMU. The bench sketch leaves them unused.

Remove the ENA and ENB jumpers for ESP32 PWM control. Use pull-downs on both
enable inputs so the driver stays disabled during ESP32 reset. Connect the
ESP32, encoders, and driver to a common ground. The motor battery supplies
the L298N motor power. Use 3.3 V logic on the ESP32 encoder inputs. GPIO34
and GPIO35 have no internal pull-ups, so use external pull-ups to 3.3 V
when the encoder outputs need them.

## Run the bench test

1. With the motor battery disconnected, connect the ESP32 to the laptop.
   In Arduino IDE, select **ESP32 Dev Module** and the ESP32's USB port.
   Upload the sketch with Arduino-ESP32 3.x or 4.x.
2. Lift both drive wheels off the ground before connecting the motor battery.
3. Open Serial Monitor at **115200 baud** with **Newline** selected.
4. Send one command and wait for the test to end before sending another.

| Command | Action |
| --- | --- |
| `LEFT` | Left motor at 25% PWM for one second |
| `RIGHT` | Right motor at 25% PWM for one second |
| `BOTH` | Both motors at 25% PWM for one second |
| `STOP` | Disable both motor outputs immediately |

The motors stay off at startup. A pulse ends automatically, and the wheels
coast. The sketch streams `E,ms,left_ticks,right_ticks` about ten times a
second. The signed counts accumulate from boot. Turn a wheel by hand with
the motor battery disconnected to check that its count changes.
