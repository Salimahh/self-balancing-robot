# Self-Balancing Robot

Have you ever watched a hoverboard glide past and wondered how it doesn't just... fall over? I actually wondered how that was possible for a very long time. I recently got to answer it firsthand by building a project that demonstrates that concept.

This project is a two-wheeled self-balancing robot that reads its own tilt angle and corrects itself in real time using a PID control algorithm. No remote control. No external support. It stays up and balances on its own.

---

## Demo

Watch the robot balance and self-correct in real time:

**[Video demo on LinkedIn](https://www.linkedin.com/posts/salimat-akinwande_i-have-always-wondered-how-hoverboards-worked-activity-7449574389718671361-Z4od?utm_source=share&utm_medium=member_desktop&rcm=ACoAADtjEncBPj91xPhuckxVKb-Bivk9s5AnKfg)**

The interesting part is what happens when it gets pushed. It fights back.

---

## The Idea Behind It

Quickone, close your eyes and try to picture a child trying to balance a tall ruler on one fingertip (you probably did this as well:). The finger keeps moving, constantly adjusting left and right to stop it from falling. Nobody taught the child the math. It is just a natural feedback loop.

This robot runs the same loop, just with hardware doing the thinking. The MPU6050 sensor measures which way the robot is leaning away from the caliberated origin, and by how much. A PID algorithm processes that reading and decides how hard the motors need to push back. The L298N motor driver executes it. Then the whole thing repeats, 100 times every second.

When it is tuned right, it looks (almost) alive.

---

## Components

| Component | Role |
|---|---|
| Arduino Uno | Runs the control loop |
| MPU6050 | Measures tilt angle via the gyroscope and accelerometer |
| L298N Motor Driver | Converts Arduino signals into motor power |
| 2x DC Yellow Motors | Drives the wheels to correct balance |
| 2x 3.7V Li-ion Batteries | 7.4V supply (connected in series) |
| Plywood frame | The chassis |
| Jumper wires | Connections |

---

## Circuit Diagram

![Circuit Diagram](diagrams/circuit_diagram.png)

> Schematic built in Proteus 8 Professional

**Pin connections:**

| Signal | Arduino Pin |
|---|---|
| MPU6050 SDA | A4 |
| MPU6050 SCL | A5 |
| L298N IN1 | 4 |
| L298N IN2 | 5 |
| L298N IN3 | 6 |
| L298N IN4 | 7 |
| L298N ENA (Left Motor Speed) | 10 (PWM) |
| L298N ENB (Right Motor Speed) | 11 (PWM) |

The two Li-ion batteries are connected in series to give 7.4V into the L298N. The L298N's onboard 5V regulator then powers the Arduino, and this makes the entire system to run off one power source.

---

## How the Control Loop Works

![Flowchart](diagrams/flowchart.png)

Every 10 milliseconds, the robot does this:

1. Read the current tilt angle from the MPU6050
2. If the angle is beyond 45 degrees, the robot has fallen. Stop the motors, reset all error values, and wait
3. If the angle is within range, calculate the error (how far it is from perfectly upright)
4. Feed that error into the PID controller to get a correction signal
5. Send that signal to the motors
6. Go back to step 1

The three parts of PID each handle a different piece of the problem:

**P (Proportional)** reacts to where the robot is right now. The more it leans, the harder the motors push back.

**I (Integral)** handles errors that build up over time). If the robot is slightly off-center and P alone is not correcting it, I accumulates that drift and adds extra force.

**D (Derivative)** looks at how fast the tilt is changing. If the robot is falling quickly, D applies a braking force before it overshoots.

---

## PID Tuning

This was genuinely the hardest part of the whole build.

Final values: **Kp = 30, Ki = 0, Kd = 6**

Getting there was not clean or straightforward either. Let me give you a glimpse of what different wrong values looked like in practice:

**Kp too low** -- the robot responded too slowly and fell before it could correct itself.

**Kp too high** -- the robot overcorrected so aggressively it oscillated and fell the other way.

**Kd too low** -- constant jitter and wobbling, never settled.

**Kd too high** -- the derivative term picked up sensor noise and amplified it, making things worse.

**Ki was left at 0** -- adding integral control introduced windup that destabilized the system at this scale. The error sum is clamped between -300 and 300 in the code to prepare for future iterations where Ki might be reintroduced.

There is no formula that gives you the right values for a specific physical build. Weight distribution, wheel size, battery placement, and even how tight the chassis screws are all affect the dynamics. Every physical change meant starting the tuning process all over again.

---

## Code

The full source is in the [`code/`](code/) folder.

```cpp
float Kp = 30;
float Ki = 0.0;
float Kd = 6;
```

What the code does on startup:

- Initializes I2C communication with the MPU6050
- Runs `calcOffsets()` to calibrate the sensor (the robot must stay still during this)
- Records the startup angle as the zero reference point

What runs in the loop:

- Reads and filters the angle from the MPU6050
- Computes PID output and constrains it to [-255, 255]
- Sets left and right PWM values to drive the motors
- Prints angle, error, and control signal to Serial Monitor for live debugging

---

## Build Process

The full build process, from wiring to tuning, is documented in the video linked at the top of this page.

### Components

| | | |
|---|---|---|
| ![Arduino](media/arduino.jpg) | ![MPU6050](media/mpu6050.jpg) | ![L298N](media/l298n.png) |
| Arduino Uno | MPU6050 | L298N Motor Driver |
| ![Motors](media/dc_gear_motors.png) | ![Wheels](media/wheels.jpg) | ![Batteries](media/batteries.jpeg) |
| DC Gear Motors | Wheels | LiPo Batteries |
| ![Jumper Wires](media/jumper_wires.png) | ![Plywood](media/plywood.jpg) | |
| Jumper Wires | Plywood Chassis | |

---

## Challenges

**Sensor noise** -- raw MPU6050 readings carry noise that directly affects the D term. The `MPU6050_light` library applies complementary filtering internally, but early test runs still showed enough jitter to cause instability until Kd was tuned carefully.

**Tuning blind** -- PID values for a self-balancing robot are entirely physical. There is no simulation that accounts for the actual weight distribution of a plywood chassis. Every test was physical. Every failure was the robot hitting the floor.

**Weight distribution** -- before tuning even started, the physical balance of the robot had to be considered. If the chassis is lopsided, the robot's true balance point is not at 0 degrees, which means the controller is constantly working against gravity regardless of the PID values. Heavier components like the batteries were repositioned closer to the wheel axle to lower the center of mass and bring the natural balance point as close to vertical as possible. It turned out this was necessary but not sufficient -- the robot still needed proper PID tuning on top of it, but skipping this step would have made tuning significantly harder.

**Power stability** -- sharing a raw battery line between motors and the Arduino caused voltage dips that triggered random resets mid-run. Routing Arduino power through the L298N's regulated 5V output fixed this.

---

## What This Taught Me

PID control is not abstract once you have built something that crashes when you get the values wrong. The difference between Kp = 25 and Kp = 35 is a robot that balances and a robot that falls over in under a second. That gap between theory and real behavior is where a lot of learning usually takes place.

Beyond control theory specifically: sensor calibration matters more than the algorithm, real-time embedded systems punish sloppy timing, and debugging hardware means reading Serial Monitor output while watching something fail repeatedly until a pattern emerges.

---

## LinkedIn Post

Full writeup with video:
[Self-Balancing Robot on LinkedIn](https://www.linkedin.com/posts/salimat-akinwande_i-have-always-wondered-how-hoverboards-worked-activity-7449574389718671361-Z4od?utm_source=share&utm_medium=member_desktop&rcm=ACoAADtjEncBPj91xPhuckxVKb-Bivk9s5AnKfg)

---

*Built during the RAIN (Robotics and Artificial Intelligence Nigeria) Robotics Development and Automation programme, Cohort 18.*
