# Autonomous UAV & Bare-Metal C++ Flight Controller

This repository contains the bare-metal C++ flight control firmware for a custom 10-inch carbon-fiber quadcopter built on a GEPRC Mark4 V2 frame. Designed from the ground up without relying on off-the-shelf flight stacks like Betaflight or PX4, the firmware executes a deterministic 1 kHz control loop—handling asynchronous sensor acquisition, dual-stage state estimation, cascaded attitude and altitude stabilization, and digital DShot motor actuation.

<p align="center">
  <img src="/assets/diagram.png" alt="Flight controller hardware components and wiring layout" width="70%" />

---

## Hardware Build & Bench Setup

The airframe pairs a 10-inch GEPRC Mark4 V2 frame with 900KV brushless motors, a GEPRC TAKER H60 4-in-1 ESC, and a 6S 5200mAh LiPo battery.

<p align="center">
  <img src="/assets/parts.png" alt="Flight controller hardware components and wiring layout" width="48%" />
  <img src="/assets/motor.png" alt="Motor and ESC bench test setup" width="48%" />
</p>

---

## 1. Microcontroller Selection (i.MX RT1062)

At the core of the flight controller is an **NXP i.MX RT1062** ARM Cortex-M7 microcontroller running at **600 MHz** with a hardware double-precision Floating-Point Unit (FPU). It was chosen over standard Cortex-M4 flight controllers for three reasons:
* **Deterministic 1 kHz Execution:** The 600 MHz clock speed and hardware FPU compute trigonometric orientation updates, matrix multiplications, and nested PID loops in microseconds with generous headroom inside every 1 ms frame.
* **Independent Peripheral Buses:** Dedicated SPI, I2C, and FlexIO/timer hardware blocks allow simultaneous sensor reads and digital ESC signaling without bus contention.
* **Non-Blocking DMA Engine:** Multi-channel Direct Memory Access (DMA) offloads slow peripheral transfers from the CPU so the main control loop never stalls waiting on I/O.

---

## 2. Sensors, Bus Protocols & Non-Blocking DMA Polling

To maintain a strict 1 kHz (1,000 µs) loop period, sensor communication is split between high-speed synchronous reads for fast inertial dynamics and asynchronous DMA transfers for slower environmental sensors:

| Sensor | Measurements | Interface & Speed | Acquisition Strategy |
| :--- | :--- | :--- | :--- |
| **IMU (BMI323)** | 3-axis Gyroscope + 3-axis Accelerometer | **SPI @ 10 MHz** | Synchronous read at the start of every 1 kHz cycle (~10 µs transfer) |
| **Barometer (MS5611)** | Atmospheric Pressure & Temperature | **I2C @ 400 kHz** | Non-blocking **DMA** transfer polled asynchronously each cycle |
| **Magnetometer** | 3-axis Magnetic Heading | **I2C @ 400 kHz** | Non-blocking **DMA** transfer polled asynchronously each cycle |

* **Why DMA Matters for the 1 kHz Loop:** While the BMI323 IMU transfers over 10 MHz SPI in roughly 10 microseconds, I2C transactions at 400 kHz—combined with sensor ADC conversion times—take hundreds of microseconds to several milliseconds. Blocking the CPU on I2C reads would break the 1 kHz timing guarantee.
* **Asynchronous Poll-and-Refresh:** Instead of waiting, the flight loop triggers I2C DMA transactions and checks a completion flag on each 1 kHz tick. When a DMA transfer finishes, the firmware immediately refreshes the barometer or magnetometer state; if a transfer is still in flight, the estimator reuses the most recent valid reading. Because altitude and magnetic heading change much more slowly than angular velocity, reusing a sample for a few milliseconds introduces negligible error while keeping the 1 kHz loop completely unblocked.

---

## 3. Dual-Filter State Estimation & Sensor Fusion

Raw sensor data cannot be fed directly into a controller: gyroscopes drift over time, accelerometers suffer from high-frequency motor vibration, and barometers exhibit short-term pressure noise. Rather than forcing a single monolithic filter to handle both fast rotational dynamics and slower vertical kinematics, the firmware splits state estimation into two specialized filters that fuse together:

1. **Mahony Complementary Filter (Attitude & Heading — 1 kHz):**
   * Integrates high-rate 1 kHz gyroscope angular rates for crisp, zero-lag roll, pitch, and yaw tracking.
   * Uses accelerometer gravity vectors and asynchronous magnetometer heading updates to continuously correct long-term gyro drift, outputting a singularity-free attitude quaternion and rotation matrix.
2. **Two-State Linear Kalman Filter (Altitude & Vertical Velocity — 1 kHz):**
   * **Predict Step (1 kHz):** Rotates the 3-axis accelerometer vector into the earth frame using the Mahony filter's current orientation matrix, subtracts gravity ($1g$), and integrates vertical acceleration to propagate altitude ($z$) and vertical velocity ($\dot{z}$) every millisecond.
   * **Update Step (Asynchronous):** Whenever fresh barometer pressure data arrives from the I2C DMA buffer, the Kalman filter fuses the barometric altitude measurement to bound vertical drift and refine the accelerometer bias estimate.

Separating rotational estimation from linear vertical estimation keeps the math lightweight, avoids tuning conflicts between fast attitude dynamics and slow barometric updates, and cleanly couples the two through the earth-frame acceleration projection.

---

## 4. Cascaded Attitude PID & Altitude PID Controllers

With clean state estimates available at 1 kHz, the control system computes corrective effort across two parallel stabilization paths:

* **Altitude Hold PID:**
  * Takes target altitude vs. the Kalman filter's fused altitude ($z$) and vertical velocity ($\dot{z}$) estimates.
  * **Output:** A collective **throttle adjustment ($\Delta T$)** added to the hover baseline to maintain vertical position against battery voltage sag and wind gusts.
* **Cascaded Attitude PID (Outer Angle Loop $\rightarrow$ Inner Rate Loop):**
  * **Outer Loop (Angle Controller):** Compares desired roll, pitch, and yaw angles against the Mahony filter's estimated attitude, outputting **target angular rates** ($\omega_{\text{roll}}, \omega_{\text{pitch}}, \omega_{\text{yaw}}$ in deg/s).
  * **Inner Loop (Rate Controller):** Compares those target angular rates directly against the raw 1 kHz gyroscope measurements, applying proportional, integral (with anti-windup), and derivative (with low-pass filtering) gains.
  * **Output:** Three normalized torque commands—**roll ($\tau_x$), pitch ($\tau_y$), and yaw ($\tau_z$)**—that govern rotational acceleration with high disturbance rejection.

---

## 5. Motor Mixer & DShot ESC Actuation

The **Motor Mixer** maps the four abstract control outputs—collective throttle ($T$), roll ($\tau_x$), pitch ($\tau_y$), and yaw ($\tau_z$)—into individual thrust commands for an X-frame quadcopter geometry:

$$\begin{aligned}
M_1 \text{ (Front-Right, CCW)} &= T - \tau_x + \tau_y + \tau_z \\
M_2 \text{ (Rear-Right, CW)}   &= T - \tau_x - \tau_y - \tau_z \\
M_3 \text{ (Rear-Left, CCW)}   &= T + \tau_x - \tau_y + \tau_z \\
M_4 \text{ (Front-Left, CW)}   &= T + \tau_x + \tau_y - \tau_z
\end{aligned}$$

Each motor command is clamped to prevent actuator saturation (preserving attitude authority even at high throttle) and encoded into a 16-bit **DShot** digital frame (11-bit throttle value, 1 telemetry request bit, and a 4-bit CRC checksum). The i.MX RT1062 transmits all four DShot packets simultaneously over hardware timers/DMA to the **GEPRC TAKER H60 4-in-1 ESC** at the end of every 1 kHz frame, eliminating analog PWM jitter and calibration drift.