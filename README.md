# RSI Linorobot2 Hardware — Yahboom ESP32-S3 Adaptation

<img width="400" alt="linorobot2 pic" src="https://github.com/user-attachments/assets/982f6872-f4ff-4f90-b6ec-e96aa8fcfa94" />

## Overview & Project Context
This repository contains the adapted `linorobot2_hardware` firmware, hardware calibration tools, and micro-ROS bring-up scripts for a 4WD Mecanum-wheeled autonomous robot powered by the **Yahboom MicroROS Robot Expansion Board (ESP32-S3)**.

Developed during a summer research internship with the **Department of Data and Systems Engineering (DASE) at the University of Hong Kong (HKU)**, this work was created to set up the embedded motor control and sensor interface layer for a Master's-level robotics course project. It serves as the configuration and handover documentation for the course teaching team, pairing with a companion ROS 2 SLAM/Nav2 navigation stack on the host computer.

### Hardware Adaptation Notes
Upstream [`linorobot2_hardware`](https://github.com/linorobot/linorobot2_hardware) does not natively support several onboard peripherals of the Yahboom ESP32-S3 expansion board out of the box. This fork adapts the configuration and build workflow to account for hardware differences, including:
* **MCU:** ESP32-S3 (Yahboom MicroROS Expansion Board)
* **Onboard IMU:** TDK InvenSense `ICM-42670-P`
* **Actuators:** Yahboom `M310` geared DC motors with quadrature encoders

---

## Installation & Environment Setup

### 1. Clone the Repository
```bash
cd $HOME
git clone https://github.com/arthur-wirjo/RSI_linorobot2_hardware.git
```

### 2. Install PlatformIO Core (CLI)
[PlatformIO CLI](https://platformio.org/) is used to compile, configure, and flash the firmware directly from the terminal without requiring the Arduino IDE—ideal for headless SSH development on the robot's companion computer.

```bash
cd $HOME
curl -fsSL -o get-platformio.py https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py
python3 get-platformio.py
```

Add PlatformIO to your `$PATH`:
```bash
echo "PATH=\"\$PATH:\$HOME/.platformio/penv/bin\"" >> $HOME/.bashrc
source $HOME/.bashrc
```

### 3. Build & Fetch Firmware Dependencies
Run `pio run` in both the `calibration` and `firmware` directories to automatically pull required libraries and verify the toolchain:

```bash
cd ~/RSI_linorobot2_hardware/calibration
pio run

cd ~/RSI_linorobot2_hardware/firmware
pio run
```

### 4. Install Docker (for the micro-ROS Agent)
Add Docker's official GPG key and repository:
```bash
sudo apt-get update
sudo apt-get install ca-certificates curl
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
sudo chmod a+r /etc/apt/keyrings/docker.asc

echo \
  "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu \
  \((. /etc/os-release && echo "\){UBUNTU_CODENAME:-$VERSION_CODENAME}") stable" | \
  sudo tee /etc/apt/sources.list.d/docker.list > /dev/null
sudo apt-get update
```

Install Docker Engine and configure user permissions:
```bash
sudo apt-get install docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
sudo groupadd docker
sudo usermod -aG docker $USER
newgrp docker
```

---

## Hardware Configuration

### 1. Wheel Orientation Convention
Ensure the physical motors and encoders are wired corresponding to the standard `linorobot2` wheel numbering:

```text
------------- FRONT -------------
  WHEEL 1               WHEEL 2   (2WD / Front)
  WHEEL 3               WHEEL 4   (4WD / Rear)
------------- BACK --------------
```

### 2. Pinout & Kinematic Parameters (`esp32s3_config.h`)
Edit the custom board configuration file at:
```text
~/RSI_linorobot2_hardware/config/custom/esp32s3_config.h
```
Refer to the [Yahboom MicroROS Board Documentation](https://www.yahboom.net/study/MicroROS-Board) for full schematic pin mappings. Update the physical robot dimensions, motor driver pins, and encoder channels below:

```c
#define MAX_RPM_RATIO ??
#define LR_WHEELS_DISTANCE ??

#define MOTOR1_ENCODER_A 11
#define MOTOR1_ENCODER_B 12
#define MOTOR2_ENCODER_A 1
#define MOTOR2_ENCODER_B 2
#define MOTOR3_ENCODER_A 6
#define MOTOR3_ENCODER_B 7
#define MOTOR4_ENCODER_A 47
#define MOTOR4_ENCODER_B 48

#ifdef USE_BTS7960_MOTOR_DRIVER
  #define MOTOR1_PWM -1 // Placeholder — do not modify
  #define MOTOR1_IN_A ??
  #define MOTOR1_IN_B ??

  #define MOTOR2_PWM -1 // Placeholder — do not modify
  #define MOTOR2_IN_A ??
  #define MOTOR2_IN_B ??

  #define MOTOR3_PWM -1 // Placeholder — do not modify
  #define MOTOR3_IN_A ??
  #define MOTOR3_IN_B ??

  #define MOTOR4_PWM -1 // Placeholder — do not modify
  #define MOTOR4_IN_A ??
  #define MOTOR4_IN_B ??

  #define PWM_MAX pow(2, PWM_BITS) - 1
  #define PWM_MIN -PWM_MAX
#endif

#define SERVO_PIN 21
```

---

## Motor & Encoder Calibration Procedure

Before running closed-loop velocity control, calibrate motor spin directions and quadrature encoder polarities so positive commands and feedback align with the robot's forward kinematics.

### 1. Flash Calibration Firmware
```bash
cd ~/RSI_linorobot2_hardware/calibration
./upload_firmware.sh
```

### 2. Verify Motor Spin Direction
1. Prop the robot up so all wheels are **off the ground**.
2. Once the serial monitor opens, type `spin` and press **Enter**.
3. Each wheel will actuate sequentially. Note any wheel that rotates **backward**.
4. Press `Ctrl+C` to exit the serial monitor.

### 3. Update Motor Polarity Flags
In `~/RSI_linorobot2_hardware/config/custom/esp32s3_config.h`, set `MOTORX_INV` to `true` for any wheel that spun backward in Step 2:
```c
#define MOTOR1_INV ??
#define MOTOR2_INV ??
#define MOTOR3_INV ??
#define MOTOR4_INV ??
```

### 4. Verify Quadrature Encoder Polarity
Re-flash/reconnect to the calibration serial monitor:
```bash
cd ~/RSI_linorobot2_hardware/calibration
pio device monitor
```
1. Press the **RESET** button on the expansion board (keep wheels off the ground).
2. Type `sample` and press **Enter**.
3. Once the test completes, check the printed tick counts. Note any wheel reporting **negative** encoder counts during forward rotation.

### 5. Update Encoder Polarity Flags
In `~/RSI_linorobot2_hardware/config/custom/esp32s3_config.h`, invert any negative-counting encoder channels so all forward tick counts are strictly positive:
```c
#define MOTOR1_ENCODER_INV ??
#define MOTOR2_ENCODER_INV ??
#define MOTOR3_ENCODER_INV ??
#define MOTOR4_ENCODER_INV ??
```

---

## Production Firmware & micro-ROS Bring-Up

### 1. Flash Main Control Firmware
Once calibration constants are finalized in `esp32s3_config.h`, build and flash the main micro-ROS firmware:
```bash
cd ~/RSI_linorobot2_hardware/firmware
./upload_firmware.sh
```

### 2. Launch the micro-ROS Agent
Open two terminal tabs in `~/RSI_linorobot2_hardware`:

**Terminal 1 — Start the Dockerized micro-ROS Agent:**
```bash
cd ~/RSI_linorobot2_hardware
./run_microros_agent.sh
```

**Terminal 2 — Trigger Serial Handshake / Activation:**
```bash
cd ~/RSI_linorobot2_hardware
./activate_agent.sh
```
> **Note:** Running `activate_agent.sh` will cycle the `/dev/ttyUSB0` connection (repeatedly connecting/disconnecting) to reset the board and force the ESP32-S3 micro-ROS client to handshake with the agent. Once you see the ROS 2 topics populate in **Terminal 1**, press `Ctrl+C` in **Terminal 2** to stop the activation script.

### 3. Teleoperation Verification
To verify closed-loop wheel control and kinematics over ROS 2, launch the teleop keyboard node in a new terminal:
```bash
cd ~/RSI_linorobot2_hardware
./keyboard_controller.sh
```
