# 🤖 Arduino Nano Line Follower Robot (8-Channel Sensor Array)

A simple and efficient **Line Follower Robot (LFR)** built with an **Arduino Nano** and an **8-channel IR sensor array**. The robot detects a black line on a white surface (or white on black) and follows it using PID control for smooth, fast motion.

---

## 📌 Features

- 8-channel IR reflectance sensor array for accurate line detection
- PID-based control for smooth and fast line following
- Auto-calibration mode for sensor thresholds
- Supports both black-on-white and white-on-black tracks
- Simple, low-cost hardware
- Easy-to-modify code structure

---

## 🧰 Hardware Requirements

| Component | Quantity | Notes |
|-----------|----------|-------|
| Arduino Nano (ATmega328P) | 1 | Clone versions work too |
| 8-Channel IR Sensor Array (e.g., QTR-8A / TCRT5000 module) | 1 | Analog or digital output |
| Motor Driver (L298N or TB6612FNG) | 1 | Dual H-bridge |
| DC Gear Motors | 2 | With wheels |
| Chassis | 1 | Acrylic or PCB chassis |
| Caster Wheel | 1 | Ball caster or similar |
| Battery Pack (7.4V Li-ion / 6V NiMH) | 1 | Use appropriate voltage for motors |
| Push Button | 1 | For calibration |
| LED (optional) | 1 | Status indicator |
| Jumper Wires, Switch | As needed | |

---

## 🔌 Wiring Connections

### Sensor Array → Arduino Nano

| Sensor Array | Arduino Nano |
|--------------|--------------|
| OUT1 | A0 |
| OUT2 | A1 |
| OUT3 | A2 |
| OUT4 | A3 |
| OUT5 | A4 |
| OUT6 | A5 |
| OUT7 | A6 |
| OUT8 | A7 |
| VCC | 5V |
| GND | GND |

### Motor Driver (L298N) → Arduino Nano

| Motor Driver Pin | Arduino Nano Pin |
|------------------|------------------|
| ENA | D5 (PWM) |
| IN1 | D7 |
| IN2 | D8 |
| ENB | D6 (PWM) |
| IN3 | D9 |
| IN4 | D10 |
| GND | GND (common ground) |

### Other Components

| Component | Arduino Nano Pin |
|-----------|------------------|
| Calibration Button | D2 (INPUT_PULLUP) |
| Status LED | D13 |

> ⚠️ **Important:** Connect all grounds together (Arduino, motor driver, sensor array, and battery).

---

## 🧠 How It Works

1. **Sensing:** The 8 IR sensors read reflectance values from the surface below.
2. **Position Calculation:** A weighted average of sensor readings gives the line position (e.g., 0 to 7000, with 3500 at center).
3. **Error Calculation:** The error is the difference between the current position and the center value.
4. **PID Control:** The PID algorithm computes a correction value based on the error.
5. **Motor Control:** The correction is applied to the left and right motor speeds to keep the robot centered on the line.

```
error    = position - 3500
correction = Kp * error + Ki * integral + Kd * derivative
leftSpeed  = baseSpeed + correction
rightSpeed = baseSpeed - correction
```

---

## 💻 Installation & Setup

### 1. Install Arduino IDE
Download and install the [Arduino IDE](https://www.arduino.cc/en/software).

### 2. Select Board
- Go to **Tools → Board → Arduino AVR Boards → Arduino Nano**
- Set **Processor** to `ATmega328P` (or `ATmega328P (Old Bootloader)` for some clones)
- Select the correct **Port**

### 3. Upload Code
- Clone this repository:
  ```bash
  git clone https://github.com/your-username/your-lfr-repo.git
  ```
- Open `LFR_Nano_8Channel.ino` in the Arduino IDE
- Click **Upload**

---

## 🎯 Calibration

Calibration is required so the robot can distinguish the line from the background.

1. Power on the robot.
2. Press the **calibration button** and move the robot sideways across the line and the background for about 5 seconds.
3. The LED blinks when calibration is complete.
4. The min/max values for each sensor are stored in memory.

> Tip: Calibrate under the same lighting conditions you will run the robot in.

---

## ⚙️ Tuning Parameters

Adjust these values in the code to suit your robot:

| Parameter | Description | Typical Value |
|-----------|-------------|---------------|
| `Kp` | Proportional gain | 0.05 – 0.2 |
| `Ki` | Integral gain | 0 – 0.001 |
| `Kd` | Derivative gain | 0.5 – 2.0 |
| `baseSpeed` | Base motor speed (0–255) | 120 – 200 |
| `maxSpeed` | Maximum motor speed (0–255) | 200 – 255 |

### PID Tuning Tips
- Start with `Ki = 0` and `Kd = 0`.
- Increase `Kp` until the robot oscillates around the line, then reduce it slightly.
- Add `Kd` to reduce oscillation.
- Add a small `Ki` only if the robot consistently drifts to one side.

---

## 📁 Project Structure

```
LFR-Nano-8Channel/
│
├── LFR_Nano_8Channel.ino   # Main Arduino sketch
├── README.md               # Project documentation
├── docs/
│   ├── wiring_diagram.png  # Wiring diagram (optional)
│   └── robot_photo.jpg     # Robot photo (optional)
└── LICENSE
```

---

## 💡 Sample Code Snippet

```cpp
#define NUM_SENSORS 8
const uint8_t sensorPins[NUM_SENSORS] = {A0, A1, A2, A3, A4, A5, A6, A7};

const uint8_t ENA = 5, IN1 = 7, IN2 = 8;
const uint8_t ENB = 6, IN3 = 9, IN4 = 10;

float Kp = 0.1, Ki = 0.0, Kd = 1.0;
int baseSpeed = 150, maxSpeed = 255;

int sensorMin[NUM_SENSORS], sensorMax[NUM_SENSORS];
float lastError = 0, integral = 0;

void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(2, INPUT_PULLUP);   // Calibration button
  pinMode(13, OUTPUT);        // Status LED
  // calibrateSensors();      // Run calibration routine
}

void loop() {
  int position = readLinePosition();   // 0 – 7000
  int error = position - 3500;

  integral += error;
  int derivative = error - lastError;
  lastError = error;

  int correction = Kp * error + Ki * integral + Kd * derivative;

  int leftSpeed  = constrain(baseSpeed + correction, 0, maxSpeed);
  int rightSpeed = constrain(baseSpeed - correction, 0, maxSpeed);

  setMotors(leftSpeed, rightSpeed);
}
```

> The full sketch with calibration and helper functions is available in `LFR_Nano_8Channel.ino`.

---

## 🛠️ Troubleshooting

| Problem | Possible Cause | Solution |
|---------|----------------|----------|
| Robot doesn't move | Low battery or wiring error | Check battery and motor driver connections |
| Robot wobbles | Kp too high | Reduce Kp, increase Kd |
| Robot overshoots turns | Kd too low | Increase Kd |
| Robot loses line on curves | baseSpeed too high | Reduce baseSpeed |
| Sensors read incorrectly | Poor calibration or lighting | Recalibrate in the operating environment |
| Motors run in reverse | Motor wires swapped | Swap motor terminal wires or invert logic in code |
| Nano not detected | Driver/cable issue | Install CH340 driver for clone boards |

---

## 🚀 Future Improvements

- [ ] Add Bluetooth tuning via HC-05
- [ ] Add obstacle detection with an ultrasonic sensor
- [ ] Implement junction and intersection handling
- [ ] Add speed profiles for straight and curved sections
- [ ] Upgrade to Arduino Mega or ESP32 for more processing power

---

## 📜 License

This project is licensed under the **MIT License** – see the [LICENSE](LICENSE) file for details.

---

## 🙌 Contributing

Contributions are welcome!

1. Fork the repository
2. Create a feature branch (`git checkout -b feature/your-feature`)
3. Commit your changes (`git commit -m "Add your feature"`)
4. Push to the branch (`git push origin feature/your-feature`)
5. Open a Pull Request
