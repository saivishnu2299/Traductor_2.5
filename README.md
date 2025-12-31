# Traductor v2.5: ASL Alphabet Translator

## Overview

Traductor is an Arduino-based American Sign Language (ASL) alphabet translator.  
It uses flex sensors attached to a right-hand glove and an Adafruit LSM9DS1 9-DOF accelerometer/gyroscope/magnetometer to recognize ASL finger spelling and translate it into text output over Serial.

The system is fully rule-based and does not use machine learning.

---

## Hardware Requirements

- Arduino-compatible board  
  - Arduino Uno, Mega, Leonardo, or similar  
- 5 flex sensors (one per finger)
- 5 fixed resistors (10k–47k recommended)
- Adafruit LSM9DS1 9-DOF Accel/Mag/Gyro Breakout
- Glove for mounting sensors (right glove)
- Jumper wires

---

## Software Requirements

- Arduino IDE
- Adafruit LSM9DS1 library
- Adafruit Unified Sensor library

---

## Pin Mapping

### Flex Sensors (Analog)

| Finger | Pin |
|------|----|
| Thumb | A0 |
| Index | A1 |
| Middle | A2 |
| Ring | A3 |
| Pinky | A4 |

### LSM9DS1 (I2C)

| IMU Pin | Arduino |
|-------|---------|
| VIN | 5V (or 3.3V if required by breakout) |
| GND | GND |
| SDA | SDA |
| SCL | SCL |

---

## Wiring Instructions

### Flex Sensors

Each flex sensor must be wired as a voltage divider.

For **each finger**:
1. One end of the flex sensor → **5V**
2. Other end of the flex sensor → **Analog pin (A0–A4)**
3. Fixed resistor (10k–47k) from the same analog pin → **GND**

This allows the analog pin to read different voltages as the finger bends.

---

### LSM9DS1 IMU

Connect the IMU using I2C:
- VIN → 5V (or 3.3V)
- GND → GND
- SDA → SDA
- SCL → SCL

---

## Important Note on Arduino Uno

On Arduino Uno:
- **A4 = SDA**
- **A5 = SCL**

Because A4 is used for a flex sensor, this creates a pin conflict when using I2C.

**Recommended solutions**:
- Use Arduino Mega, Leonardo, or Micro  
- Or remap flex sensor pins in the code if using a board with separate I2C pins

---

## Setup

1. Wire the flex sensors and IMU as described above
2. Install the Adafruit LSM9DS1 and Adafruit Unified Sensor libraries
3. Open the Arduino sketch (`Traductor_v2_5.ino`)
4. Upload the code to the Arduino
5. Open the Serial Monitor at **115200 baud**

---

## Calibration

Calibration runs automatically on startup.

During calibration (about 8 seconds):
1. Fully straighten your fingers
2. Fully bend your fingers
3. Repeat several times

The system records minimum and maximum values for each flex sensor and maps them to a 0–100 range.

---

## How It Works

### Flex Sensor Readings

Flex sensor values are normalized from **0 to 100**:

- **≤ 20** → straight finger  
- **20–80** → slightly bent  
- **≥ 80** → bent  

Finger states are smoothed to reduce noise.

---

### Accelerometer Readings

The accelerometer is used to detect motion-based letters.

- Motion is detected when acceleration change exceeds **5.0 m/s²**
- Used for:
  - **J** (motion while in I handshape)
  - **Z** (motion while index finger is extended)

Orientation heuristics are also used for letters such as **G, H, P, Q**.

---

## ASL Fingerspelling Recognition (Right Hand)

The system recognizes letters A–Z using combinations of finger bend states and motion.

Examples:

- **A**: Fist with thumb along the side
- **B**: Fingers straight, thumb tucked
- **C**: Curved hand shape
- **D**: Index straight, others folded
- **E**: Fingers curled inward
- **F**: Index and thumb form a circle
- **I**: Pinky extended
- **J**: Same as I, with motion
- **L**: Index up, thumb out
- **U / V / R**: Index and middle extended (heuristic differences)
- **Z**: Index extended with motion

Some ASL distinctions such as finger crossing or exact thumb placement are approximated due to sensor limitations.

---

## Output

- Recognized letters are printed to the **Serial Monitor**
- Output is debounced to prevent rapid or noisy repeats
- Only stable recognitions are printed

---

## Troubleshooting

If letters are not recognized correctly:

1. Check all wiring connections
2. Ensure the glove fits snugly
3. Re-run calibration
4. Adjust threshold constants in the code:
   - `FLEX_THRESHOLD_LOW`
   - `FLEX_THRESHOLD_HIGH`
   - `ACCEL_THRESHOLD`

---

## License

MIT License

Copyright (c)

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND.
