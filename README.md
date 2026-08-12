# PIDMotorSpeedControl

A DC motor speed control system based on ESP32-S3 and PID regulation.

The desired motor speed is set using two buttons, while a rotary encoder connected to the motor shaft measures the actual speed. The PID controller automatically adjusts the PWM duty cycle to maintain the selected RPM.

## Components

- ESP32-S3
- DC geared motor
- Rotary encoder
- ST2N2222A NPN transistor
- 220 Ω resistor
- Flyback diode
- 2 push button modules
- 4×AA battery pack (~6.3 V)
- Breadboard and jumper wires

## Connections

### Buttons

| Button | Pin | ESP32-S3 |
|---|---|---|
| RPM + | VCC | 3.3V |
| RPM + | OUT | GPIO4 |
| RPM + | GND | GND |
| RPM - | VCC | 3.3V |
| RPM - | OUT | GPIO5 |
| RPM - | GND | GND |

### Encoder

| Encoder | ESP32-S3 |
|---|---|
| VCC | 3.3V |
| S1 | GPIO6 |
| S2 | GPIO7 |
| KEY | Not connected |
| GND | GND |

The encoder was measured to provide approximately:

```text
84 counts/revolution
```

### Motor

The motor is controlled using an ST2N2222A NPN transistor.

```text
ESP32 GPIO18
      |
     220Ω
      |
     Base
   ST2N2222A
     C   E
     |   |
   Motor GND
     |
   +6.3V
```

A flyback diode is connected in parallel with the motor to protect the transistor from inductive voltage spikes.

The ESP32 and battery pack must have a **common GND**.

## Operation

Two buttons are used to change the desired motor speed:

- `+` increases the target speed by 10 RPM
- `-` decreases the target speed by 10 RPM

Available target range:

```text
70–120 RPM
```

The encoder measures the actual motor speed.

The PID controller calculates the error:

```text
Error = Setpoint - Current RPM
```

and adjusts the motor PWM duty cycle to keep the actual speed close to the requested speed.

## PWM Configuration

```text
PWM GPIO:       GPIO18
PWM frequency:  5 kHz
Resolution:     10 bit
PWM range:      65–100%
```

During initial testing, the approximate relationship between PWM and motor speed was:

| PWM | Motor speed |
|---:|---:|
| 70% | ~68 RPM |
| 80% | ~92 RPM |
| 90% | ~117 RPM |
| 100% | ~175 RPM |

The motor required approximately 70% PWM to rotate reliably with the encoder mechanically connected.

## PID Configuration

The final selected PID coefficients:

```text
Kp = 0.35
Ki = 0.15
Kd = 0.00
```

PID update period:

```text
500 ms
```

The derivative component was left at zero because the mechanical encoder produces discrete RPM measurements and the D component could amplify measurement noise.

## Results

Example output for a target speed of 90 RPM:

```text
I PID_MOTOR: SP: 90 | PV: 87.1 | Error: 2.9 | PWM: 78.9%
I PID_MOTOR: SP: 90 | PV: 91.4 | Error: -1.4 | PWM: 77.2%
I PID_MOTOR: SP: 90 | PV: 90.0 | Error: 0.0 | PWM: 77.8%
I PID_MOTOR: SP: 90 | PV: 88.6 | Error: 1.4 | PWM: 78.2%
I PID_MOTOR: SP: 90 | PV: 90.0 | Error: 0.0 | PWM: 77.8%
```

Example response after changing the target from 90 RPM to 110 RPM:

```text
I PID_MOTOR: SP: 110 | PV: 88.6 | Error: 21.4 | PWM: 86.8%
I PID_MOTOR: SP: 110 | PV: 104.3 | Error: 5.7 | PWM: 81.7%
I PID_MOTOR: SP: 110 | PV: 105.7 | Error: 4.3 | PWM: 85.1%
I PID_MOTOR: SP: 110 | PV: 108.6 | Error: 1.4 | PWM: 86.8%
I PID_MOTOR: SP: 110 | PV: 110.0 | Error: 0.0 | PWM: 87.4%
```

The controller successfully changes the PWM duty cycle according to the speed error and maintains the motor speed close to the selected setpoint.

Small RPM fluctuations are caused partly by the limited resolution of the mechanical rotary encoder and the 500 ms measurement interval.

## Project Structure

```text
PIDMotorSpeedControl/
├── CMakeLists.txt
├── sdkconfig
└── main/
    ├── CMakeLists.txt
    └── main.c
```

## Framework

- ESP-IDF
- FreeRTOS
- LEDC PWM
- GPIO interrupts
