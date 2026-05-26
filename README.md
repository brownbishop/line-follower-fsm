# line-fsm

A lightweight, header-only C++ finite-state machine for line-following robots. It reads a sensor array, runs a PID controller, and switches between states to handle edge cases like wide lines, no line, double lines, and intersections.

## Features

- **PID control** with configurable `kp`, `kd`, and `base_velocity`
- **State machine** for handling tricky track conditions
- **History tracking** of recent states and errors to recover from lost line
- **Header-only** — just include `line_follower_fsm.h`
- **No heap** — fixed-size ring buffers, suitable for embedded/Arduino

## Quick Start

### 1. Provide callbacks

The FSM needs three functions:

```cpp
void read_sensors(int values[8]);      // fill with sensor readings (0 or 1)
void left_motor_pwm(int speed);         // set left motor speed
void right_motor_pwm(int speed);        // set right motor speed
```

### 2. Instantiate and run

```cpp
#include "line-fsm.h"

FSM<8, 4> fsm(0.5f, 1.0f, 100.0f,
              read_sensors, left_motor_pwm, right_motor_pwm);

void loop() {
    fsm.update();  // reads sensors, computes PID, sets motors
}
```

**Template parameters:**
- `N` — number of sensors
- `LINE_MAX_WIDTH` — maximum expected line width in sensor pixels

**Constructor parameters:**
- `kp` — proportional gain
- `kd` — derivative gain
- `base_velocity` — base motor speed when centered on the line
- `read_sensors` — callback to read the sensor array
- `left_motor_pwm` — callback to set left motor
- `right_motor_pwm` — callback to set right motor

### 3. Optional compile-time overrides

```cpp
#define FSM_SENSORS 8    // sensor array size (must match template N)
#define HISTORY_LEN 10  // history buffer length for recovery
#include "line-fsm.h"
```

## States

| State      | Behavior                                                        |
|------------|-----------------------------------------------------------------|
| `NORMAL`   | PID drives motors: `base_velocity ± PID output`                 |
| `WIDE_L`   | Wide line touching left edge → PID (same as NORMAL)             |
| `WIDE_R`   | Wide line touching right edge → PID (same as NORMAL)            |
| `ALL_LINE` | All sensors see line → hold previous motor velocities           |
| `TOO_WIDE` | Line wider than expected → hold previous motor velocities     |
| `TWO_LINES`| Two separate lines detected → hold previous motor velocities    |
| `NO_LINE`  | Line lost → search history and pivot to reacquire               |

## Tuning

Adjust the constructor arguments:

- **`kp`** — higher = sharper turns, more oscillation
- **`kd`** — higher = damps oscillation, can cause noise sensitivity
- **`base_velocity`** — cruise speed when on the line

## Testing

A self-contained test suite is included:

```bash
g++ -std=c++17 -o test_line_fsm test_line_fsm.cpp && ./test_line_fsm
```

## License

MIT
