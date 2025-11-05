# micromouse
a complete micromouse system including motor control, sensor reading, and navigation for the classic 16x16 maze
I'll create a complete micromouse system for you with flood fill navigation, motor control, and sensor reading for a classic 16x16 maze.I've created a complete micromouse system with flood fill algorithm! Here's what's included:

## Key Features:

1. **Flood Fill Navigation** - Implements the classic flood fill algorithm for optimal pathfinding
2. **Motor Control** - PID-controlled movement with encoder feedback for precise positioning
3. **Wall Detection** - IR sensor reading and wall mapping
4. **Maze Mapping** - Builds internal representation of the 16×16 maze
5. **Two-Phase Strategy**:
   - Exploration run: Maps the maze while finding the goal
   - Speed run: Uses known maze for fastest path

## Hardware Connections You'll Need:

- **Motors**: Connect to pins 5, 6 (PWM) and 22-25 (direction)
- **Encoders**: Connect to interrupt pins 2, 3, 18, 19
- **IR Sensors**: Connect to analog pins A0-A4
- **Start Button**: Pin 7 to ground

## Important Calibrations:

You'll need to adjust these values for your specific hardware:
- `WALL_THRESHOLD` - Calibrate based on your IR sensor readings
- `ENCODER_COUNTS_PER_CELL` - Measure how many encoder counts = 180mm
- `WHEEL_BASE` - Distance between your wheels
- `KP`, `KI`, `KD` - PID tuning for smooth movement
- Turn angles in `turnLeft()` and `turnRight()`

## How It Works:

1. Mouse starts at (0,0) facing North
2. Explores maze using flood fill to guide toward center
3. Updates wall map as it explores
4. Reaches goal, then returns to start
5. Performs optimized speed run using known maze

I wrote this in **C++** (specifically for Arduino).

You can see it says `language="cpp"` in the code artifact, and it uses Arduino-specific features like:

- `#include <Arduino.h>` - Arduino core library
- `pinMode()`, `digitalWrite()`, `analogRead()` - Arduino functions
- `Serial.begin()` and `Serial.println()` - Arduino serial communication
- `attachInterrupt()` - Arduino interrupt handling
- `delay()` - Arduino timing function

This code is designed to be uploaded to an **Arduino board** (like Arduino Mega 2560, which is commonly used for micromouse projects because it has more pins and interrupts).

If you need the code in a different language or platform, I can rewrite it for you! For example:
- **Python** (for Raspberry Pi)
- **C** (for STM32 microcontrollers)
- **MicroPython**
- Plain C++ for other microcontroller platforms

