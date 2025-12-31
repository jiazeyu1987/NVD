# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is a UR5 robot control system for vein detection applications. The main implementation (`30004_test.py`) resides in the parent directory `D:\vein_detector\`. This `ur/` subdirectory is intended for modular UR robot control components.

## System Architecture

The codebase implements a multi-connection UR5 robot control system using several concurrent communication channels:

### Communication Ports

- **Port 29999 (Dashboard)**: High-level robot control (power on, brake release, popup handling, safety recovery)
- **Port 30003 (URScript Commands)**: Real-time robot motion control
- **Port 30004 (RTDE)**: Real-time data exchange (125Hz) - joint positions, TCP pose, velocities, robot mode, safety status
- **Port 30001 (Error Stream)**: Robot error messages and safety status monitoring
- **Port 54321 (Modbus TCP)**: External displacement sensor communication

### Core Components

1. **DashboardClient** - Socket-based client for Dashboard server commands
2. **ControlCommander** - Sends URScript commands for robot motion, handles reconnection
3. **RobotDataMonitor** - Dual-threaded monitor:
   - `_worker_30004_rtde()`: Receives real-time robot state at 125Hz
   - `_worker_30001_err()`: Monitors robot error messages
4. **SharedContext** - Thread-safe shared state container with locking for robot/sensor data
5. **SensorController** - Modbus TCP client for external laser displacement sensor
6. **URScriptFactory** - Static factory for generating URScript commands

### Data Flow

```
Robot (RTDE 30004/Err 30001) → RobotDataMonitor → SharedContext → UI Update
User Input → ControlCommander → Robot (30003)
Sensor (Modbus 54321) → SensorController → SharedContext → UI Display
```

## Running the Application

```bash
# Install dependencies (from parent directory)
pip install -r requirements.txt

# Run the PyQt6 GUI application
python ../30004_test.py
```

## Coordinate System

The robot uses both base coordinates and tool coordinates:
- TCP pose: `[X(m), Y(m), Z(m), Rx(rad), Ry(rad), Rz(rad)]`
- Joint angles: 6-element list in radians
- Coordinate transforms are handled via `_get_base_velocity()` using Rodrigues' rotation formula

## Safety Features

- Automatic protective stop recovery via `recover_from_protective_stop()`
- Emergency stop functionality via `stopj()` commands
- Physical freedrive button monitoring on DI[16]
- Real-time error monitoring on port 30001

## Development Notes

- The `ur/` directory currently contains only `requirements.txt` and is set up for modular UR control code
- Main implementation (`30004_test.py`) is in the parent directory
- When adding new modules to `ur/`, maintain the threading and socket reconnection patterns from the main codebase
- All socket connections use keep-alive and TCP_NODELAY for real-time performance
- RTDE data is parsed using `struct.unpack()` with format strings defined in `rtde_config`
