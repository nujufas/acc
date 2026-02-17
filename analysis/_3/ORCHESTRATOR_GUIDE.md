# ACC System Orchestrator Guide

## Overview

The orchestrator provides centralized management of the ACC system, coordinating:
- **esmini simulator** - OpenSCENARIO player with 3D visualization
- **ACC application** - Independent control algorithm
- **Data monitoring** - Real-time OSI data parsing
- **Data logging** - CSV output for analysis

## Architecture

```
┌─────────────────────────────────────────────────────────┐
│                    Orchestrator                         │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────┐ │
│  │   Process    │  │     Data     │  │     Data     │ │
│  │   Manager    │  │   Monitor    │  │    Logger    │ │
│  └──────────────┘  └──────────────┘  └──────────────┘ │
└─────────────────────────────────────────────────────────┘
         │                    │                    │
         │                    │                    │
    ┌────▼─────┐         ┌───▼────┐          ┌────▼─────┐
    │  esmini  │◄──UDP──►│  ACC   │          │ CSV Log  │
    │ Simulator│  48198  │  App   │          │  File    │
    └──────────┘  53995  └────────┘          └──────────┘
```

## Features

### 1. Process Management
- **Automatic startup sequence** - Starts components in correct order
- **Health monitoring** - Detects if processes crash
- **Graceful shutdown** - Proper cleanup on exit

### 2. Data Monitoring
- **Real-time OSI parsing** - Extracts vehicle states from groundtruth
- **Packet loss detection** - Monitors communication quality
- **Live status display** - Console output every 2 seconds

### 3. Data Logging
- **CSV output** - Timestamped log files in `logs/` directory
- **Comprehensive data** - Positions, speeds, distances, lane IDs
- **Post-analysis** - Import into Python/Excel for visualization

### 4. Control Interface
- **Duration control** - Run for specified time or continuous
- **Interrupt handling** - Clean Ctrl+C shutdown
- **Status reporting** - Final statistics on exit

## Usage

### Quick Start

**Continuous monitoring:**
```bash
./run_orchestrated.sh
```
Press Ctrl+C to stop.

**20-second test:**
```bash
./run_test_20s.sh
```
Automatically stops after 20 seconds.

**Custom duration:**
```bash
python3 orchestrator.py --duration 30
```

**No logging (monitoring only):**
```bash
python3 orchestrator.py --no-logging
```

### Console Output

```
============================================================
ACC System Orchestrator Starting
============================================================
[Monitor] Listening on UDP port 48198
[ACC] Starting: python3 acc_application.py
[ACC] Started with PID: 12345
[esmini] Starting: ../../esmini/bin/esmini --window ...
[esmini] Started with PID: 12346
[Logger] Writing to: logs/acc_test_20260217_143022.csv
============================================================
All components started successfully
============================================================

Monitoring (Ctrl+C to stop)...
------------------------------------------------------------
t=  0.51s  Ego:   3.6 km/h (lane 0)  Target:  30.0 km/h (lane 0)  Dist:  83.4m
t=  2.56s  Ego:  24.2 km/h (lane 0)  Target:  30.0 km/h (lane 0)  Dist:  85.7m
t=  4.61s  Ego:  49.1 km/h (lane 0)  Target:  30.0 km/h (lane 1)  Dist:  88.2m
  [Stats] Packets: 50, Lost: 0 (0.0%)
t=  6.67s  Ego:  73.8 km/h (lane 0)  Target:  30.0 km/h (lane 1)  Dist:  90.5m
t=  8.72s  Ego:  98.5 km/h (lane 0)  Target:  30.0 km/h (lane 0)  Dist:  92.8m
...

============================================================
Stopping ACC System
============================================================
[esmini] Stopping (PID: 12346)...
[ACC] Stopping (PID: 12345)...
[Logger] Log file closed
All components stopped

============================================================
Final Statistics
============================================================
ACC uptime: 20.3s
esmini uptime: 18.2s
Packets received: 1015
Packets lost: 2
```

## Log File Format

CSV files saved to `logs/acc_test_YYYYMMDD_HHMMSS.csv`:

| Column | Description |
|--------|-------------|
| sim_time | Simulation timestamp (s) |
| ego_x, ego_y | Ego vehicle position (m) |
| ego_speed | Ego speed (m/s) |
| ego_heading | Ego heading (rad) |
| ego_lane | Ego lane ID |
| target_x, target_y | Target vehicle position (m) |
| target_speed | Target speed (m/s) |
| target_heading | Target heading (rad) |
| target_lane | Target lane ID |
| distance | Inter-vehicle distance (m) |
| relative_speed | Target speed - ego speed (m/s) |

## Post-Processing Example

```python
import pandas as pd
import matplotlib.pyplot as plt

# Load log file
df = pd.read_csv('logs/acc_test_20260217_143022.csv')

# Convert speeds to km/h
df['ego_kmh'] = df['ego_speed'] * 3.6
df['target_kmh'] = df['target_speed'] * 3.6

# Plot speed profile
plt.figure(figsize=(12, 6))
plt.plot(df['sim_time'], df['ego_kmh'], label='Ego Speed')
plt.plot(df['sim_time'], df['target_kmh'], label='Target Speed')
plt.xlabel('Time (s)')
plt.ylabel('Speed (km/h)')
plt.legend()
plt.grid(True)
plt.savefig('speed_profile.png')

# Plot distance
plt.figure(figsize=(12, 6))
plt.plot(df['sim_time'], df['distance'])
plt.xlabel('Time (s)')
plt.ylabel('Distance (m)')
plt.title('Inter-Vehicle Distance')
plt.grid(True)
plt.savefig('distance_profile.png')
```

## Components

### ProcessManager
Manages subprocess lifecycle:
- `start()` - Launch process
- `stop()` - Graceful shutdown (SIGINT → SIGKILL)
- `is_running()` - Check status
- `uptime()` - Get runtime

### DataMonitor
Monitors OSI data stream:
- Listens on UDP port 48198
- Parses OSI GroundTruth messages
- Extracts vehicle states
- Detects packet loss

### DataLogger
Logs data to CSV:
- Creates timestamped files
- Writes all vehicle data
- Calculates derived values (distance, relative speed)

### Orchestrator
Main controller:
- Coordinates all components
- Enforces startup sequence
- Monitors health
- Handles shutdown

## Troubleshooting

### Issue: "Address already in use"
**Cause**: Previous test didn't clean up properly  
**Solution**:
```bash
# Find and kill processes
pkill -f esmini
pkill -f acc_application
# Wait 2 seconds, then retry
```

### Issue: No log files created
**Cause**: Using `--no-logging` flag  
**Solution**: Remove flag or check `logs/` directory permissions

### Issue: "OSI not available" warning
**Cause**: Protobuf not installed  
**Solution**:
```bash
pip3 install --user protobuf
```
Note: Monitoring continues but with limited data

### Issue: Processes start but no data
**Cause**: Startup timing issue  
**Solution**: Orchestrator handles this automatically with proper delays

## Comparison with Manual Execution

| Aspect | Manual (`test_ipc.sh`) | Orchestrator |
|--------|----------------------|--------------|
| **Setup** | Two terminals needed | Single command |
| **Monitoring** | Console output only | Real-time parsing + logging |
| **Data** | Lost after test | Saved to CSV |
| **Control** | Manual timing | Automatic sequencing |
| **Health** | No monitoring | Crash detection |
| **Analysis** | Manual log review | Structured CSV output |

## Advanced Usage

### Custom Test Scenarios

```python
from orchestrator import Orchestrator

# Create custom orchestrator
orch = Orchestrator()

# Modify esmini command
orch.esmini_manager.command.extend(['--disable_controllers'])

# Start and run
orch.start()
orch.monitor_loop(duration=60)
orch.stop()
```

### External Control

```python
import socket
import struct

# Send custom commands to ACC
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# Override speed command
heading = 0.0
speed = 25.0  # m/s
wheel_angle = 0.0
dead_reckon = 0

command = struct.pack('fffi', heading, speed, wheel_angle, dead_reckon)
sock.sendto(command, ('127.0.0.1', 53995))
```

## Next Steps

1. **Analyze logs** - Import CSV files into analysis tools
2. **Tune parameters** - Adjust ACC gains based on logged behavior
3. **Compare tests** - Run multiple scenarios and compare results
4. **Automated testing** - Create test suite with various scenarios
5. **CI/CD integration** - Add orchestrator to automated test pipeline

## Benefits

✅ **Simplified operation** - One command starts everything  
✅ **Data persistence** - All tests logged automatically  
✅ **Reproducibility** - Same conditions every time  
✅ **Health monitoring** - Detects failures immediately  
✅ **Easy analysis** - CSV format for post-processing  
✅ **Production-ready** - Foundation for CI/CD integration  

---
*For IPC architecture details, see [ipc-transition-guide.html](../ipc-transition-guide.html)*  
*For basic usage, see [README.md](README.md)*
