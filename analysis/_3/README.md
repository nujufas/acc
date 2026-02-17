# Analysis 3: IPC-based ACC System

## Overview
This directory contains a fully independent ACC application that communicates with esmini via UDP using IPC mechanisms. The ACC logic is completely separated from the simulator, enabling:
- Independent development and testing
- Language independence (Python ↔ C++)
- Deployment flexibility (local or distributed)
- Clear interface boundaries via standardized protocols

## Architecture
- **Process 1**: ACC application (Python) - Receives OSI data, calculates control, sends commands
- **Process 2**: esmini simulator (C++) - Runs scenario, sends OSI groundtruth via UDP
- **Optional**: Orchestrator - Manages both processes with monitoring and logging

### Communication Flow
```
ACC App                        esmini
   │                              │
   ├──(1) Bootstrap Command───────>│  (UDP port 53995)
   │                              │
   │<─(2) OSI GroundTruth Data────┤  (UDP port 48190, hardcoded)
   │                              │
   ├──(3) Calculate ACC Control   │
   │                              │
   ├──(4) Vehicle State Command───>│  (UDP port 53995)
   │                              │
   └──(5) Loop to step 2          │
```

## Prerequisites

### Required: Python protobuf (for OSI support)
```bash
pip3 install protobuf
```

**Note:** OSI parsing is required for the system to function. The protobuf library must be installed.

## Quick Start

### Method 1: Orchestrated Test (Recommended)
```bash
# 20-second automated test
./run_test_20s.sh

# Or continuous monitoring
./run_orchestrated.sh
```

The orchestrator manages both processes, provides health monitoring, and handles graceful shutdown.

### Method 2: Simple Test
```bash
./test_ipc.sh
```

Starts both processes automatically. Press Ctrl+C to stop.

### Method 3: Manual (Two Terminals)

**Terminal 1** - Start ACC application:
```bash
./run_acc.sh
```

**Terminal 2** - Start esmini (after ACC is ready):
```bash
./run_esmini.sh
```

## Communication Ports
- **Port 48190**: OSI groundtruth data (esmini → ACC app) - **Hardcoded, not configurable**
- **Port 53995**: Vehicle state commands (ACC app → esmini) - Configurable via scenario

## Verification

After running a test, verify functionality:

```bash
# Check OSI trace file was created
ls -lh ground_truth.osi

# Should be 400-500 KB for 20-second test
# Contains ~2,900 frames at ~145 Hz

# Check log files (if using orchestrator)
ls -lh logs/

# View latest CSV log
tail logs/acc_test_*.csv
```

## Files

### Core Application
- `acc_application.py` - Independent ACC application (~320 lines)
  - ACCController: PD control algorithm
  - IPCInterface: UDP socket management
  - OSI parsing and vehicle state extraction

### Scenario
- `xosc/acc-test-ipc.xosc` - OpenSCENARIO with UDPDriverController
- `xodr/straight_500m.xodr` - Road network

### Orchestration
- `orchestrator.py` - Process management, monitoring, and logging (~490 lines)
- `run_orchestrated.sh` - Launch with orchestrator (continuous)
- `run_test_20s.sh` - Automated 20-second test

### Testing
- `test_ipc.sh` - Simple test runner (manual)
- `test_setup.py` - Verify IPC configuration
- `test_osi_receive.py` - Test OSI UDP reception

### Utilities
- `run_esmini.sh` - Start esmini with OSI output
- `run_acc.sh` - Start ACC application standalone

### Documentation
- `README.md` - This file
- `lessons_learned.md` - Critical debugging insights and solutions
- `ORCHESTRATOR_GUIDE.md` - Orchestrator usage and architecture
- `../ipc-transition-guide.html` - Detailed transition from analysis/2

## Troubleshooting

### No OSI data received
1. **Check bootstrap command**: ACC app must send initial command to trigger esmini
2. **Verify OSI enabled**: esmini needs `--osi_file` flag (enables OSI subsystem)
3. **Port conflict**: Only one process can bind to port 48190
4. **Firewall**: Check UDP port 48190 not blocked

### Vehicle not moving
1. **Check message format**: Must include header (version, mode, object_id, frame_nr)
2. **Verify port 53995**: Commands must reach UDPDriverController
3. **OSI trace file**: If file grows, simulation is running
4. **Visual check**: Watch esmini window - white car should move

### Common Issues

**Port already in use:**
```bash
# Kill existing processes
pkill -f "esmini|acc_application"
```

**OSI parsing errors:**
```bash
# Install protobuf
pip3 install protobuf

# Verify OSI module path
ls ../../esmini/scripts/osi3/
```

**Missing esmini binary:**
```bash
# Check esmini installation
ls -lh ../../esmini/bin/esmini
```

## Key Technical Details

### esmini Configuration
```bash
esmini --osc xosc/acc-test-ipc.xosc \
       --osi_receiver_ip 127.0.0.1 \
       --osi_file                      # Enables OSI subsystem + UDP output
```

### UDP Message Format (ACC → esmini)
```python
struct.pack('iiiidddB',
    1,              # version (int)
    4,              # mode: stateH (int)
    0,              # object_id: ego vehicle (int)
    0,              # frame_number (int)
    heading,        # heading in radians (double)
    speed,          # speed in m/s (double)
    wheel_angle,    # steering angle in radians (double)
    1               # dead_reckon enabled (byte)
)
```

### Controller Modes
- `1` = driverInput (throttle, brake, steering)
- `2` = stateXYZHPR (full 6-DOF pose + speed)
- `3` = stateXYH (position + heading + speed)
- `4` = stateH (heading + speed) - **Used by ACC**

## Performance

Measured from 20-second test run:
- **OSI frames**: 2,916 frames
- **Frame rate**: ~145 Hz
- **OSI file size**: 469 KB
- **Latency**: < 10 ms (UDP local)

## Documentation

- `lessons_learned.md` - **Critical debugging insights** (port conflicts, OSI enablement, bootstrap sequence)
- `ORCHESTRATOR_GUIDE.md` - Orchestrator architecture and usage
- `../ipc-transition-guide.html` - Detailed transition from analysis/2 to analysis/3
- `../acc-test-explanation.html` - Original ACC test case explanation

## Next Steps

### Middleware Integration
- Integrate with SOME/IP (CommonAPI)
- Implement service discovery
- Add QoS policies for reliable communication

### Distributed Deployment
- Deploy ACC and esmini on separate machines
- Network configuration and latency compensation
- Fault tolerance and recovery

### Enhanced Features
- Multi-vehicle coordination
- Sensor fusion with camera/radar data
- Machine learning-based ACC controller
