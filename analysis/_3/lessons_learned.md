# Lessons Learned: IPC-based ACC Implementation

## Overview
This document captures key lessons learned while implementing and debugging an independent IPC-based Adaptive Cruise Control (ACC) system using esmini simulator and UDP communication.

## Critical Issues and Solutions

### 1. Port Conflict Between Multiple UDP Receivers

**Problem:**
- Both the orchestrator's DataMonitor and the ACC application attempted to bind to UDP port 48190
- Only one process can bind to a UDP port at a time
- Symptom: ACC application couldn't receive OSI data, DataMonitor reported 0 packets received

**Solution:**
- Disabled the orchestrator's DataMonitor since ACC application needs direct access to OSI data
- Alternative approaches: Use `SO_REUSEPORT`, or have DataMonitor forward data to ACC app

**Lesson:**
> When designing IPC architectures, carefully plan which process owns each communication channel. Avoid having multiple processes compete for the same network resources.

### 2. OSI UDP Transmission Requires Explicit Enablement

**Problem:**
- Initially used only `--osi_receiver_ip 127.0.0.1` flag
- esmini didn't send any OSI UDP data despite the flag being set
- Confusion about purpose of `--osi_file` flag (thought it was only for saving to disk)

**Solution:**
- Must include `--osi_file` flag (even without filename parameter) to enable OSI subsystem
- Correct esmini command:
  ```bash
  esmini --osc scenario.xosc --osi_receiver_ip 127.0.0.1 --osi_file
  ```

**Lesson:**
> Read documentation carefully. The `--osi_file` flag serves dual purpose:
> 1. Enables OSI subsystem and UDP transmission
> 2. Optionally saves OSI data to disk (when filename provided)

### 3. UDPDriverController Message Format

**Problem:**
- Initially sent messages without proper header: `struct.pack('fffi', heading, speed, wheel_angle, dead_reckon)`
- esmini silently ignored malformed messages
- No error messages to indicate format issues

**Solution:**
- UDPDriverController requires specific message format with header fields:
  ```python
  struct.pack('iiiidddB', 
      version,      # int: message format version (1)
      mode,         # int: input mode (1=driverInput, 2=stateXYZHPR, 3=stateXYH, 4=stateH)
      object_id,    # int: vehicle ID (0 for ego)
      frame_nr,     # int: frame number (0 is acceptable)
      heading,      # double: heading in radians
      speed,        # double: speed in m/s
      wheel_angle,  # double: wheel angle in radians
      dead_reckon   # byte: dead reckoning flag (1=enabled)
  )
  ```

**Reference:**
- Found correct format in `esmini/scripts/udp_driver/testUDPDriver-minimalistic-example.py`
- Format documented in `esmini/EnvironmentSimulator/Modules/Controllers/ControllerUDPDriver.hpp`

**Lesson:**
> Always examine working examples from the framework you're using. Protocol formats must match exactly - there's no room for approximation.

### 4. Bootstrap Command Requirement (Chicken-and-Egg Problem)

**Problem:**
- ACC application waits for OSI data before calculating control commands
- esmini waits for control commands before sending OSI data
- Result: Both processes block indefinitely

**Root Cause:**
- UDPDriverController operates in "on-demand" mode
- Simulation only advances when external commands are received
- OSI data only sent during active simulation steps

**Solution:**
- ACC application must send an initial bootstrap command on startup:
  ```python
  # Send initial command to trigger esmini
  ipc.send_vehicle_state(current_heading=0.0, current_speed=0.0)
  time.sleep(0.1)  # Give esmini time to process
  
  # Now wait for OSI data
  gt = ipc.receive_osi_data()
  ```

**Lesson:**
> In controller-driven simulations, the external controller must initiate the communication cycle. Don't assume the simulator will send data first.

### 5. OSI Port is Hardcoded

**Problem:**
- Attempted to configure OSI port using `--osi_receiver_port` flag
- esmini reported: "Unknown option: --osi_receiver_port"
- Port 48198 was initially used based on assumption it could be configured

**Solution:**
- OSI UDP port is hardcoded to **48190** in esmini
- No command-line option to change it
- Must use port 48190 for all OSI UDP reception

**Command:**
```bash
# Correct - no port specification needed
esmini --osi_receiver_ip 127.0.0.1 --osi_file

# Incorrect - this flag doesn't exist
esmini --osi_receiver_ip 127.0.0.1 --osi_receiver_port 48190
```

**Lesson:**
> Verify framework capabilities before designing system architecture. Don't assume configurability - check documentation and source code.

### 6. Controller Modes: Override vs Additive

**Context:**
- analysis/2 used ExternalController with Python ctypes integration
- analysis/3 used UDPDriverController with full IPC separation

**Findings:**
- **ExternalController (analysis/2):**
  - `mode="override"`: Vehicle didn't move (position stuck at 20.0)
  - `mode="additive"`: Vehicle moved correctly, ACC controlled speed
  - Issue: In override mode, external controller must update ALL vehicle state

- **UDPDriverController (analysis/3):**
  - `mode="override"`: Works correctly with partial state updates
  - Only longitudinal control needed (heading + speed)
  - Dead reckoning handles position propagation

**Lesson:**
> Different controller types have different behavior for the same mode names. UDPDriverController with dead reckoning is more suitable for control-only applications (don't need to manage full vehicle kinematics).

### 7. Subprocess Output Debugging

**Problem:**
- ACC application running as subprocess in orchestrator
- No stdout/stderr visible in terminal
- Difficult to debug whether application was receiving data

**Debugging Techniques:**
1. **Check OSI file creation:**
   ```bash
   ls -lh ground_truth.osi  # Should have non-zero size
   wc -l ground_truth.osi   # Count frames recorded
   ```

2. **Visual verification:**
   - Watch esmini visualization window
   - Observe if ego vehicle (white car) moves

3. **Log file size monitoring:**
   - Even empty CSV logs reveal if logger was active
   - 135 bytes = header only (no data logged)

4. **Direct output capture:**
   ```bash
   python3 acc_application.py > acc_output.txt 2>&1 &
   ```

**Lesson:**
> Build observability into your system from the start. Don't rely solely on console output when processes run as daemons or subprocesses. Use:
> - Log files
> - Status files
> - Metrics endpoints
> - Visual indicators

### 8. Timing and Process Management

**Issue:**
- Orchestrator reported "uptime: 0.0s" despite 20-second test duration
- Timing calculation bugs in ProcessManager class

**Not Critical:**
- Core functionality worked (OSI data exchanged, 2916 frames recorded)
- Timing display was cosmetic issue

**Lesson:**
> Focus on core functionality first. Monitoring/reporting features can have bugs without breaking the actual system. Validate functionality through multiple methods, not just dashboard metrics.

## Verification Checklist

When implementing similar IPC systems, verify:

- [ ] Only one process binds to each UDP port
- [ ] Correct command-line flags for framework features
- [ ] Message formats match framework expectations exactly
- [ ] Bootstrap/initialization sequence handles chicken-and-egg scenarios
- [ ] Non-configurable parameters (like ports) documented
- [ ] Logging/observability works independently of console output
- [ ] Visual/file-based verification methods available
- [ ] Example code from framework matches your usage

## Architecture Insights

### Successful IPC Pattern

```
┌─────────────────┐                    ┌──────────────┐
│  ACC App        │                    │   esmini     │
│  (Python)       │                    │  (C++)       │
├─────────────────┤                    ├──────────────┤
│ 1. Send initial │───UDP 53995────────>│ UDPDriver    │
│    command      │    (bootstrap)     │ Controller   │
│                 │                    │              │
│ 2. Wait for OSI │<───UDP 48190───────│ OSI Sender   │
│    data         │    (groundtruth)   │              │
│                 │                    │              │
│ 3. Calculate    │                    │              │
│    ACC control  │                    │              │
│                 │                    │              │
│ 4. Send state   │───UDP 53995────────>│ Process cmd  │
│    command      │    (heading+speed) │ Update sim   │
│                 │                    │              │
│ 5. Loop to #2   │                    │              │
└─────────────────┘                    └──────────────┘
```

### Key Parameters

| Parameter | Value | Configurable? | Notes |
|-----------|-------|---------------|-------|
| OSI Port | 48190 | No | Hardcoded in esmini |
| Command Port | 53995 | Yes | Via UDPDriverController properties |
| OSI IP | 127.0.0.1 | Yes | Via `--osi_receiver_ip` |
| Message Version | 1 | No | Protocol version |
| Mode (stateH) | 4 | No | Enum value for heading+speed mode |

## Performance Data

From successful 20-second test run:
- **OSI frames recorded:** 2,916 frames
- **Frame rate:** ~145 Hz (2916 frames / 20 seconds)
- **OSI file size:** 469 KB
- **Average frame size:** ~160 bytes

This demonstrates the system achieved high-frequency data exchange suitable for real-time control applications.

## References

- esmini documentation: `esmini/docs/commands.txt`
- Example scripts: `esmini/scripts/udp_driver/`
- UDPDriverController header: `esmini/EnvironmentSimulator/Modules/Controllers/ControllerUDPDriver.hpp`
- OSI specification: Open Simulation Interface v3.5.0

## Conclusion

The IPC-based ACC system is **fully functional** after resolving:
1. Port conflicts (disabled competing DataMonitor)
2. OSI enablement (added `--osi_file` flag)
3. Message format (added required header fields)
4. Bootstrap sequence (initial command from ACC to esmini)

The system demonstrates successful separation of concerns with ACC logic completely independent from simulator, communicating only via UDP sockets. This architecture enables:
- Independent development and testing of ACC algorithm
- Language independence (Python ACC, C++ simulator)
- Deployment flexibility (processes can run on different machines)
- Clear interface boundaries (OSI for perception, UDP commands for actuation)
