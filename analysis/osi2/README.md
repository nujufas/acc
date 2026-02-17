# OSI2 - Vehicle Control with ACC

External vehicle control demonstration using OSI for perception and UDP for control commands.

## Overview

This setup demonstrates **bidirectional communication** between esmini and a Python controller:

1. **Perception (OSI):** esmini sends sensor data via OSI messages (UDP port 48198)
2. **Control (UDPDriver):** Python sends control commands back to esmini (UDP port 53995)

## Architecture

```
┌─────────────────┐
│    esmini       │
│  Simulation     │
└────┬────────┬───┘
     │        │
     │ OSI    │ Control
     │ 48198  │ 53995
     ▼        ▲
┌────────────────┐
│ Python ACC     │
│ Controller     │
└────────────────┘
```

## Files

- `vehicle_controller.py` - ACC logic with OSI receiver and UDP control sender
- `acc_scenario.xosc` - Two-vehicle scenario (Ego with UDP control, Target at constant speed)
- `run_acc_test.sh` - Automated test launcher
- `osi_receiver.py` - Original receive-only version (from osi/)
- `osi3/` - OSI protobuf definitions

## Control Protocol

The UDPDriver accepts control messages with this structure:

```python
struct.pack(
    'iiiiddddB',
    version,        # Protocol version (1)
    mode,           # Input mode (1 = driver input)
    object_id,      # Vehicle ID (0 for first vehicle)
    frame_nr,       # Frame counter
    throttle,       # 0.0 to 1.0
    brake,          # 0.0 to 1.0
    clutch,         # 0.0 to 1.0 (not used)
    steering,       # -1.0 to 1.0
    handbrake       # 0 or 1
)
```

## ACC Algorithm

Simple Adaptive Cruise Control logic:

### Cruise Mode (No Lead Vehicle)
- Accelerate if below target speed (20 m/s = 72 km/h)
- Coast/brake if above target speed

### Following Mode (Lead Vehicle Detected)
- **Safe Distance:** Time gap of 2 seconds + minimum 10 meters
- **Too Close:** Apply brakes proportional to distance error
- **Optimal Range:** Match lead vehicle speed
- **Far Enough:** Accelerate toward target speed

### Control Law
```python
desired_distance = max(10.0, ego_speed * 2.0)
distance_error = actual_distance - desired_distance

if distance_error < 0:    # Too close
    brake = f(distance_error, relative_speed)
elif distance_error > 10:  # Far enough
    throttle = min(target_speed, lead_speed)
```

## Usage

### Method 1: Automated Test
```bash
./run_acc_test.sh
```

### Method 2: Manual Execution

Terminal 1 - Start Controller:
```bash
python3 vehicle_controller.py
```

Terminal 2 - Start esmini:
```bash
../../esmini/bin/esmini --window 60 60 800 400 \
                         --osc acc_scenario.xosc \
                         --osi_receiver_ip 127.0.0.1
```

## Parameters

Modify these in `vehicle_controller.py`:

```python
TARGET_SPEED = 20.0      # m/s (72 km/h)
SAFE_TIME_GAP = 2.0      # seconds
MIN_DISTANCE = 10.0      # meters
```

Or in `acc_scenario.xosc`:

```xml
<ParameterDeclaration name="EgoStartS" value="20"/>      <!-- Ego start position -->
<ParameterDeclaration name="TargetStartS" value="80"/>   <!-- Target start position -->
<ParameterDeclaration name="TargetSpeed" value="54"/>    <!-- Target speed km/h -->
```

## Expected Behavior

The test scenario includes dynamic speed variations for the lead vehicle to thoroughly test ACC behavior:

1. **Initial Phase (0-10s):** Ego accelerates from standstill, target cruises at 15 m/s (54 km/h)
2. **Deceleration Test (10-20s):** Target decelerates to 10 m/s (36 km/h) - ACC must brake to maintain gap
3. **Acceleration Test (20-35s):** Target accelerates to 20 m/s (72 km/h) - ACC must increase speed
4. **Speed Matching (35-50s):** Target moderates to 15 m/s (54 km/h) - ACC adjusts to match
5. **Emergency Brake Test (50-60s):** Target brakes to 8 m/s (29 km/h) - ACC must respond quickly

## Output Example

```
[0142] t=7.100s | Ego: x=  98.5m v=17.23m/s (62.0km/h) | Lead: x= 138.2m v=15.00m/s dist= 39.7m | Ctrl: T=0.00 B=0.15
```

Decoding:
- Message #142 at simulation time 7.1 seconds
- Ego at 98.5m traveling 62 km/h
- Lead vehicle at 138.2m traveling 54 km/h
- Distance: 39.7 meters
- Control: No throttle, 15% brake

## Troubleshooting

### Vehicle doesn't move
- Ensure controller starts BEFORE esmini
- Check that port 53995 is not blocked
- Verify UDPDriverController is activated in scenario

### No OSI data received
- Controller must bind to port 48198 before esmini starts
- Check `--osi_receiver_ip 127.0.0.1` flag is present

### Erratic control behavior
- Adjust ACC parameters (time gap, gains)
- Increase simulation timestep for more frequent updates
- Check for packet loss with `tcpdump -i lo port 53995`

## Next Steps

Enhance the controller with:
- **Better ACC logic:** PID controller, predictive control
- **Lane keeping:** Use lateral position from OSI
- **Cut-in handling:** React to vehicles changing lanes
- **Emergency braking:** Detect rapid deceleration
- **Data logging:** Record OSI and control data for analysis
- **Visualization:** Real-time plots of distance, speed, control
