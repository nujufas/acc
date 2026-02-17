# OSI Communication Test

Simple test setup for OSI (Open Simulation Interface) communication between esmini and Python.

## Setup

1. Install required Python package:
   ```bash
   pip install protobuf==3.20.2
   ```

## Files

- `osi_receiver.py` - Python script to receive and parse OSI messages
- `simple_scenario.xosc` - Minimal OpenSCENARIO file with one vehicle
- `run_test.sh` - Automated test script
- `osi3/` - OSI protobuf definitions (copied from esmini)

## Usage

### Automated Test
```bash
./run_test.sh
```

### Manual Test

1. Start the OSI receiver:
   ```bash
   python3 osi_receiver.py
   ```

2. In another terminal, start esmini:
   ```bash
   ../../esmini/bin/esmini --headless --osc simple_scenario.xosc --osi_receiver_ip 127.0.0.1
   ```

### With Visualization
```bash
python3 osi_receiver.py &
../../esmini/bin/esmini --window 60 60 800 400 --osc simple_scenario.xosc --osi_receiver_ip 127.0.0.1
```

## OSI Message Details

The receiver will display:
- Message timestamp
- Number of moving objects
- For each object:
  - Object ID
  - Position (x, y, z)
  - Orientation (yaw, pitch, roll)
  - Velocity (x, y, z)

## Next Steps

This basic setup can be extended to:
- Implement ACC (Adaptive Cruise Control) logic
- Add multiple vehicles
- Process sensor data
- Log OSI data for analysis
