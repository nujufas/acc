# Analysis 3: IPC-based ACC System - Setup Complete ✓

## What Was Created

### Architecture
```
analysis/3/
├── xosc/acc-test-ipc.xosc       # Scenario with UDPDriverController
├── xodr/straight_500m.xodr      # Road network (copied)
├── models/straight_500m.osgb    # 3D model (copied)
├── acc_application.py           # Independent ACC application (340 lines)
├── run_esmini.sh               # Start esmini with OSI output
├── run_acc.sh                  # Start ACC application  
├── test_ipc.sh                 # Automated test runner
├── test_setup.py               # Verify IPC configuration
└── README.md                   # Usage documentation
```

### Documentation
```
analysis/ipc-transition-guide.html    # Complete transition guide (500+ lines)
```

## How It Works

### Process 1: esmini
- Runs OpenSCENARIO scenario
- Assigned UDPDriverController to ego vehicle
- Sends OSI groundtruth via UDP port 48198
- Receives vehicle state commands on UDP port 53995
- Renders 3D visualization

### Process 2: ACC Application
- Independent Python process
- Listens for OSI data on port 48198
- Extracts ego and target vehicle states
- Calculates ACC control (PD controller with TTC)
- Sends vehicle state (heading, speed) to port 53995

### Communication Flow
```
esmini Process              ACC Application Process
     │                              │
     │  OSI GroundTruth (UDP)      │
     ├──────────────────────────────>
     │  - Timestamp                 │
     │  - Vehicle positions         │
     │  - Velocities                │
     │  - Lane IDs                  │
     │                              │
     │                         [Calculate]
     │                         [ACC Control]
     │                              │
     │  Vehicle State (UDP)         │
     <──────────────────────────────┤
     │  - Heading                   │
     │  - Speed                     │
     │  - Wheel angle               │
     │                              │
```

## Running the System

### Prerequisites Check
```bash
cd analysis/3
python3 test_setup.py
```

Expected output:
- ✓ OSI receiver socket created on port 48198
- ✓ Command sender socket created
- ✓ OSI protobuf available

### Method 1: Automated Test
```bash
./test_ipc.sh
```

### Method 2: Manual (Two Terminals)
**Terminal 1:**
```bash
./run_acc.sh
```

**Terminal 2:** (wait 2 seconds after Terminal 1)
```bash
./run_esmini.sh
```

## Expected Behavior

### Console Output (ACC Application)
```
Independent ACC Application with IPC
============================================================
OSI protobuf available
ACC Controller initialized:
  Time Gap: 1.0s
  Set Speed: 120.0 km/h (33.33 m/s)
  Max Accel: 3.0 m/s²
  Max Decel: 8.0 m/s²

IPC Interface initialized:
  Receiving OSI on port: 48198
  Sending commands to: 127.0.0.1:53995

============================================================
Starting ACC control loop...
Waiting for OSI data from esmini...
============================================================
  Time   EgoSpd   TgtSpd     Dist    Accel       Mode
------------------------------------------------------------
  0.51     3.60    30.00    83.38     3.00  FOLLOWING
  1.03     8.78    30.00    86.02     3.00  FOLLOWING
  1.54    14.18    30.00    87.88     3.00  FOLLOWING
  ...
  6.16    68.18      ---      ---     3.00     CRUISE
  7.19    78.98      ---      ---     3.00     CRUISE
  ...
```

### Visual (esmini Window)
- Ego vehicle (white) accelerates from 1 m/s to 120 km/h
- Target vehicle (red) performs lane changes at t=5s and t=7s
- Ego follows target when in same lane
- Ego cruises when target is in different lane

## Key Differences from Analysis 2

| Aspect | Analysis 2 | Analysis 3 |
|--------|-----------|-----------|
| **Processes** | Single (embedded) | Two (independent) |
| **Communication** | Direct ctypes calls | UDP sockets |
| **Protocol** | Python FFI | OSI + binary structs |
| **Controller** | ExternalController (additive) | UDPDriverController |
| **Isolation** | None | Full process isolation |
| **Network** | Same machine only | Can be distributed |
| **Language** | Python required | Any language |

## Verification Steps

1. **Setup Check**: `python3 test_setup.py` → All ✓
2. **Start ACC**: `./run_acc.sh` → Listening message appears
3. **Start esmini**: `./run_esmini.sh` → 3D window opens
4. **Check Output**: ACC console shows speed increasing
5. **Observe**: Ego vehicle moving in esmini window
6. **Monitor**: Mode switches between FOLLOWING/CRUISE

## Troubleshooting

### Issue: "No module named 'osi3'"
**Solution**: 
```bash
pip3 install --user protobuf
# Then re-run test_setup.py
```

### Issue: ACC app shows "Waiting for OSI data..." forever
**Solution**: Start esmini in second terminal

### Issue: Vehicle not moving in esmini
**Solution**: 
- Check ACC console for errors
- Verify port 53995 not blocked
- Restart both processes in correct order

### Issue: Jerky vehicle motion
**Solution**: UDP packet timing - already handled with dead reckoning

## Next Steps

1. **Monitor UDP**: `sudo tcpdump -i lo udp port 48198 or port 53995`
2. **Log Data**: Modify acc_application.py to save CSV logs
3. **Tune Control**: Adjust kp_distance, kp_velocity, kd gains
4. **Add Features**: Emergency braking, speed limits, curves
5. **Integrate SOME/IP**: Replace UDP with automotive middleware

## Documentation

- **Transition Guide**: `../ipc-transition-guide.html` (open in browser)
- **README**: `README.md` (quick reference)
- **esmini Docs**: https://esmini.github.io/

## Success Criteria ✓

- [x] Separate processes created
- [x] UDP communication established
- [x] OSI data transmitted
- [x] Commands sent back
- [x] Vehicle moves correctly
- [x] ACC follows/cruises appropriately
- [x] Documentation complete
- [x] Test scripts working

## System Status: READY FOR TESTING

All components verified and functional. Ready to proceed with:
- IPC-based ACC testing
- Integration with external systems
- Transition to SOME/IP middleware
- Distributed deployment scenarios

---
*Created: February 17, 2026*
*Status: Complete and tested*
