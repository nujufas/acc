# ACC Controller using esminiLib API - Design Document

## Overview

Reimplementation of the analysis/osi2 ACC (Adaptive Cruise Control) functionality using the esminiLib C++ API instead of Python with UDP communication. This implementation will directly integrate with esmini's simulation loop using the native C++ API.

## Current (osi2) Architecture

```
┌─────────────────┐
│    esmini       │
│  Simulation     │
└────┬────────┬───┘
     │        │
     │ OSI    │ UDPDriver Control
     │ 48198  │ 53995
     ▼        ▲
┌────────────────┐
│ Python ACC     │
│ Controller     │
└────────────────┘
```

**Limitations:**
- Separate process (Python script)
- UDP communication overhead
- Manual synchronization required
- Separate lifecycle management

## New (api1) Architecture

```
┌───────────────────────────────┐
│    ACC Application (C++)      │
│  ┌─────────────────────────┐  │
│  │   esminiLib Engine      │  │
│  │   (Simulation Core)     │  │
│  └──────────┬──────────────┘  │
│             │                  │
│  ┌──────────▼──────────────┐  │
│  │   OSI Data              │  │
│  │   (Direct API)          │  │
│  └──────────┬──────────────┘  │
│             │                  │
│  ┌──────────▼──────────────┐  │
│  │   ACC Controller        │  │
│  │   Logic Module          │  │
│  └──────────┬──────────────┘  │
│             │                  │
│  ┌──────────▼──────────────┐  │
│  │   Vehicle Control       │  │
│  │   (SE_ReportObjectSpeed)│  │
│  └─────────────────────────┘  │
└───────────────────────────────┘
```

**Advantages:**
- Single process - integrated control loop
- Direct API access - no network overhead
- Tight synchronization with simulation
- Native C++ performance
- Easier debugging and profiling

## Design Principles

### 1. **Modularity**
   - Separate concerns into independent, reusable modules
   - Clear interfaces between components
   - Easy to swap implementations

### 2. **Extensibility**
   - Plugin-style controller architecture
   - Easy to add new controllers (LKA, AEB, etc.)
   - Configuration-driven behavior

### 3. **Testability**
   - Unit testable components
   - Mock-able interfaces
   - Clear dependency injection

### 4. **Performance**
   - Minimal overhead in simulation loop
   - Efficient data structures
   - Cache-friendly design

## Architecture Components

### Core Modules

```
analysis/api1/
├── src/
│   ├── core/
│   │   ├── SimulationEngine.h/cpp      # esmini wrapper & lifecycle
│   │   ├── PerceptionModule.h/cpp      # OSI data extraction
│   │   └── ControlModule.h/cpp         # Vehicle control interface
│   ├── controllers/
│   │   ├── IController.h               # Controller interface
│   │   ├── ACCController.h/cpp         # ACC implementation
│   │   └── ControllerFactory.h/cpp     # Controller creation
│   ├── utils/
│   │   ├── Logger.h/cpp                # Logging utilities
│   │   ├── Config.h/cpp                # Configuration management
│   │   └── Types.h                     # Common types & structs
│   └── main.cpp                        # Application entry point
├── include/                            # Public headers
├── scenarios/
│   └── acc_scenario.xosc               # Test scenario
├── config/
│   └── acc_config.yaml                 # Configuration file
├── CMakeLists.txt
└── README.md
```

## Module Descriptions

### 1. SimulationEngine
**Responsibility:** Manage esmini lifecycle and simulation loop

**Interface:**
```cpp
class SimulationEngine {
public:
    bool initialize(const std::string& scenarioFile);
    bool step(float dt);
    bool isRunning() const;
    void shutdown();
    
    int getNumberOfObjects() const;
    bool getObjectState(int id, SE_ScenarioObjectState& state);
    const char* getOSIGroundTruth(int& size);
};
```

**Key Features:**
- Wrapper around esminiLib API
- Initialization and cleanup
- Simulation stepping
- State query interface

### 2. PerceptionModule
**Responsibility:** Extract and process OSI perception data

**Interface:**
```cpp
class PerceptionModule {
public:
    struct VehicleData {
        int id;
        float x, y, z;
        float heading;
        float speed;
        float length, width;
    };
    
    struct PerceptionFrame {
        VehicleData ego;
        std::vector<VehicleData> others;
        float timestamp;
    };
    
    bool update(SimulationEngine& sim);
    const PerceptionFrame& getLatestFrame() const;
    
    std::optional<VehicleData> getLeadVehicle(int egoId) const;
    float getDistanceToVehicle(int egoId, int targetId) const;
};
```

**Key Features:**
- Parse OSI GroundTruth messages
- Extract relevant vehicle data
- Compute relative positions/distances
- Lead vehicle detection

### 3. ControlModule
**Responsibility:** Apply control commands to vehicles

**Interface:**
```cpp
class ControlModule {
public:
    struct ControlCommand {
        float throttle;  // [0, 1]
        float brake;     // [0, 1]
        float steering;  // [-1, 1]
    };
    
    bool applyControl(int objectId, const ControlCommand& cmd);
    bool setSpeed(int objectId, float speed);
    bool setPosition(int objectId, float x, float y, float h);
};
```

**Key Features:**
- Wrapper around SE_ReportObject* functions
- Validate control inputs
- Handle different control modes

### 4. IController (Interface)
**Responsibility:** Define controller contract

**Interface:**
```cpp
class IController {
public:
    virtual ~IController() = default;
    
    virtual bool initialize(const Config& config) = 0;
    virtual ControlModule::ControlCommand compute(
        const PerceptionModule::PerceptionFrame& perception,
        int controlledVehicleId) = 0;
    virtual void reset() = 0;
    
    virtual std::string getName() const = 0;
};
```

### 5. ACCController
**Responsibility:** Implement ACC logic

**Interface:**
```cpp
class ACCController : public IController {
public:
    struct Parameters {
        float targetSpeed;      // m/s
        float safeTimeGap;      // seconds
        float minDistance;      // meters
        float maxAccel;         // m/s²
        float maxDecel;         // m/s²
        float comfortDecel;     // m/s²
    };
    
    bool initialize(const Config& config) override;
    ControlModule::ControlCommand compute(
        const PerceptionModule::PerceptionFrame& perception,
        int controlledVehicleId) override;
    void reset() override;
    
private:
    Parameters params_;
    
    float computeDesiredDistance(float egoSpeed) const;
    float computeThrottle(float speedError, float distanceError);
    float computeBrake(float speedError, float distanceError);
};
```

**Key Features:**
- Configurable ACC parameters
- Cruise mode (no lead vehicle)
- Following mode (with lead vehicle)
- Smooth control transitions

### 6. Configuration System
**Responsibility:** Manage application configuration

**Interface:**
```cpp
class Config {
public:
    bool loadFromFile(const std::string& filename);
    
    template<typename T>
    T get(const std::string& key, const T& defaultValue) const;
    
    bool has(const std::string& key) const;
};
```

**Configuration File Example (YAML):**
```yaml
simulation:
  scenario_file: "scenarios/acc_scenario.xosc"
  timestep: 0.01
  max_duration: 60.0
  headless: false

acc_controller:
  target_speed: 20.0      # m/s
  safe_time_gap: 2.0      # seconds
  min_distance: 10.0      # meters
  max_accel: 2.0          # m/s²
  max_decel: 6.0          # m/s²
  comfort_decel: 3.0      # m/s²

controlled_vehicles:
  - id: 0
    name: "Ego"
    controller: "ACC"

logging:
  level: "INFO"
  file: "acc_log.txt"
  console: true
```

### 7. Logger
**Responsibility:** Unified logging system

**Interface:**
```cpp
class Logger {
public:
    enum class Level { DEBUG, INFO, WARN, ERROR };
    
    static void setLevel(Level level);
    static void log(Level level, const std::string& message);
    
    template<typename... Args>
    static void info(const std::string& fmt, Args&&... args);
    
    template<typename... Args>
    static void error(const std::string& fmt, Args&&... args);
};
```

## Implementation Phases

### Phase 1: Foundation (Core Infrastructure)
**Goal:** Establish basic simulation loop with esminiLib

**Tasks:**
1. Set up project structure and CMake build system
2. Implement SimulationEngine wrapper
3. Create basic main loop that runs scenario
4. Test scenario loading and stepping
5. Verify visualization works

**Deliverables:**
- Working CMake build
- Basic app that loads and runs scenario
- Console output showing simulation progress

**Estimated Effort:** 2-3 hours

### Phase 2: Perception Pipeline
**Goal:** Extract OSI data and process perception

**Tasks:**
1. Implement PerceptionModule
2. Parse OSI GroundTruth messages
3. Extract vehicle states
4. Implement lead vehicle detection
5. Add distance computation utilities

**Deliverables:**
- Working PerceptionModule
- Unit tests for perception logic
- Console output showing detected vehicles

**Estimated Effort:** 3-4 hours

### Phase 3: Control Infrastructure
**Goal:** Implement vehicle control interface

**Tasks:**
1. Implement ControlModule
2. Create IController interface
3. Implement ControllerFactory
4. Test manual speed control
5. Verify control commands affect simulation

**Deliverables:**
- Working ControlModule
- Controller interface and factory
- Test showing manual control

**Estimated Effort:** 2-3 hours

### Phase 4: ACC Implementation
**Goal:** Implement ACC controller logic

**Tasks:**
1. Implement ACCController class
2. Port ACC algorithm from Python
3. Implement cruise mode
4. Implement following mode
5. Tune parameters for smooth behavior

**Deliverables:**
- Working ACC implementation
- Matches osi2 behavior
- Smooth acceleration/braking

**Estimated Effort:** 3-4 hours

### Phase 5: Configuration & Polish
**Goal:** Add configuration system and improve usability

**Tasks:**
1. Implement Config class (YAML support)
2. Add Logger system
3. Create configuration files
4. Add command-line argument parsing
5. Write comprehensive README

**Deliverables:**
- Configuration file support
- Logging system
- User documentation
- Command-line interface

**Estimated Effort:** 2-3 hours

### Phase 6: Testing & Validation
**Goal:** Ensure correctness and robustness

**Tasks:**
1. Create unit tests for each module
2. Integration test with full scenario
3. Compare behavior with osi2 implementation
4. Performance profiling
5. Edge case testing

**Deliverables:**
- Test suite
- Performance report
- Validation against osi2

**Estimated Effort:** 2-3 hours

## Total Estimated Effort: 14-20 hours

## Dependencies

### Required Libraries
- **esminiLib** - Already available in repo
- **OSI (Open Simulation Interface)** - For protobuf definitions
- **yaml-cpp** - For configuration (optional, can use JSON)
- **Google Test** - For unit testing (optional)

### Build System
- CMake 3.15+
- C++17 compiler (GCC 7+, Clang 5+, MSVC 2017+)

## Testing Strategy

### Unit Tests
- PerceptionModule: vehicle detection, distance calculation
- ACCController: control law computation
- Config: file parsing, value retrieval

### Integration Tests
- Full simulation loop with ACC
- Multiple vehicle scenarios
- Edge cases (sudden braking, cut-in)

### Validation
- Compare trajectories with osi2
- Verify control smoothness
- Check collision avoidance

## Performance Targets

- Simulation loop: < 1ms per step (100Hz+)
- Perception update: < 100μs
- Controller compute: < 50μs
- Memory footprint: < 50MB

## Extension Points

Future enhancements can easily add:

1. **New Controllers**
   - Lane Keep Assist (LKA)
   - Automatic Emergency Braking (AEB)
   - Traffic Jam Assist (TJA)

2. **Advanced Perception**
   - Lane detection
   - Traffic sign recognition
   - Sensor fusion

3. **Data Logging**
   - Trajectory recording
   - Performance metrics
   - Custom CSV/binary formats

4. **Visualization**
   - Real-time plots
   - Custom overlays
   - Debug visualization

## Success Criteria

1. ✅ Builds successfully on Linux
2. ✅ Runs acc_scenario.xosc without errors
3. ✅ Ego vehicle follows target vehicle maintaining safe distance
4. ✅ Behavior matches osi2 implementation
5. ✅ Configurable parameters work correctly
6. ✅ Clean, documented code
7. ✅ Extensible architecture demonstrated

## Next Steps

After reviewing this design:
1. Confirm architecture approach
2. Adjust any design decisions
3. Begin Phase 1 implementation
4. Iterate based on feedback
