# ACC Controller - Data-Centric Design Document

## Design Philosophy: Data-Centric Architecture

### Core Principles

1. **Data is Primary** - Data structures and their transformations are the foundation
2. **Separation of Data and Logic** - Data (what) is separate from operations (how)
3. **Data Flow, Not Call Graphs** - System is organized around data pipelines
4. **Immutable Transformations** - Operations produce new data, don't mutate
5. **Cache-Friendly** - Contiguous memory, data locality, minimal indirection
6. **Composable Processing** - Small, focused processors combined into pipelines

### Why Data-Centric?

**Traditional OOP Issues:**
- Object hierarchies couple data with behavior
- Virtual calls and indirection hurt performance
- Hard to serialize, transmit, or store objects
- Testing requires mocking complex object graphs
- Data scattered across memory (cache misses)

**Data-Centric Benefits:**
- Data is portable (IPC, network, storage)
- Processing is testable (pure functions)
- Performance is predictable (cache-friendly)
- Parallelization is natural (data partitioning)
- Systems are composable (function composition)

## Complete Bidirectional Data Flow (with IPC)

### Architecture 1: Internal ACC (Original)
```
┌─────────────────────────────────────────────────────────────────────────────┐
│                    SIMULATOR (esmini / CarMaker / etc.)                      │
│                                                                               │
│  ┌─────────────┐         ┌──────────────┐         ┌──────────────┐         │
│  │   Physics   │ ──────> │    Vehicle   │ ──────> │     OSI      │         │
│  │   Engine    │         │    States    │         │  GroundTruth │         │
│  └─────────────┘         └──────────────┘         └──────┬───────┘         │
│         ▲                                                  │                 │
│         │                                                  │                 │
│         │ SE_ReportObjectSpeed()                          │ SE_GetOSI...()  │
│         │ SE_ReportObjectPos()                            │                 │
└─────────┼──────────────────────────────────────────────────┼─────────────────┘
          │                                                  │
          │ CONTROL COMMANDS (Actuator Level)              │ PERCEPTION DATA (Sensor Level)
          │ • Speed setpoints                               │ • Vehicle positions
          │ • Position updates                              │ • Velocities
          │ • Acceleration values                           │ • Scene geometry
          │                                                  │
┌─────────┼──────────────────────────────────────────────────┼─────────────────┐
│         │              ACC APPLICATION DATA FLOW           ▼                 │
│         │                                                                     │
│         │              ┌────────────────────────────────────────┐            │
│         │              │  EXTRACTION SYSTEM                     │            │
│         │              │  • SE_GetObjectState()                 │            │
│         │              │  • SE_GetOSIGroundTruth()              │            │
│         │              │  • esmini structs → acc::data          │            │
│         │              └──────────┬─────────────────────────────┘            │
│         │                         │ acc::data::DataFrame                     │
│         │                         ▼                                          │
│         │              ┌────────────────────────────────────────┐            │
│         │              │  DATA REGISTRY (Central Store)         │            │
│         │              │  • Current frame                       │            │
│         │              │  • History buffer (100 frames)         │            │
│         │              │  • Vehicle registry                    │            │
│         │              │  • ACC state                           │            │
│         │              └──────────┬─────────────────────────────┘            │
│         │                         │                                          │
│         │                         ▼ Read                                     │
│         │              ┌────────────────────────────────────────┐            │
│         │              │  TRANSFORM SYSTEM                      │            │
│         │              │  • Coordinate transforms               │            │
│         │              │  • Filtering (distance, FOV)           │            │
│         │              │  • Smoothing                           │            │
│         │              │  • Relative state computation          │            │
│         │              └──────────┬─────────────────────────────┘            │
│         │                         │ Transformed DataFrame                    │
│         │                         ▼                                          │
│         │              ┌────────────────────────────────────────┐            │
│         │              │  TRACKING SYSTEM                       │            │
│         │              │  • Temporal tracking                   │            │
│         │              │  • Motion prediction                   │            │
│         │              │  • TTC calculation                     │            │
│         │              │  • Lead vehicle identification         │            │
│         │              └──────────┬─────────────────────────────┘            │
│         │                         │ Tracked DataFrame                        │
│         │                         ▼                                          │
│         │              ┌────────────────────────────────────────┐            │
│         │              │  CONTROL SYSTEM (ACC Algorithm)        │            │
│         │              │  • State machine (cruise/following)    │            │
│         │              │  • Desired speed calculation           │            │
│         │              │  • Safety checks                       │            │
│         │              │  • Emergency brake logic               │            │
│         │              │  • Updates: ACCState                   │            │
│         │              └──────────┬─────────────────────────────┘            │
│         │                         │ acc::data::ACCState                      │
│         │                         ▼                                          │
│         │              ┌────────────────────────────────────────┐            │
│         │              │  COMMAND SYSTEM                        │            │
│         │              │  • Generate control command            │            │
│         │              │  • Command smoothing                   │            │
│         │              │  • Rate limiting                       │            │
│         │              │  • Produces: ControlCommand            │            │
│         │              └──────────┬─────────────────────────────┘            │
│         │                         │ acc::data::ControlCommand                │
│         │                         ▼                                          │
│         │              ┌────────────────────────────────────────┐            │
│         │              │  SIMULATOR ADAPTER (ISimulator)        │            │
│         │              │  • applySpeedControl()                 │            │
│         └──────────────│  • applyAccelerationControl()          │            │
│                        │  • applyPositionControl()              │            │
│                        │  • acc::data → Simulator-specific      │            │
│                        └────────────────────────────────────────┘            │
│                                                                               │
│                     PARALLEL DATA PATHS (Optional)                           │
│                                                                               │
│  ┌──────────────────────┐  ┌──────────────────────┐  ┌──────────────────┐  │
│  │  IPC ADAPTER         │  │  STORAGE ADAPTER     │  │  VISUALIZATION   │  │
│  │  • Publish           │  │  • Record            │  │  • Debug plots   │  │
│  │    PerceptionData    │  │    DataFrame         │  │  • Real-time     │  │
│  │  • Publish           │  │  • Record            │  │    monitoring    │  │
│  │    ACCState          │  │    ControlCommand    │  │                  │  │
│  │  • Publish           │  │  • Replay data       │  │                  │  │
│  │    ControlCommand    │  │                      │  │                  │  │
│  └──────┬───────────────┘  └──────┬───────────────┘  └─────────┬────────┘  │
└─────────┼──────────────────────────┼───────────────────────────┼────────────┘
          │                          │                           │
          │                          │                           │
          ▼                          ▼                           ▼
┌──────────────────┐      ┌──────────────────┐      ┌──────────────────┐
│  External Apps   │      │  Data Files      │      │  UI/Dashboard    │
│  • Python tools  │      │  • Binary logs   │      │  • Live plots    │
│  • Analysis      │      │  • CSV export    │      │  • State display │
│  • Custom ctrl   │      │  • HDF5 format   │      │  • Debug info    │
└──────────────────┘      └──────────────────┘      └──────────────────┘
```

## Detailed Data Flow Stages

### Stage 1: Perception (Simulator → APP) - Simulator Agnostic

```
Simulator Engine State (esmini/CarMaker/etc.)
├─ ISimulator::extractVehicleStates()
│   ├─ esmini: SE_GetObjectState() → translate
│   ├─ CarMaker: CMGetVehicle() → translate
│   └─ Custom: YourAPI() → translate
├─ ISimulator::extractSceneContext()
│   └─ Simulator-specific → acc::data::SceneContext
└─ ISimulator::getTime()

        ↓ [ExtractionSystem::process()]
        
ExtractionSystem calls simulator->extractVehicleStates()
Simulator adapter translates to acc::data format

        ↓

acc::data::DataFrame {
    timestamp: double
    frameNumber: uint64_t
    vehicles: vector<VehicleState> {
        id, position, velocity, orientation,
        bbox, roadId, laneId, sCoord, ...
    }
    scene: SceneContext {
        curvature, speedLimit, ...
    }
}

        ↓ Stored in DataRegistry
```

### Stage 2: Transformation

```
DataFrame (raw coordinates)

        ↓ [TransformSystem::process()]
        
Apply transformations:
├─ computeRelativeStates() → RelativeVehicleState[]
├─ toEgoRelative() → ego-relative coordinates
├─ filterByDistance(100m)
├─ filterByFOV(180°)
└─ smoothVelocities(history, window=5)

        ↓
        
DataFrame (processed, filtered, ego-relative)
```

### Stage 3: Tracking

```
DataFrame (current) + History buffer

        ↓ [TrackingSystem::process()]
        
Temporal analysis:
├─ updateTracks() → track vehicles over time
├─ predictMotion() → predict future positions
├─ computeTemporalMetrics() → TTC, time headway
└─ identifyLeadVehicle() → find lead vehicle

        ↓
        
RelativeVehicleState[] with:
├─ longitudinalDist
├─ relativeSpeed  
├─ timeToCollision
└─ timeHeadway
```

### Stage 4: Control Decision

```
DataFrame + RelativeVehicleState[] + ACCParameters

        ↓ [ControlSystem::process()]
        
ACC Algorithm:
├─ updateACCMode() → determine cruise/following/emergency
├─ IF mode == CRUISE:
│   └─ computeSpeedCruise() → targetSpeed = params.targetSpeed
├─ IF mode == FOLLOWING:
│   ├─ desiredDist = ego.speed * safeTimeGap + minDistance
│   ├─ distError = leadDist - desiredDist
│   └─ computeSpeedFollowing() → targetSpeed based on distError
├─ IF mode == EMERGENCY:
│   └─ targetSpeed = 0, apply max decel
└─ isSafe() → safety validation

        ↓
        
ACCState {
    mode: CRUISE | FOLLOWING | EMERGENCY
    targetSpeed: double
    targetDistance: double
    targetVehicleId: int32_t
    hasTarget: bool
}
```

### Stage 5: Command Generation

```
ACCState + current ego speed

        ↓ [CommandSystem::process()]
        
Command generation:
├─ speedError = targetSpeed - ego.speed
├─ Generate ControlCommand:
│   ├─ mode = SPEED
│   ├─ targetSpeed = ACCState.targetSpeed
│   └─ timestamp = current
├─ smoothCommand() → smooth transitions
└─ rateLimiting() → limit acceleration rate

        ↓
        
ControlCommand {
    mode: SPEED
    targetSpeed: 18.5  // m/s
    timestamp: 1.234
}
```

### Stage 6: Actuation (APP → Simulator) - Simulator Agnostic

```
ControlCommand

        ↓ [CommandSystem::applyCommand()]
        
CommandSystem calls simulator->applyXXXControl()
Simulator adapter translates acc::data to simulator format:

IF mode == SPEED:
├─ esmini: SE_ReportObjectSpeed(id, speed)
├─ CarMaker: CMSetSpeed(id, speed)
└─ Custom: YourAPI_SetSpeed(id, speed)

IF mode == ACCELERATION:
├─ esmini: SE_ReportObjectSpeed(id, current + accel*dt)
├─ CarMaker: CMSetAccel(id, accel)
└─ Custom: YourAPI_SetAccel(id, accel)

IF mode == POSITION:
├─ esmini: SE_ReportObjectPos(id, x, y, z, h, p, r)
├─ CarMaker: CMTeleport(id, x, y, z, h)
└─ Custom: YourAPI_SetPose(id, x, y, z, h, p, r)

        ↓
        
Simulator applies control:
├─ Updates vehicle physics
├─ Integrates motion
└─ Next frame → goto Stage 1
```

## Data Flow Timeline (Single Frame)

```
Time (ms)  | Stage                | Data Type              | Size
-----------+----------------------+------------------------+-------
t+0.00     | Extraction           |                        |
           |   SE_GetObjectState  | SE_*                   | ~256B
           |   Translation        | → VehicleState         | ~128B
           |   Store in Registry  | DataFrame              | ~2KB
-----------+----------------------+------------------------+-------
t+0.05     | Transform            |                        |
           |   computeRelative    | RelativeVehicleState   | ~64B
           |   filterDistance     | filtered DataFrame     | ~1KB
-----------+----------------------+------------------------+-------
t+0.10     | Tracking             |                        |
           |   updateTracks       | + history              | ~200KB
           |   identifyLead       | → lead vehicle         | ~64B
-----------+----------------------+------------------------+-------
t+0.20     | Control              |                        |
           |   ACC algorithm      | ACCState               | ~128B
-----------+----------------------+------------------------+-------
t+0.25     | Command              |                        |
           |   generateCommand    | ControlCommand         | ~64B
           |   smoothing          | → smoothed cmd         | ~64B
-----------+----------------------+------------------------+-------
t+0.30     | Actuation            |                        |
           |   SE_ReportSpeed     | esmini API call        | -
-----------+----------------------+------------------------+-------
t+0.40     | Optional: IPC        | Serialized data        | ~2-5KB
           | Optional: Recording  | Binary write           | ~2KB
-----------+----------------------+------------------------+-------
Total: ~0.4ms per frame (2500 Hz capable)
```

## Memory Layout (Data Registry)

```
DataRegistry [~500KB total]
├─ current_: DataFrame [~2KB]
│   ├─ metadata: 32B
│   ├─ scene: 128B
│   ├─ vehicles: vector<VehicleState> [~10 vehicles × 128B = 1.3KB]
│   ├─ relatives: vector<RelativeVehicleState> [~10 × 64B = 640B]
│   └─ accState: 128B
├─ history_: RingBuffer<DataFrame, 100> [~200KB]
│   └─ buffer_: array<DataFrame, 100>
├─ vehicleMap_: unordered_map [~1KB]
└─ accState_: ACCState [128B]
```

## Control Flow Variants

### Variant 1: Speed Control (Used by ACC)
```
ACC → ControlCommand{mode=SPEED, speed=20.0}
   → CommandSystem
   → SE_ReportObjectSpeed(egoId, 20.0)
   → esmini physics integrates to reach target speed
```

### Variant 2: Acceleration Control
```
ACC → ControlCommand{mode=ACCELERATION, accel=2.0}
   → CommandSystem
   → newSpeed = currentSpeed + accel * dt
   → SE_ReportObjectSpeed(egoId, newSpeed)
```

### Variant 3: Direct Pedal Control
```
ACC → ControlCommand{mode=THROTTLE_BRAKE, throttle=0.5, brake=0.0}
   → CommandSystem
   → Convert pedals to speed change
   → SE_ReportObjectSpeed(egoId, newSpeed)
```

### Variant 4: Position Control (for teleport/reset)
```
System → ControlCommand{mode=POSITION, x, y, heading}
   → CommandSystem
   → SE_ReportObjectPos(egoId, x, y, z, h, p, r)
   → esmini instantly updates position
```

## Core Concepts

### Data vs Systems

**Data** - Passive, serializable, owns no behavior
- `VehicleData` - position, velocity, geometry
- `SceneData` - environment, roads, obstacles
- `ControlData` - commands, setpoints
- `SystemState` - ACC mode, targets, history

**Systems** - Pure processors, own no state
- `ExtractionSystem` - raw → structured data
- `TransformSystem` - coordinate transforms, filtering
- `TrackingSystem` - temporal tracking, prediction
- `ControlSystem` - decision making, command generation

### Data Flow Model

```
Input Data → [Processor₁] → Intermediate Data → [Processor₂] → Output Data
```

Each processor:
- Reads input data (immutable)
- Performs computation (pure function)
- Produces output data (new structure)
- No side effects, no hidden state

## Project Structure (Data-Centric)

```
analysis/api1/
├── data/                            # DATA LAYER - Core data definitions
│   ├── include/acc/data/
│   │   ├── vehicle_data.h           # Vehicle state structures
│   │   ├── scene_data.h             # Scene/environment structures
│   │   ├── control_data.h           # Control command structures
│   │   ├── system_state.h           # System state (ACC state machine)
│   │   ├── data_frame.h             # Frame/snapshot containers
│   │   └── data_registry.h          # Data storage/indexing
│   ├── src/
│   │   └── data_registry.cpp
│   └── CMakeLists.txt
│
├── systems/                         # PROCESSING SYSTEMS - Stateless processors
│   ├── include/acc/systems/
│   │   ├── system_interface.h       # Base system interface
│   │   ├── extraction_system.h      # Raw data extraction (esmini→ACC)
│   │   ├── transform_system.h       # Coordinate/data transforms
│   │   ├── tracking_system.h        # Temporal tracking
│   │   ├── control_system.h         # ACC control algorithm
│   │   └── command_system.h         # Command generation
│   ├── src/
│   │   ├── extraction_system.cpp
│   │   ├── transform_system.cpp
│   │   ├── tracking_system.cpp
│   │   ├── control_system.cpp
│   │   └── command_system.cpp
│   └── CMakeLists.txt
│
├── pipeline/                        # PIPELINE - Data flow orchestration
│   ├── include/acc/pipeline/
│   │   ├── pipeline.h               # Pipeline builder/executor
│   │   ├── stage.h                  # Processing stage
│   │   ├── data_channel.h           # Data communication
│   │   └── pipeline_config.h        # Pipeline configuration
│   ├── src/
│   │   ├── pipeline.cpp
│   │   ├── stage.cpp
│   │   └── data_channel.cpp
│   └── CMakeLists.txt
│
├── adapters/                        # ADAPTERS - External interface
│   ├── include/acc/adapters/
│   │   ├── simulator_interface.h    # Abstract simulator interface
│   │   ├── simulator_factory.h      # Factory for simulators
│   │   ├── esmini_adapter.h         # esmini implementation
│   │   ├── carmaker_adapter.h       # CarMaker implementation
│   │   ├── ipc_adapter.h            # IPC communication
│   │   └── storage_adapter.h        # Data recording/replay
│   ├── src/
│   │   ├── simulator_factory.cpp
│   │   ├── esmini_adapter.cpp
│   │   ├── carmaker_adapter.cpp
│   │   ├── ipc_adapter.cpp
│   │   └── storage_adapter.cpp
│   └── CMakeLists.txt
│
├── utils/                           # UTILITIES - Helper functions
│   ├── include/acc/utils/
│   │   ├── math.h                   # Math utilities
│   │   ├── geometry.h               # Geometric calculations
│   │   ├── config.h                 # Configuration
│   │   └── logger.h                 # Logging
│   ├── src/
│   │   ├── math.cpp
│   │   ├── geometry.cpp
│   │   ├── config.cpp
│   │   └── logger.cpp
│   └── CMakeLists.txt
│
├── apps/
│   ├── acc_app/                     # Main ACC application
│   │   ├── src/main.cpp
│   │   └── CMakeLists.txt
│   └── data_recorder/               # Data recording tool
│       ├── src/main.cpp
│       └── CMakeLists.txt
│
├── scenarios/
│   └── acc_scenario.xosc
├── config/
│   ├── pipeline_config.yaml         # Pipeline configuration
│   └── acc_params.yaml              # ACC parameters
├── tests/
│   ├── data_tests/                  # Data structure tests
│   ├── system_tests/                # System processor tests
│   └── integration_tests/           # Pipeline tests
├── CMakeLists.txt
└── README.md
```

## Data Layer - Core Data Structures

### Design Principles for Data

1. **Plain Old Data (POD)** - Simple, serializable structures
2. **Contiguous Memory** - Arrays, vectors for cache efficiency
3. **No Hidden State** - All fields explicit and accessible
4. **Version Tolerant** - Reserved fields for future expansion
5. **Alignment Aware** - Proper padding for performance

### vehicle_data.h

```cpp
namespace acc::data {

// Aligned for cache efficiency (64-byte)
struct alignas(64) Vec3 {
    double x, y, z;
    Vec3() : x(0), y(0), z(0) {}
    Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
};

struct Orientation {
    double heading;  // rad
    double pitch;    // rad  
    double roll;     // rad
};

struct BoundingBox {
    double length, width, height;  // m
    Vec3 centerOffset;
};

// Core vehicle state - 128 bytes, cache-line aligned
struct alignas(64) VehicleState {
    // Identity (16 bytes)
    int32_t id;
    int32_t type;  // vehicle type enum
    int32_t reserved1[2];
    
    // Position (48 bytes)
    Vec3 position;      // global coordinates
    Orientation orient;
    
    // Motion (32 bytes)
    double speed;       // m/s scalar
    Vec3 velocity;      // m/s vector
    double accel;       // m/s² scalar
    
    // Geometry (16 bytes)
    BoundingBox bbox;
    
    // Road context (16 bytes)
    int32_t roadId;
    int32_t laneId;
    double laneOffset;  // m
    double sCoord;      // m
    
    double timestamp;   // seconds
    double reserved2[3]; // Future use
};

// Relative vehicle state
struct RelativeVehicleState {
    int32_t targetId;
    int32_t reserved;
    
    double longitudinalDist;  // m (+ ahead)
    double lateralDist;       // m (+ left)
    double relativeSpeed;     // m/s (+ approaching)
    double relativeHeading;   // rad
    
    double timeToCollision;   // s (negative = N/A)
    double timeHeadway;       // s (negative = N/A)
    
    double reserved2[2];
};

} // namespace acc::data
```

### scene_data.h

```cpp
namespace acc::data {

struct RoadGeometry {
    double curvature;     // 1/m
    double heading;       // rad
    double pitch;         // rad
    double roll;          // rad
    double speedLimit;    // m/s
    double laneWidth;     // m
};

struct SceneContext {
    double timestamp;
    int32_t egoId;
    int32_t reserved;
    
    RoadGeometry egoRoad;
    
    // Environment
    double visibility;    // m
    int32_t weather;      // enum
    int32_t timeOfDay;    // enum
    
    double reserved2[4];
};

} // namespace acc::data
```

### control_data.h

```cpp
namespace acc::data {

enum class ControlMode : int32_t {
    NONE = 0,
    SPEED = 1,
    ACCELERATION = 2,
    THROTTLE_BRAKE = 3
};

struct ControlCommand {
    ControlMode mode;
    int32_t targetId;
    
    union {
        double speed;          // m/s
        double acceleration;   // m/s²
        struct {
            double throttle;   // [0,1]
            double brake;      // [0,1]
        } pedals;
    };
    
    double steering;  // [-1,1]
    double timestamp;
    
    double reserved[2];
};

} // namespace acc::data
```

### system_state.h

```cpp
namespace acc::data {

enum class ACCMode : int32_t {
    OFF = 0,
    STANDBY = 1,
    CRUISE = 2,
    FOLLOWING = 3,
    EMERGENCY = 4
};

struct ACCParameters {
    double targetSpeed;      // m/s
    double safeTimeGap;      // s
    double minDistance;      // m
    double maxAccel;         // m/s²
    double maxDecel;         // m/s²
    double comfortDecel;     // m/s²
    double lateralTolerance; // m
    
    double reserved[5];
};

struct ACCState {
    ACCMode mode;
    int32_t active;  // boolean
    int32_t targetVehicleId;
    int32_t reserved;
    
    ACCParameters params;
    
    // Current targets
    double targetSpeed;
    double targetDistance;
    double targetTimeGap;
    
    // Status
    double timestamp;
    int32_t errorCode;
    int32_t reserved2[3];
};

} // namespace acc::data
```

### data_frame.h

```cpp
namespace acc::data {

// Container for a snapshot of data at one timestep
struct DataFrame {
    // Metadata
    double timestamp;
    uint64_t frameNumber;
    int32_t egoId;
    int32_t reserved;
    
    // Scene
    SceneContext scene;
    
    // Vehicles (ego is at index 0)
    std::vector<VehicleState> vehicles;
    
    // Relative states (relative to ego)
    std::vector<RelativeVehicleState> relatives;
    
    // System state
    ACCState accState;
    
    // Helper methods
    const VehicleState* findVehicle(int32_t id) const;
    const RelativeVehicleState* findRelative(int32_t id) const;
    const VehicleState& ego() const { return vehicles[0]; }
};

// Ring buffer for temporal data
template<typename T, size_t Capacity>
class RingBuffer {
public:
    void push(const T& item);
    const T& latest() const;
    const T& at(size_t index) const;
    size_t size() const;
    void clear();
    
private:
    std::array<T, Capacity> buffer_;
    size_t head_ = 0;
    size_t count_ = 0;
};

} // namespace acc::data
```

### data_registry.h

```cpp
namespace acc::data {

// Central data store for current simulation state
class DataRegistry {
public:
    // Current frame
    DataFrame& currentFrame();
    const DataFrame& currentFrame() const;
    
    // Frame history
    const RingBuffer<DataFrame, 100>& history() const;
    
    // Vehicle tracking
    void updateVehicle(int32_t id, const VehicleState& state);
    const VehicleState* getVehicle(int32_t id) const;
    std::vector<int32_t> getVehicleIds() const;
    
    // System state
    ACCState& systemState();
    const ACCState& systemState() const;
    
    // Frame management
    void advanceFrame();
    void clear();
    
private:
    DataFrame current_;
    RingBuffer<DataFrame, 100> history_;
    std::unordered_map<int32_t, VehicleState> vehicleMap_;
    ACCState accState_;
};

} // namespace acc::data
```

## Systems Layer - Processing Functions

### system_interface.h

```cpp
namespace acc::systems {

// Base interface for all processing systems
class ISystem {
public:
    virtual ~ISystem() = default;
    
    // Process data - pure function
    virtual void process(acc::data::DataRegistry& registry) = 0;
    
    // System metadata
    virtual const char* name() const = 0;
    virtual bool enabled() const { return true; }
    virtual void setEnabled(bool enable) {}
};

// Function-based system wrapper
template<typename Func>
class FunctionSystem : public ISystem {
public:
    FunctionSystem(const char* name, Func func)
        : name_(name), func_(func) {}
    
    void process(acc::data::DataRegistry& registry) override {
        func_(registry);
    }
    
    const char* name() const override { return name_; }
    
private:
    const char* name_;
    Func func_;
};

// Helper to create function-based systems
template<typename Func>
std::unique_ptr<ISystem> makeSystem(const char* name, Func func) {
    return std::make_unique<FunctionSystem<Func>>(name, func);
}

} // namespace acc::systems
```

### extraction_system.h

```cpp
namespace acc::systems {

// Extracts data from simulator (simulator-agnostic)
class ExtractionSystem : public ISystem {
public:
    explicit ExtractionSystem(acc::adapters::ISimulator* simulator);
    
    void process(acc::data::DataRegistry& registry) override;
    const char* name() const override { return "ExtractionSystem"; }
    
private:
    acc::adapters::ISimulator* simulator_;
    
    void extractVehicles(acc::data::DataRegistry& registry);
    void extractScene(acc::data::DataRegistry& registry);
};

} // namespace acc::systems
```

### transform_system.h

```cpp
namespace acc::systems {

// Pure data transformation functions
namespace transforms {

// Coordinate transformations
void toEgoRelative(acc::data::DataFrame& frame);
void toRoadRelative(acc::data::DataFrame& frame);

// Filtering
void filterByDistance(acc::data::DataFrame& frame, double maxDist);
void filterByFOV(acc::data::DataFrame& frame, double fovAngle);

// Smoothing
void smoothVelocities(acc::data::DataFrame& frame, 
                      const acc::data::RingBuffer<acc::data::DataFrame, 100>& history,
                      int windowSize);

// Relative state computation
void computeRelativeStates(acc::data::DataFrame& frame);

} // namespace transforms

// System that applies transformations
class TransformSystem : public ISystem {
public:
    using TransformFunc = std::function<void(acc::data::DataFrame&)>;
    
    void addTransform(TransformFunc transform);
    void process(acc::data::DataRegistry& registry) override;
    const char* name() const override { return "TransformSystem"; }
    
private:
    std::vector<TransformFunc> transforms_;
};

} // namespace acc::systems
```

### tracking_system.h

```cpp
namespace acc::systems {

// Temporal tracking and prediction
class TrackingSystem : public ISystem {
public:
    void process(acc::data::DataRegistry& registry) override;
    const char* name() const override { return "TrackingSystem"; }
    
private:
    // Track vehicle motion over time
    void updateTracks(acc::data::DataFrame& frame,
                     const acc::data::RingBuffer<acc::data::DataFrame, 100>& history);
    
    // Predict future states
    void predictMotion(acc::data::DataFrame& frame);
    
    // Compute TTCs, time headways
    void computeTemporalMetrics(acc::data::DataFrame& frame);
    
    // Identify lead vehicle
    void identifyLeadVehicle(acc::data::DataFrame& frame);
};

} // namespace acc::systems
```

### control_system.h

```cpp
namespace acc::systems {

// ACC control algorithm
class ControlSystem : public ISystem {
public:
    explicit ControlSystem(const acc::data::ACCParameters& params);
    
    void process(acc::data::DataRegistry& registry) override;
    const char* name() const override { return "ControlSystem"; }
    
    void setParameters(const acc::data::ACCParameters& params);
    
private:
    acc::data::ACCParameters params_;
    
    // State machine
    void updateACCMode(acc::data::DataFrame& frame, acc::data::ACCState& state);
    
    // Control laws
    double computeSpeedCruise(const acc::data::VehicleState& ego);
    double computeSpeedFollowing(const acc::data::VehicleState& ego,
                                const acc::data::RelativeVehicleState& lead);
    
    // Safety checks
    bool isSafe(const acc::data::DataFrame& frame);
    bool needsEmergencyBrake(const acc::data::DataFrame& frame);
};

} // namespace acc::systems
```

### command_system.h

```cpp
namespace acc::systems {

// Generates control commands and applies them (simulator-agnostic)
class CommandSystem : public ISystem {
public:
    explicit CommandSystem(acc::adapters::ISimulator* simulator);
    
    void process(acc::data::DataRegistry& registry) override;
    const char* name() const override { return "CommandSystem"; }
    
    void enableSmoothing(bool enable, double factor = 0.1);
    
private:
    acc::adapters::ISimulator* simulator_;
    bool smoothingEnabled_;
    double smoothingFactor_;
    std::map<int32_t, acc::data::ControlCommand> previousCommands_;
    
    // Generate command from ACC state
    acc::data::ControlCommand generateCommand(const acc::data::ACCState& state,
                                              const acc::data::DataFrame& frame);
    
    // Apply command to simulator (uses ISimulator interface)
    void applyCommand(int32_t vehicleId, const acc::data::ControlCommand& cmd);
    
    // Command smoothing
    acc::data::ControlCommand smoothCommand(int32_t vehicleId,
                                           const acc::data::ControlCommand& cmd);
};

} // namespace acc::systems
```

## Pipeline Layer - Data Flow Orchestration

### pipeline.h

```cpp
namespace acc::pipeline {

// Pipeline stage - wraps a system with timing and profiling
class Stage {
public:
    explicit Stage(std::unique_ptr<acc::systems::ISystem> system);
    
    void execute(acc::data::DataRegistry& registry);
    
    const char* name() const;
    double lastExecutionTime() const;  // ms
    uint64_t executionCount() const;
    
private:
    std::unique_ptr<acc::systems::ISystem> system_;
    double lastExecTime_;
    uint64_t execCount_;
};

// Pipeline - orchestrates data flow through stages
class Pipeline {
public:
    // Builder pattern
    Pipeline& addStage(std::unique_ptr<acc::systems::ISystem> system);
    Pipeline& addStage(const char* name, std::function<void(acc::data::DataRegistry&)> func);
    
    // Conditional stages
    Pipeline& addIf(bool condition, std::unique_ptr<acc::systems::ISystem> system);
    
    // Execute full pipeline
    void execute(acc::data::DataRegistry& registry);
    
    // Pipeline control
    void reset();
    void setEnabled(const char* stageName, bool enabled);
    
    // Monitoring
    void printStats() const;
    double totalExecutionTime() const;
    
private:
    std::vector<Stage> stages_;
};

// Pipeline builder with fluent API (simulator-agnostic)
class PipelineBuilder {
public:
    explicit PipelineBuilder(acc::adapters::ISimulator* simulator);
    
    PipelineBuilder& extract();
    PipelineBuilder& transform(std::function<void(acc::data::DataFrame&)> transform);
    PipelineBuilder& track();
    PipelineBuilder& control(const acc::data::ACCParameters& params);
    PipelineBuilder& command();
    PipelineBuilder& custom(std::unique_ptr<acc::systems::ISystem> system);
    
    Pipeline build();
    
private:
    Pipeline pipeline_;
    acc::adapters::ISimulator* simulator_;
};

} // namespace acc::pipeline
```

### data_channel.h

```cpp
namespace acc::pipeline {

// Lock-free single producer, single consumer queue
template<typename T, size_t Capacity>
class SPSCQueue {
public:
    bool tryPush(const T& item);
    bool tryPop(T& item);
    size_t size() const;
    bool empty() const;
    
private:
    std::array<T, Capacity> buffer_;
    std::atomic<size_t> head_{0};
    std::atomic<size_t> tail_{0};
};

// Data channel for inter-stage communication (if parallelized)
template<typename T>
class DataChannel {
public:
    void send(const T& data);
    bool tryReceive(T& data);
    bool empty() const;
    
private:
    SPSCQueue<T, 64> queue_;
};

} // namespace acc::pipeline
```

## Adapters Layer - Simulator Abstraction

### simulator_interface.h

```cpp
namespace acc::adapters {

// Abstract simulator interface - simulator-agnostic
class ISimulator {
public:
    virtual ~ISimulator() = default;
    
    // Lifecycle
    virtual bool initialize() = 0;
    virtual void shutdown() = 0;
    
    // Simulation control
    virtual bool step(double dt) = 0;
    virtual bool isRunning() const = 0;
    virtual double getTime() const = 0;
    virtual void pause() = 0;
    virtual void resume() = 0;
    
    // Data extraction - populate ACC data structures
    virtual bool extractVehicleStates(std::vector<acc::data::VehicleState>& vehicles) = 0;
    virtual bool extractSceneContext(acc::data::SceneContext& scene) = 0;
    virtual int32_t getEgoVehicleId() const = 0;
    virtual int32_t getVehicleCount() const = 0;
    
    // Control application - consume ACC data structures
    virtual bool applySpeedControl(int32_t vehicleId, double speed) = 0;
    virtual bool applyAccelerationControl(int32_t vehicleId, double accel) = 0;
    virtual bool applyPositionControl(int32_t vehicleId, 
                                     double x, double y, double z,
                                     double heading, double pitch, double roll) = 0;
    
    // Capabilities query
    virtual bool supportsOSI() const = 0;
    virtual bool supportsExternalControl() const = 0;
    virtual const char* getName() const = 0;
};

} // namespace acc::adapters
```

### esmini_adapter.h

```cpp
namespace acc::adapters {

// Adapter for esmini simulator
class EsminiAdapter : public ISimulator {
public:
    explicit EsminiAdapter(const std::string& scenarioFile);
    ~EsminiAdapter() override;
    
    // ISimulator implementation
    bool initialize() override;
    void shutdown() override;
    
    bool step(double dt) override;
    bool isRunning() const override;
    double getTime() const override;
    void pause() override;
    void resume() override;
    
    bool extractVehicleStates(std::vector<acc::data::VehicleState>& vehicles) override;
    bool extractSceneContext(acc::data::SceneContext& scene) override;
    int32_t getEgoVehicleId() const override;
    int32_t getVehicleCount() const override;
    
    bool applySpeedControl(int32_t vehicleId, double speed) override;
    bool applyAccelerationControl(int32_t vehicleId, double accel) override;
    bool applyPositionControl(int32_t vehicleId, double x, double y, double z,
                             double heading, double pitch, double roll) override;
    
    bool supportsOSI() const override { return true; }
    bool supportsExternalControl() const override { return true; }
    const char* getName() const override { return "esmini"; }
    
    // esmini-specific configuration
    void setHeadless(bool headless);
    void disableControllers(bool disable);
    
private:
    void* engine_;
    std::string scenarioFile_;
    bool headless_;
    bool disableControllers_;
    int32_t egoId_;
    
    // Translation helpers
    acc::data::VehicleState translateVehicle(const SE_ScenarioObjectState& esminiState);
    acc::data::SceneContext translateScene();
};

} // namespace acc::adapters
```

### carmaker_adapter.h

```cpp
namespace acc::adapters {

// Adapter for IPG CarMaker simulator
class CarMakerAdapter : public ISimulator {
public:
    struct Config {
        std::string projectPath;
        std::string testrunName;
        std::string vehicleModel;
        bool useIPG;  // Use IPG communication or direct API
        int port;     // For IPG communication
    };
    
    explicit CarMakerAdapter(const Config& config);
    ~CarMakerAdapter() override;
    
    // ISimulator implementation
    bool initialize() override;
    void shutdown() override;
    
    bool step(double dt) override;
    bool isRunning() const override;
    double getTime() const override;
    void pause() override;
    void resume() override;
    
    bool extractVehicleStates(std::vector<acc::data::VehicleState>& vehicles) override;
    bool extractSceneContext(acc::data::SceneContext& scene) override;
    int32_t getEgoVehicleId() const override;
    int32_t getVehicleCount() const override;
    
    bool applySpeedControl(int32_t vehicleId, double speed) override;
    bool applyAccelerationControl(int32_t vehicleId, double accel) override;
    bool applyPositionControl(int32_t vehicleId, double x, double y, double z,
                             double heading, double pitch, double roll) override;
    
    bool supportsOSI() const override { return false; }
    bool supportsExternalControl() const override { return true; }
    const char* getName() const override { return "CarMaker"; }
    
    // CarMaker-specific methods
    bool connectIPG();
    bool loadTestrun(const std::string& testrun);
    bool setDrivingManeuver(int maneuverType);
    
private:
    Config config_;
    void* cmHandle_;  // CarMaker API handle
    void* ipgHandle_; // IPG communication handle
    int32_t egoId_;
    bool connected_;
    
    // Translation helpers (CarMaker → acc::data)
    acc::data::VehicleState translateVehicleFromCM(const void* cmVehicle);
    acc::data::SceneContext translateSceneFromCM();
    
    // Control helpers (acc::data → CarMaker)
    bool applyControlToCM(int32_t vehicleId, const acc::data::ControlCommand& cmd);
};

} // namespace acc::adapters
```

### simulator_factory.h

```cpp
namespace acc::adapters {

// Factory for creating simulator adapters
class SimulatorFactory {
public:
    enum class Type {
        ESMINI,
        CARMAKER,
        CUSTOM
    };
    
    // Create from type
    static std::unique_ptr<ISimulator> create(Type type, const std::string& config);
    
    // Create from configuration file
    static std::unique_ptr<ISimulator> createFromConfig(const std::string& configFile);
    
    // Register custom simulator
    using CreatorFunc = std::function<std::unique_ptr<ISimulator>(const std::string&)>;
    static void registerSimulator(const std::string& name, CreatorFunc creator);
    
private:
    static std::map<std::string, CreatorFunc> registry_;
};

} // namespace acc::adapters
```

### ipc_adapter.h

```cpp
namespace acc::adapters {

// Bidirectional IPC adapter - interfaces with external ACC applications
// Publishes perception data TO external ACC
// Receives control commands FROM external ACC
class IPCAdapter {
public:
    enum class Protocol {
        SHARED_MEMORY,  // Fast, same machine
        UNIX_SOCKET,    // Local, flexible
        TCP_SOCKET,     // Network capable
        ZMQ,            // Pub/sub pattern
        COMMONAPI       // SOME/IP (automotive standard)
    };
    
    struct Config {
        std::string channelName;
        Protocol protocol;
        bool isServer;  // true = this process creates channel
        uint32_t port;  // for socket protocols
        size_t bufferSize;
        bool blocking;  // blocking vs non-blocking receive
    };
    
    explicit IPCAdapter(const Config& config);
    ~IPCAdapter();
    
    // Lifecycle
    bool initialize();
    void shutdown();
    
    // PUBLISH DATA (to external ACC application)
    // Send perception data for external ACC to process
    bool publishFrame(const acc::data::DataFrame& frame);
    bool publishVehicleState(const acc::data::VehicleState& vehicle);
    bool publishSceneContext(const acc::data::SceneContext& scene);
    
    // RECEIVE COMMANDS (from external ACC application)
    // Receive control decisions from external ACC
    bool receiveCommand(acc::data::ControlCommand& cmd);
    bool hasCommand() const;  // Check without blocking
    
    // BIDIRECTIONAL: Publish + Receive in one call
    // Send perception data, wait for control command
    bool exchangeData(const acc::data::DataFrame& frame, 
                     acc::data::ControlCommand& cmd,
                     double timeoutMs = 10.0);
    
    // Batch operations for efficiency
    bool publishBatch(const std::vector<acc::data::VehicleState>& vehicles);
    bool receiveBatch(std::vector<acc::data::ControlCommand>& commands);
    
    // Status
    bool isConnected() const;
    size_t clientCount() const;  // Number of connected external apps
    uint64_t publishCount() const;
    uint64_t receiveCount() const;
    
    // Statistics
    double avgPublishLatency() const;  // ms
    double avgReceiveLatency() const;  // ms
    
private:
    Config config_;
    void* handle_;  // Protocol-specific handle
    bool connected_;
    
    // Protocol implementations
    class SharedMemoryChannel;
    class SocketChannel;
    class ZMQChannel;
    class CommonAPIChannel;
    
    std::unique_ptr<void, void(*)(void*)> channel_;
    
    // Serialization helpers
    bool serializeFrame(const acc::data::DataFrame& frame, uint8_t* buffer, size_t& size);
    bool deserializeCommand(const uint8_t* buffer, size_t size, acc::data::ControlCommand& cmd);
    
    // Statistics
    uint64_t publishCount_;
    uint64_t receiveCount_;
    double totalPublishLatency_;
    double totalReceiveLatency_;
};

// Helper: System for IPC-based control (external ACC replaces ControlSystem)
class IPCControlSystem : public acc::systems::ISystem {
public:
    explicit IPCControlSystem(IPCAdapter* ipc);
    
    void process(acc::data::DataRegistry& registry) override;
    const char* name() const override { return "IPCControlSystem"; }
    
    // Configuration
    void setTimeout(double timeoutMs);  // How long to wait for external command
    void setFallbackBehavior(bool enabled);  // Use default ACC if IPC fails
    
private:
    IPCAdapter* ipc_;
    double timeoutMs_;
    bool fallbackEnabled_;
    
    // Fallback ACC (if external ACC disconnects)
    std::unique_ptr<acc::systems::ControlSystem> fallbackController_;
};

} // namespace acc::adapters
```

### storage_adapter.h

```cpp
namespace acc::adapters {

// Storage adapter for data recording/replay
class StorageAdapter {
public:
    enum class Mode { RECORD, REPLAY };
    
    explicit StorageAdapter(Mode mode, const std::string& filepath);
    ~StorageAdapter();
    
    // Recording
    bool record(const acc::data::DataFrame& frame);
    void flush();
    
    // Replay
    bool replay(acc::data::DataFrame& frame);
    bool seek(uint64_t frameNumber);
    bool hasNext() const;
    
    // Metadata
    uint64_t frameCount() const;
    double duration() const;
    
private:
    Mode mode_;
    std::string filepath_;
    void* impl_;  // Format-specific implementation (binary, HDF5, etc.)
};

} // namespace acc::adapters
```

## Data Flow Examples

### Example 1: Basic ACC Pipeline with esmini

```cpp
using namespace acc;

int main() {
    // Initialize esmini simulator
    auto simulator = std::make_unique<adapters::EsminiAdapter>("scenario.xosc");
    simulator->setHeadless(false);
    simulator->disableControllers(false);
    
    if (!simulator->initialize()) {
        return -1;
    }
    
    // Create data registry
    data::DataRegistry registry;
    
    // Build pipeline (simulator-agnostic)
    auto pipeline = pipeline::PipelineBuilder(simulator.get())
        .extract()
        .transform([](data::DataFrame& frame) {
            systems::transforms::computeRelativeStates(frame);
            systems::transforms::filterByDistance(frame, 100.0);
        })
        .track()
        .control(data::ACCParameters{
            .targetSpeed = 20.0,
            .safeTimeGap = 2.0,
            .minDistance = 10.0,
            .maxAccel = 2.0,
            .maxDecel = 6.0,
            .comfortDecel = 3.0,
            .lateralTolerance = 2.0
        })
        .command()
        .build();
    
    // Main loop
    while (simulator->isRunning()) {
        pipeline.execute(registry);
        simulator->step(0.01);
        registry.advanceFrame();
    }
    
    simulator->shutdown();
    pipeline.printStats();
    return 0;
}
```

### Example 1b: Same Pipeline with CarMaker

```cpp
using namespace acc;

int main() {
    // Initialize CarMaker simulator (same pipeline!)
    adapters::CarMakerAdapter::Config cmConfig{
        .projectPath = "/path/to/carmaker/project",
        .testrunName = "ACC_Test",
        .vehicleModel = "Sedan_Medium",
        .useIPG = true,
        .port = 16660
    };
    
    auto simulator = std::make_unique<adapters::CarMakerAdapter>(cmConfig);
    
    if (!simulator->initialize()) {
        return -1;
    }
    
    // Create data registry
    data::DataRegistry registry;
    
    // Build pipeline (IDENTICAL to esmini example!)
    auto pipeline = pipeline::PipelineBuilder(simulator.get())
        .extract()
        .transform([](data::DataFrame& frame) {
            systems::transforms::computeRelativeStates(frame);
            systems::transforms::filterByDistance(frame, 100.0);
        })
        .track()
        .control(data::ACCParameters{
            .targetSpeed = 20.0,
            .safeTimeGap = 2.0,
            .minDistance = 10.0,
            .maxAccel = 2.0,
            .maxDecel = 6.0,
            .comfortDecel = 3.0,
            .lateralTolerance = 2.0
        })
        .command()
        .build();
    
    // Main loop (IDENTICAL!)
    while (simulator->isRunning()) {
        pipeline.execute(registry);
        simulator->step(0.01);
        registry.advanceFrame();
    }
    
    simulator->shutdown();
    pipeline.printStats();
    return 0;
}
```

### Example 1c: Simulator from Configuration

```cpp
using namespace acc;

int main(int argc, char* argv[]) {
    // Load simulator from config file
    auto simulator = adapters::SimulatorFactory::createFromConfig("simulator_config.yaml");
    
    if (!simulator || !simulator->initialize()) {
        LOG_ERROR("Failed to initialize simulator");
        return -1;
    }
    
    LOG_INFO("Using simulator: %s", simulator->getName());
    
    // Rest is identical regardless of simulator
    data::DataRegistry registry;
    
    auto pipeline = pipeline::PipelineBuilder(simulator.get())
        .extract()
        .transform(systems::transforms::computeRelativeStates)
        .track()
        .control(data::ACCParameters{/* ... */})
        .command()
        .build();
    
    while (simulator->isRunning()) {
        pipeline.execute(registry);
        simulator->step(0.01);
        registry.advanceFrame();
    }
    
    simulator->shutdown();
    return 0;
}
```

### Example 2: External ACC via IPC (Bidirectional)

```cpp
using namespace acc;

int main() {
    // Initialize simulator
    auto simulator = std::make_unique<adapters::EsminiAdapter>("scenario.xosc");
    simulator->initialize();
    
    // Setup bidirectional IPC for external ACC application
    adapters::IPCAdapter::Config ipcConfig{
        .channelName = "acc_data",
        .protocol = adapters::IPCAdapter::Protocol::SHARED_MEMORY,
        .isServer = true,  // We create the channel
        .port = 0,
        .bufferSize = 1024 * 1024,  // 1MB
        .blocking = false  // Non-blocking receive
    };
    
    adapters::IPCAdapter ipc(ipcConfig);
    ipc.initialize();
    
    data::DataRegistry registry;
    
    // Pipeline WITHOUT internal control - external ACC controls via IPC
    auto pipeline = pipeline::PipelineBuilder(simulator.get())
        .extract()
        .transform(systems::transforms::computeRelativeStates)
        .track()
        // NO .control() - external ACC handles this!
        .custom(std::make_unique<adapters::IPCControlSystem>(&ipc))
        .command()
        .build();
    
    LOG_INFO("Waiting for external ACC application to connect...");
    
    while (simulator->isRunning()) {
        // 1. Extract and process perception data
        pipeline.execute(registry);
        
        // 2. Publish perception data to external ACC
        auto& frame = registry.currentFrame();
        if (!ipc.publishFrame(frame)) {
            LOG_WARN("Failed to publish frame - external ACC disconnected?");
        }
        
        // 3. Receive control command from external ACC (handled by IPCControlSystem)
        // Command is applied by CommandSystem in pipeline
        
        simulator->step(0.01);
        registry.advanceFrame();
    }
    
    LOG_INFO("IPC stats: Pub=%lu, Recv=%lu, AvgLatency=%.2fms",
             ipc.publishCount(), ipc.receiveCount(), ipc.avgPublishLatency());
    
    return 0;
}
```

### Example 2b: External ACC Application (Python)

```python
#!/usr/bin/env python3
"""
External ACC application that connects via IPC
Receives perception data, computes control, sends commands back
"""

import acc_ipc  # Python wrapper for IPC adapter
import numpy as np

def compute_acc_control(frame):
    """Simple ACC algorithm in Python"""
    ego = frame.vehicles[0]
    
    # Find lead vehicle
    lead = None
    min_distance = float('inf')
    for vehicle in frame.vehicles[1:]:
        if vehicle.lane_id == ego.lane_id and vehicle.position.x > ego.position.x:
            distance = vehicle.position.x - ego.position.x
            if distance < min_distance:
                min_distance = distance
                lead = vehicle
    
    # ACC logic
    target_speed = 20.0  # m/s
    safe_gap = 2.0       # seconds
    
    if lead is None:
        # Cruise mode
        speed = target_speed
        accel = 0.0
    else:
        # Following mode
        time_gap = min_distance / max(ego.velocity.x, 0.1)
        if time_gap < safe_gap:
            # Too close - decelerate
            accel = -3.0
            speed = ego.velocity.x + accel * 0.01
        else:
            # Good gap - maintain or accelerate to target
            speed = min(target_speed, lead.velocity.x)
            accel = 0.0
    
    return speed, accel

def main():
    # Connect to ACC application via IPC
    ipc = acc_ipc.IPCAdapter({
        'channel_name': 'acc_data',
        'protocol': 'SHARED_MEMORY',
        'is_server': False,  # We're the client
        'blocking': True
    })
    
    if not ipc.initialize():
        print("Failed to connect to simulator")
        return
    
    print("Connected to simulator. Running external ACC...")
    
    try:
        while True:
            # 1. Receive perception data from simulator
            frame = ipc.receive_frame()
            if frame is None:
                break
            
            # 2. Compute ACC control
            speed, accel = compute_acc_control(frame)
            
            # 3. Send control command back to simulator
            command = acc_ipc.ControlCommand()
            command.vehicle_id = frame.vehicles[0].id
            command.mode = acc_ipc.ControlMode.SPEED
            command.target_speed = speed
            command.target_accel = accel
            command.timestamp = frame.timestamp
            
            if not ipc.send_command(command):
                print("Failed to send command")
                break
            
            # Optional: Print status
            if frame.frame_number % 100 == 0:
                print(f"Frame {frame.frame_number}: speed={speed:.1f}, accel={accel:.2f}")
    
    except KeyboardInterrupt:
        print("\nShutdown requested")
    
    finally:
        ipc.shutdown()
        print("External ACC disconnected")

if __name__ == '__main__':
    main()
```

### Example 2c: Synchronous Exchange Pattern

```cpp
using namespace acc;

int main() {
    auto simulator = std::make_unique<adapters::EsminiAdapter>("scenario.xosc");
    simulator->initialize();
    
    adapters::IPCAdapter ipc(/* config */);
    ipc.initialize();
    
    data::DataRegistry registry;
    
    // Simplified pipeline - no control or command stages
    // External ACC handles everything via IPC
    auto pipeline = pipeline::PipelineBuilder(simulator.get())
        .extract()
        .transform(systems::transforms::computeRelativeStates)
        .track()
        .build();
    
    while (simulator->isRunning()) {
        // Process perception
        pipeline.execute(registry);
        auto& frame = registry.currentFrame();
        
        // Synchronous exchange: send frame, wait for command (with timeout)
        acc::data::ControlCommand cmd;
        if (ipc.exchangeData(frame, cmd, 10.0)) {  // 10ms timeout
            // Got command from external ACC - apply it
            simulator->applySpeedControl(cmd.vehicleId, cmd.targetSpeed);
        } else {
            LOG_WARN("External ACC timeout - using fallback");
            // Apply safe default (e.g., maintain current speed)
        }
        
        simulator->step(0.01);
        registry.advanceFrame();
    }
    
    return 0;
}
```

### Example 3: Data Recording Pipeline

```cpp
using namespace acc;

int main() {
    adapters::EsminiAdapter esmini("scenario.xosc");
    adapters::StorageAdapter recorder(
        adapters::StorageAdapter::Mode::RECORD,
        "acc_data.bin");
    
    data::DataRegistry registry;
    
    auto pipeline = pipeline::PipelineBuilder()
        .extract(esmini.getEngine())
        .transform(systems::transforms::computeRelativeStates)
        .track()
        .custom(systems::makeSystem("recorder", 
            [&](data::DataRegistry& reg) {
                recorder.record(reg.currentFrame());
            }))
        .control(data::ACCParameters{})
        .command(esmini.getEngine())
        .build();
    
    while (esmini.isRunning()) {
        pipeline.execute(registry);
        esmini.step(0.01);
        registry.advanceFrame();
    }
    
    recorder.flush();
    return 0;
}
```

### Example 3: IPC Publishing Pipeline

```cpp
using namespace acc;

int main() {
    adapters::EsminiAdapter esmini("scenario.xosc");
    adapters::IPCAdapter ipc(
        adapters::IPCAdapter::Mode::PUBLISHER,
        "acc_data");
    
    data::DataRegistry registry;
    
    auto pipeline = pipeline::PipelineBuilder()
        .extract(esmini.getEngine())
        .transform(systems::transforms::computeRelativeStates)
        .track()
        .custom(systems::makeSystem("ipc_pub",
            [&](data::DataRegistry& reg) {
                ipc.publish(reg.currentFrame());
                ipc.publish(reg.systemState());
            }))
        .control(data::ACCParameters{})
        .command(esmini.getEngine())
        .build();
    
    while (esmini.isRunning()) {
        pipeline.execute(registry);
        esmini.step(0.01);
        registry.advanceFrame();
    }
    
    return 0;
}
```

### Example 4: Custom Processing System

```cpp
using namespace acc;

// Custom system - pure data processing
class CollisionDetectionSystem : public systems::ISystem {
public:
    void process(data::DataRegistry& registry) override {
        auto& frame = registry.currentFrame();
        auto& ego = frame.ego();
        
        for (const auto& rel : frame.relatives) {
            if (rel.longitudinalDist < 5.0 && 
                std::abs(rel.lateralDist) < 2.0) {
                // Collision imminent - update ACC state
                auto& state = registry.systemState();
                state.mode = data::ACCMode::EMERGENCY;
                break;
            }
        }
    }
    
    const char* name() const override { return "CollisionDetection"; }
};

int main() {
    adapters::EsminiAdapter esmini("scenario.xosc");
    data::DataRegistry registry;
    
    auto pipeline = pipeline::PipelineBuilder()
        .extract(esmini.getEngine())
        .transform(systems::transforms::computeRelativeStates)
        .track()
        .custom(std::make_unique<CollisionDetectionSystem>())
        .control(data::ACCParameters{})
        .command(esmini.getEngine())
        .build();
    
    while (esmini.isRunning()) {
        pipeline.execute(registry);
        esmini.step(0.01);
        registry.advanceFrame();
    }
    
    return 0;
}
```

## Configuration

### simulator_config.yaml

```yaml
# Simulator selection and configuration
simulator:
  type: "esmini"  # Options: esmini, carmaker, custom
  
  # esmini-specific config
  esmini:
    scenario_file: "scenarios/acc_scenario.xosc"
    headless: false
    disable_controllers: false
    
  # CarMaker-specific config
  carmaker:
    project_path: "/path/to/carmaker/project"
    testrun: "ACC_Test"
    vehicle_model: "Sedan_Medium"
    use_ipg: true
    ipg_port: 16660
    
  # Common simulation parameters
  timestep: 0.01
  max_duration: 60.0
```

### pipeline_config.yaml

```yaml
pipeline:
  stages:
    - name: extraction
      enabled: true
      
    - name: transform
      enabled: true
      transforms:
        - type: relative_states
        - type: ego_relative_coords
        - type: filter_distance
          max_distance: 100.0
        - type: filter_fov
          fov_angle: 180.0
          
    - name: tracking
      enabled: true
      history_size: 100
      
    - name: control
      enabled: true
      
    - name: command
      enabled: true
      smoothing: true
      smoothing_factor: 0.1

ipc:
  enabled: false
  channel: "acc_data"
  publish_rate: 100  # Hz
  
recording:
  enabled: false
  output_file: "acc_recording.bin"
  compress: true
```

### acc_params.yaml

```yaml
acc:
  target_speed: 20.0      # m/s
  safe_time_gap: 2.0      # seconds
  min_distance: 10.0      # meters
  max_accel: 2.0          # m/s²
  max_decel: 6.0          # m/s²
  comfort_decel: 3.0      # m/s²
  lateral_tolerance: 2.0  # meters
  
  # State machine
  activation_speed: 5.0   # m/s
  deactivation_speed: 1.0 # m/s
  
  # Safety
  emergency_brake_ttc: 1.5  # seconds
  emergency_brake_accel: 8.0  # m/s²
```

## IPC Protocol Details

### Shared Memory Layout (Fast, Local)

```cpp
struct SharedMemoryHeader {
    uint64_t writeSeq;      // Incremented by writer
    uint64_t readSeq;       // Incremented by reader
    uint32_t payloadSize;   // Bytes in payload
    uint32_t messageType;   // FRAME=1, COMMAND=2
    double timestamp;       // Message timestamp
    uint8_t payload[0];     // Flexible array member
};

// Double buffering for lock-free access
struct IPCChannel {
    SharedMemoryHeader buffers[2];
    std::atomic<int> activeBuffer;
};
```

### Message Format (Binary Serialization)

```cpp
// Frame message: ~2KB typical
struct FrameMessage {
    uint32_t magic;         // 0xACCDATA
    uint32_t version;       // Protocol version
    double timestamp;
    uint64_t frameNumber;
    uint32_t vehicleCount;
    VehicleState vehicles[MAX_VEHICLES];  // Fixed array
    SceneContext scene;
    uint32_t checksum;      // CRC32
};

// Command message: ~64 bytes
struct CommandMessage {
    uint32_t magic;         // 0xACCCMD
    uint32_t version;
    double timestamp;
    ControlCommand command;
    uint32_t checksum;
};
```

### CommonAPI/SOME-IP Integration (Automotive Standard)

For production automotive systems using SOME/IP:

```cpp
// acc_someip.fidl
package org.acc.interface

interface ACCService {
    version { major 1 minor 0 }
    
    // Method: Send frame, receive command
    method control {
        in {
            DataFrame frame
        }
        out {
            ControlCommand command
        }
    }
    
    // Broadcast: Continuous data stream
    broadcast frameUpdate {
        out {
            DataFrame frame
        }
    }
    
    // Attribute: ACC parameters
    attribute ACCParameters params
}
```

## Implementation Phases

### Phase 1: Data Layer (3-4 hours)
**Goal:** Define all data structures

**Tasks:**
1. Implement data structures (vehicle, scene, control, state)
2. Implement DataFrame and RingBuffer
3. Implement DataRegistry
4. Add unit tests for data structures
5. Verify memory layout and alignment

**Deliverables:**
- libaccdata.a (static library)
- All data structures with tests
- Zero dependencies

### Phase 2: Systems Layer (4-5 hours)
**Goal:** Implement processing systems

**Tasks:**
1. Implement system interface
2. Implement ExtractionSystem (esmini → acc::data)
3. Implement transform functions
4. Implement TrackingSystem
5. Implement ControlSystem (ACC algorithm)
6. Implement CommandSystem
7. Unit tests for each system

**Deliverables:**
- libaccsystems.a
- All systems tested independently
- Depends only on libaccdata

### Phase 3: Pipeline Layer (2-3 hours)
**Goal:** Create pipeline orchestration

**Tasks:**
1. Implement Stage wrapper
2. Implement Pipeline class
3. Implement PipelineBuilder
4. Add configuration support
5. Add profiling/timing

**Deliverables:**
- libaccpipeline.a
- Pipeline builder working
- Configuration loading

### Phase 4: Adapters (2-3 hours)
**Goal:** External interfaces

**Tasks:**
1. Implement EsminiAdapter
2. Implement StorageAdapter (binary format)
3. Implement IPCAdapter skeleton
4. Test adapters independently

**Deliverables:**
- libaccadapters.a
- Working esmini integration
- Data recording/replay

### Phase 5: Application (2-3 hours)
**Goal:** Complete ACC application

**Tasks:**
1. Implement main application
2. Wire up pipeline with esmini
3. Add command-line interface
4. Test with acc_scenario.xosc
5. Validate against osi2

**Deliverables:**
- acc_app executable
- Matches osi2 behavior
- End-to-end working

### Phase 6: Testing & Polish (2-3 hours)
**Goal:** Quality and documentation

**Tasks:**
1. Integration tests
2. Performance benchmarks
3. Documentation
4. Examples
5. README

**Deliverables:**
- Test suite
- Documentation
- Examples

## Total Estimated Effort: 15-21 hours

## Simulator Abstraction Benefits

### Key Advantages

1. **Simulator Independence**
   - Core ACC logic unchanged when switching simulators
   - Data structures (acc::data::*) are simulator-agnostic
   - Pipeline remains identical across simulators
   - Only adapter implementation changes

2. **Easy Migration**
   ```cpp
   // From esmini to CarMaker: Just change 1 line!
   // auto sim = std::make_unique<EsminiAdapter>("scenario.xosc");
   auto sim = std::make_unique<CarMakerAdapter>(cmConfig);
   // Everything else stays the same
   ```

3. **Testing Flexibility**
   - Mock simulator for unit testing
   - Record/replay for regression testing
   - Switch between simulators without code changes

4. **Multi-Simulator Support**
   - Run same ACC on different simulators
   - Compare behavior across platforms
   - Validate consistency

### Simulator Comparison Matrix

| Feature | esmini | CarMaker | Custom |
|---------|--------|----------|--------|
| OSI Support | ✓ | ✗ | Depends |
| External Control | ✓ | ✓ | Depends |
| Vehicle Dynamics | Basic | Advanced | Varies |
| Scenario Format | OpenSCENARIO | TestRun | Custom |
| Real-time | ✓ | ✓ | Varies |
| Cost | Free | Commercial | Varies |

### Implementation Checklist for New Simulator

To add a new simulator, implement:

```cpp
class MySimulatorAdapter : public ISimulator {
    // Lifecycle (3 methods)
    bool initialize() override;
    void shutdown() override;
    bool step(double dt) override;
    
    // Data extraction (4 methods)
    bool extractVehicleStates(vector<VehicleState>&) override;
    bool extractSceneContext(SceneContext&) override;
    int32_t getEgoVehicleId() const override;
    int32_t getVehicleCount() const override;
    
    // Control application (3 methods)
    bool applySpeedControl(int32_t, double) override;
    bool applyAccelerationControl(int32_t, double) override;
    bool applyPositionControl(int32_t, ...) override;
    
    // Capabilities (3 methods)
    bool supportsOSI() const override;
    bool supportsExternalControl() const override;
    const char* getName() const override;
};
```

Total: **13 methods** to implement full simulator support!

## Key Advantages of Data-Centric Design

### 1. Performance
- **Cache-Friendly**: Contiguous data, predictable access patterns
- **Zero-Copy**: Data structures designed for in-place processing
- **Parallelization**: Easy to parallelize pure functions on data
- **SIMD-Ready**: Aligned data structures for vectorization

### 2. Testability  
- **Pure Functions**: Systems are stateless, easy to test
- **Mock Data**: Just create test DataFrames
- **Deterministic**: Same input → same output
- **Isolated**: Test systems independently

### 3. Flexibility
- **Composable**: Mix and match systems in pipeline
- **Reusable**: Systems work with any data source
- **Extensible**: Add new systems without changing existing ones
- **Configurable**: Pipeline structure from configuration

### 4. IPC/Network
- **Serializable**: Data structures are POD
- **Versioned**: Reserved fields for evolution
- **Efficient**: Direct memory copy possible
- **Standard**: Works with any IPC mechanism

### 5. Debugging
- **Inspectable**: All data visible and accessible
- **Recordable**: Easy to record/replay data
- **Analyzable**: Data can be dumped, plotted
- **Traceable**: Clear data flow path

## Comparison: OOP vs Data-Centric

| Aspect | OOP Approach | Data-Centric Approach |
|--------|-------------|----------------------|
| Organization | Object hierarchies | Data + functions |
| State | Encapsulated in objects | Explicit in data structures |
| Coupling | Objects call each other | Data flows through pipeline |
| Testing | Mock complex objects | Test pure functions |
| Performance | Virtual calls, scattered data | Direct calls, contiguous data |
| Serialization | Custom per class | Direct memory copy |
| Parallelization | Thread-safety needed | Natural data parallelism |
| Debugging | Hidden state | Visible data |

## Success Criteria

1. ✅ Builds successfully on Linux
2. ✅ Runs acc_scenario.xosc without errors
3. ✅ Ego vehicle follows target maintaining safe distance
4. ✅ Behavior matches osi2 implementation
5. ✅ Configurable pipeline and parameters
6. ✅ Clean, documented code
7. ✅ Data structures are POD and serializable
8. ✅ Systems are pure and testable
9. ✅ Pipeline is composable and extensible
10. ✅ Performance meets targets (< 1ms per frame)
11. ✅ IPC-ready data structures
12. ✅ Recording/replay functional

## Next Steps

Ready to begin Phase 1: Implement the data layer with all core data structures?

#### SimulationEngine
```cpp
namespace esmini_wrapper {

class SimulationEngine {
public:
    bool initialize(const std::string& scenarioFile, 
                   bool headless = false,
                   bool disableControllers = false);
    bool step(float dt);
    bool isRunning() const;
    void shutdown();
    
    int getNumberOfObjects() const;
    bool getObjectState(int id, SE_ScenarioObjectState& state);
    
    // Direct OSI access
    const char* getOSIGroundTruthRaw() const;
    const char* getOSIGroundTruth(int& size);
};

} // namespace esmini_wrapper
```

#### OSIAccess
```cpp
namespace esmini_wrapper {

class OSIAccess {
public:
    explicit OSIAccess(SimulationEngine& engine);
    
    // Raw OSI protobuf access
    const osi3::GroundTruth* getGroundTruth();
    
    // Convenience accessors
    int getMovingObjectCount() const;
    const osi3::MovingObject* getMovingObject(int index) const;
};

} // namespace esmini_wrapper
```

---

### Layer 2a: Abstraction - libperception

**Purpose:** Abstract perception data with transformation pipeline
**Dependencies:** libesmini_wrapper, OSI protobuf

#### IPerceptionProvider (Interface)
```cpp
namespace perception {

// Interface to abstract data source
class IPerceptionProvider {
public:
    virtual ~IPerceptionProvider() = default;
    virtual bool update() = 0;
    virtual const osi3::GroundTruth* getRawData() const = 0;
};

// Implementation for esmini
class EsminiPerceptionProvider : public IPerceptionProvider {
public:
    explicit EsminiPerceptionProvider(esmini_wrapper::OSIAccess& osi);
    bool update() override;
    const osi3::GroundTruth* getRawData() const override;
private:
    esmini_wrapper::OSIAccess& osi_;
};

} // namespace perception
```

#### PerceptionModule
```cpp
namespace perception {

// Uses common::PerceptionData as the primary data structure
using PerceptionData = common::PerceptionData;
using VehicleState = common::VehicleState;
using TrackedVehicle = common::TrackedVehicle;

class PerceptionModule {
public:
    explicit PerceptionModule(std::unique_ptr<IPerceptionProvider> provider);
    
    // Update and retrieve using ACC data structures
    bool update();
    const PerceptionData& getLatestData() const;
    
    // Add data transformers
    void addTransformer(std::unique_ptr<IDataTransformer> transformer);
    
    // Access specific components
    const VehicleState& getEgoState() const;
    const std::vector<TrackedVehicle>& getTrackedVehicles() const;
    
private:
    std::unique_ptr<IPerceptionProvider> provider_;
    std::vector<std::unique_ptr<IDataTransformer>> transformers_;
    PerceptionData currentData_;
    
    // Translation happens here
    PerceptionData extractAndTranslate();
    PerceptionData applyTransformations(PerceptionData data);
};

} // namespace perception
```

#### DataTransformers
```cpp
namespace perception {

using PerceptionData = common::PerceptionData;

// Transformer interface for data pipeline (uses ACC data structures)
class IDataTransformer {
public:
    virtual ~IDataTransformer() = default;
    virtual PerceptionData transform(const PerceptionData& input) = 0;
};

// Example transformers
class CoordinateTransformer : public IDataTransformer {
public:
    enum class CoordSystem { GLOBAL, EGO_RELATIVE, ROAD_RELATIVE };
    CoordinateTransformer(int32_t egoId, CoordSystem target);
    PerceptionData transform(const PerceptionData& input) override;
};

class VehicleFilterTransformer : public IDataTransformer {
public:
    VehicleFilterTransformer(double maxDistance, double fovAngle);
    PerceptionData transform(const PerceptionData& input) override;
};

class SmoothingTransformer : public IDataTransformer {
public:
    explicit SmoothingTransformer(int windowSize);
    PerceptionData transform(const PerceptionData& input) override;
};

class RelativeStateCalculator : public IDataTransformer {
public:
    // Calculates all relative states based on ego position
    PerceptionData transform(const PerceptionData& input) override;
};

} // namespace perception
```

#### VehicleTracker
```cpp
namespace perception {

using TrackedVehicle = common::TrackedVehicle;
using PerceptionData = common::PerceptionData;

class VehicleTracker {
public:
    void update(const PerceptionData& data);
    
    const TrackedVehicle* getLeadVehicle() const;
    const TrackedVehicle* getVehicle(int32_t id) const;
    const std::vector<TrackedVehicle>& getAllVehicles() const;
    
    // History access
    bool getHistory(int32_t id, std::vector<common::VehicleState>& history, 
                    int maxFrames = 10) const;
    
private:
    std::vector<TrackedVehicle> trackedVehicles_;
    std::map<int32_t, std::deque<common::VehicleState>> history_;
    int32_t egoId_;
    
    void updateTracking(const PerceptionData& data);
    void pruneHistory();
};

} // namespace perception
```

---

### Layer 2b: Abstraction - libcontrol

**Purpose:** Abstract vehicle control interface
**Dependencies:** libesmini_wrapper

#### IControlTarget (Interface)
```cpp
namespace control {

// Interface to abstract control target
class IControlTarget {
public:
    virtual ~IControlTarget() = default;
    virtual bool applySpeed(int objectId, float speed) = 0;
    virtual bool applyAcceleration(int objectId, float accel) = 0;
    virtual bool applyPosition(int objectId, float x, float y, float h) = 0;
};

// Implementation for esmini
class EsminiControlTarget : public IControlTarget {
public:
    explicit EsminiControlTarget(esmini_wrapper::SimulationEngine& engine);
    bool applySpeed(int objectId, float speed) override;
    bool applyAcceleration(int objectId, float accel) override;
    bool applyPosition(int objectId, float x, float y, float h) override;
private:
    esmini_wrapper::SimulationEngine& engine_;
};

} // namespace control
```

#### ControlModule
```cpp
namespace control {

using ControlCommand = common::ControlCommand;

class ControlModule {
public:
    explicit ControlModule(std::unique_ptr<IControlTarget> target);
    
    bool applyControl(int32_t objectId, const ControlCommand& cmd);
    void enableSmoothing(bool enable, double timeConstant = 0.1);
    
    // Get last applied command
    const ControlCommand* getLastCommand(int32_t objectId) const;
    
private:
    std::unique_ptr<IControlTarget> target_;
    bool smoothingEnabled_;
    double smoothingTimeConstant_;
    
    std::map<int32_t, ControlCommand> lastCommands_;
    
    ControlCommand smoothCommand(int32_t objectId, const ControlCommand& cmd);
};

} // namespace control
```

---

### Layer 3: Business Logic - libcontrollers

**Purpose:** Controller algorithms
**Dependencies:** libperception, libcontrol

#### IController (Interface)
```cpp
namespace controllers {

using PerceptionData = common::PerceptionData;
using ControlCommand = common::ControlCommand;
using ACCState = common::ACCState;

class IController {
public:
    virtual ~IController() = default;
    
    virtual bool initialize(const common::Config& config) = 0;
    
    // Compute control using ACC data structures
    virtual ControlCommand compute(
        const PerceptionData& perception,
        int32_t controlledVehicleId) = 0;
    
    // Get current controller state
    virtual ACCState getState() const = 0;
    
    virtual void reset() = 0;
    virtual std::string getName() const = 0;
};

} // namespace controllers
```

#### ACCController
```cpp
namespace controllers {

using PerceptionData = common::PerceptionData;
using ControlCommand = common::ControlCommand;
using ACCState = common::ACCState;
using VehicleState = common::VehicleState;
using TrackedVehicle = common::TrackedVehicle;

class ACCController : public IController {
public:
    struct Parameters {
        double targetSpeed;      // m/s
        double safeTimeGap;      // seconds
        double minDistance;      // meters
        double maxAccel;         // m/s²
        double maxDecel;         // m/s²
        double comfortDecel;     // m/s²
        double lateralTolerance; // meters (for lead detection)
    };
    
    explicit ACCController(const Parameters& params = Parameters{});
    
    bool initialize(const common::Config& config) override;
    
    ControlCommand compute(
        const PerceptionData& perception,
        int32_t controlledVehicleId) override;
    
    ACCState getState() const override;
    
    void reset() override;
    std::string getName() const override { return "ACCController"; }
    
    // Parameter access
    void setParameters(const Parameters& params);
    const Parameters& getParameters() const;
    
private:
    Parameters params_;
    ACCState state_;
    
    double computeDesiredDistance(double egoSpeed) const;
    double computeDesiredSpeed(const VehicleState& ego,
                              const TrackedVehicle& lead) const;
    ControlCommand computeCruiseControl(const VehicleState& ego);
    ControlCommand computeFollowControl(
        const VehicleState& ego,
        const TrackedVehicle& lead);
    
    void updateState(const PerceptionData& perception, 
                    const ControlCommand& command);
};

} // namespace controllers
```

#### ControllerFactory
```cpp
namespace controllers {

class ControllerFactory {
public:
    using ControllerCreator = std::function<std::unique_ptr<IController>()>;
    
    static ControllerFactory& instance();
    
    void registerController(const std::string& name, ControllerCreator creator);
    std::unique_ptr<IController> create(const std::string& name);
    
    std::vector<std::string> getAvailableControllers() const;
    
private:
    ControllerFactory() = default;
    std::map<std::string, ControllerCreator> creators_;
};

// Macro for easy registration
#define REGISTER_CONTROLLER(Name, Class) \
    namespace { \
        struct Class##Registrar { \
            Class##Registrar() { \
                ControllerFactory::instance().registerController(Name, \
                    []() { return std::make_unique<Class>(); }); \
            } \
        }; \
        static Class##Registrar g_##Class##Registrar; \
    }

} // namespace controllers
```

---

### Layer 4: Application - acc_application

**Purpose:** Main application that ties everything together
**Dependencies:** All libraries

#### Main Application
```cpp
namespace app {

class ACCApplication {
public:
    ACCApplication();
    ~ACCApplication();
    
    bool initialize(const std::string& configFile);
    int run();
    void shutdown();
    
private:
    // Libraries
    std::unique_ptr<esmini_wrapper::SimulationEngine> simEngine_;
    std::unique_ptr<esmini_wrapper::OSIAccess> osiAccess_;
    std::unique_ptr<perception::PerceptionModule> perception_;
    std::unique_ptr<perception::VehicleTracker> tracker_;
    std::unique_ptr<control::ControlModule> control_;
    std::unique_ptr<controllers::IController> controller_;
    
    // Configuration
    common::Config config_;
    int controlledVehicleId_;
    double timestep_;
    double maxDuration_;
    
    bool initializeLibraries();
    bool setupDataPipeline();
    void mainLoop();
    void cleanup();
};

} // namespace app
```

---

### Shared: libcommon

**Purpose:** Common utilities and ACC-specific data structures
**Dependencies:** None (except standard library)

#### ACC Data Structures

Custom data structures independent of esmini/OSI for IPC communication:

```cpp
namespace common {

// Core ACC data structures - designed for serialization and IPC

struct Vector3D {
    double x;
    double y;
    double z;
    
    Vector3D() : x(0), y(0), z(0) {}
    Vector3D(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
};

struct Orientation {
    double heading;  // yaw (rad)
    double pitch;    // rad
    double roll;     // rad
    
    Orientation() : heading(0), pitch(0), roll(0) {}
    Orientation(double h, double p, double r) : heading(h), pitch(p), roll(r) {}
};

struct BoundingBox {
    double length;   // m
    double width;    // m
    double height;   // m
    Vector3D center; // Center offset from reference point
    
    BoundingBox() : length(0), width(0), height(0) {}
};

struct VehicleState {
    // Identity
    int32_t id;
    std::string name;
    
    // Position (global coordinates)
    Vector3D position;
    Orientation orientation;
    
    // Motion
    double speed;           // m/s (scalar)
    Vector3D velocity;      // m/s (vector)
    Vector3D acceleration;  // m/s²
    
    // Geometry
    BoundingBox boundingBox;
    
    // Road context (optional)
    int32_t roadId;
    int32_t laneId;
    double laneOffset;      // m (lateral offset from lane center)
    double sCoordinate;     // m (longitudinal position)
    
    // Timestamp
    double timestamp;       // seconds
    
    VehicleState() 
        : id(-1), speed(0), roadId(-1), laneId(0), 
          laneOffset(0), sCoordinate(0), timestamp(0) {}
};

struct RelativeState {
    // Relative to ego vehicle
    double longitudinalDistance;  // m (positive = ahead)
    double lateralDistance;       // m (positive = left)
    double relativeSpeed;         // m/s (positive = approaching)
    double relativeHeading;       // rad
    
    // Time-based metrics
    double timeToCollision;       // s (negative = N/A)
    double timeHeadway;           // s (negative = N/A)
    
    RelativeState() 
        : longitudinalDistance(0), lateralDistance(0), 
          relativeSpeed(0), relativeHeading(0),
          timeToCollision(-1), timeHeadway(-1) {}
};

struct TrackedVehicle {
    VehicleState current;
    VehicleState previous;
    RelativeState relative;  // Relative to ego
    
    // Tracking quality
    int trackingFrames;
    double confidence;
    
    TrackedVehicle() : trackingFrames(0), confidence(1.0) {}
};

struct PerceptionData {
    // Timestamp
    double timestamp;
    uint64_t frameNumber;
    
    // Ego vehicle
    VehicleState ego;
    
    // Other vehicles
    std::vector<TrackedVehicle> trackedVehicles;
    
    // Scene context
    double roadCurvature;
    double speedLimit;
    
    PerceptionData() 
        : timestamp(0), frameNumber(0), 
          roadCurvature(0), speedLimit(0) {}
    
    // Helper methods
    const TrackedVehicle* findById(int32_t id) const;
    const TrackedVehicle* getLeadVehicle() const;
    std::vector<const TrackedVehicle*> getVehiclesInLane(int32_t laneId) const;
};

struct ControlCommand {
    enum class Mode {
        SPEED,         // Target speed control
        ACCELERATION,  // Target acceleration
        THROTTLE_BRAKE // Direct pedal control
    };
    
    Mode mode;
    
    // Control values (interpretation depends on mode)
    union {
        double targetSpeed;      // m/s (for SPEED mode)
        double targetAccel;      // m/s² (for ACCELERATION mode)
        struct {
            double throttle;     // [0, 1]
            double brake;        // [0, 1]
        } pedals;                // (for THROTTLE_BRAKE mode)
    };
    
    double steering;             // [-1, 1] (optional)
    double timestamp;            // seconds
    
    ControlCommand() : mode(Mode::SPEED), targetSpeed(0), steering(0), timestamp(0) {}
    
    static ControlCommand makeSpeed(double speed, double time = 0);
    static ControlCommand makeAcceleration(double accel, double time = 0);
    static ControlCommand makeThrottleBrake(double throttle, double brake, double time = 0);
};

struct ACCState {
    enum class Mode {
        OFF,
        STANDBY,
        CRUISE,
        FOLLOWING,
        EMERGENCY_BRAKE
    };
    
    Mode mode;
    bool active;
    
    // Current setpoints
    double targetSpeed;          // m/s
    double targetDistance;       // m
    double targetTimeGap;        // s
    
    // Target vehicle (if following)
    int32_t targetVehicleId;
    bool hasTarget;
    
    // Control outputs
    ControlCommand command;
    
    // Status
    std::string statusMessage;
    double timestamp;
    
    ACCState() 
        : mode(Mode::OFF), active(false),
          targetSpeed(0), targetDistance(0), targetTimeGap(0),
          targetVehicleId(-1), hasTarget(false), timestamp(0) {}
};

// IPC message wrapper
struct ACCMessage {
    enum class Type {
        PERCEPTION_UPDATE,
        CONTROL_COMMAND,
        ACC_STATE,
        CONFIG_UPDATE,
        STATUS_REQUEST,
        STATUS_RESPONSE
    };
    
    Type type;
    double timestamp;
    uint64_t sequenceNumber;
    
    // Payload (only one should be set based on type)
    std::shared_ptr<PerceptionData> perceptionData;
    std::shared_ptr<ControlCommand> controlCommand;
    std::shared_ptr<ACCState> accState;
    
    ACCMessage() : type(Type::PERCEPTION_UPDATE), timestamp(0), sequenceNumber(0) {}
};

} // namespace common
```

#### Data Translation

Translation layer from esmini/OSI to ACC data structures:

```cpp
namespace common {

class DataTranslator {
public:
    // Translate from esmini SE_ScenarioObjectState to VehicleState
    static VehicleState fromEsminiObjectState(const SE_ScenarioObjectState& esminiState);
    
    // Translate from OSI GroundTruth to PerceptionData
    static PerceptionData fromOSIGroundTruth(
        const osi3::GroundTruth& osiGT,
        int32_t egoId);
    
    // Translate from OSI MovingObject to VehicleState
    static VehicleState fromOSIMovingObject(const osi3::MovingObject& osiObj);
    
    // Compute relative state between two vehicles
    static RelativeState computeRelativeState(
        const VehicleState& ego,
        const VehicleState& target);
    
    // Convert ControlCommand to esmini format
    static bool applyToEsmini(
        const ControlCommand& cmd,
        int32_t objectId,
        void* esminiEngine);
};

} // namespace common
```

#### Logger
```cpp
namespace common {

class Logger {
public:
    enum class Level { DEBUG, INFO, WARN, ERROR };
    
    static Logger& instance();
    
    void setLevel(Level level);
    void setOutputFile(const std::string& filename);
    void enableConsole(bool enable);
    
    template<typename... Args>
    void debug(const std::string& fmt, Args&&... args);
    
    template<typename... Args>
    void info(const std::string& fmt, Args&&... args);
    
    template<typename... Args>
    void warn(const std::string& fmt, Args&&... args);
    
    template<typename... Args>
    void error(const std::string& fmt, Args&&... args);
    
private:
    Logger() = default;
    Level level_;
    std::ofstream file_;
    bool consoleEnabled_;
};

// Convenience macros
#define LOG_DEBUG(...) common::Logger::instance().debug(__VA_ARGS__)
#define LOG_INFO(...) common::Logger::instance().info(__VA_ARGS__)
#define LOG_WARN(...) common::Logger::instance().warn(__VA_ARGS__)
#define LOG_ERROR(...) common::Logger::instance().error(__VA_ARGS__)

} // namespace common
```

#### Config
```cpp
namespace common {

class Config {
public:
    bool loadFromFile(const std::string& filename);
    bool loadFromString(const std::string& yaml);
    
    template<typename T>
    T get(const std::string& key, const T& defaultValue) const;
    
    template<typename T>
    std::optional<T> get(const std::string& key) const;
    
    bool has(const std::string& key) const;
    
    // Section access
    Config getSection(const std::string& section) const;
    
private:
    // Implementation using yaml-cpp or similar
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace common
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

## Data Flow and Translation

### Runtime Data Translation

```
┌─────────────────────┐
│   esmini Runtime    │
│   (SE_* structs)    │
└──────────┬──────────┘
           │
           │ Raw API calls
           ▼
┌─────────────────────┐
│ libesmini_wrapper   │
│ (OSI GroundTruth)   │
└──────────┬──────────┘
           │
           │ Translation Layer
           ▼
┌─────────────────────┐
│  ACC Data Structs   │ ◄── Serializable, IPC-friendly
│  (common::*)        │
└──────────┬──────────┘
           │
           ├──────────────────┬─────────────────┐
           ▼                  ▼                 ▼
    ┌──────────┐      ┌─────────────┐   ┌──────────┐
    │Perception│      │ Controllers │   │ Control  │
    │  Module  │      │             │   │  Module  │
    └──────────┘      └─────────────┘   └──────────┘
           │                  │                 │
           └──────────────────┴─────────────────┘
                              │
                              ▼
                    ┌──────────────────┐
                    │   IPC Interface  │
                    │  (Future: SHM,   │
                    │   Socket, etc.)  │
                    └────────┬─────────┘
                             │
                             ▼
                    ┌──────────────────┐
                    │External Apps     │
                    │(Python, etc.)    │
                    └──────────────────┘
```

### Translation Example

```cpp
// In libesmini_wrapper - translation happens here
namespace esmini_wrapper {

class OSIAccess {
public:
    // Returns ACC data structures, not raw OSI
    common::PerceptionData getPerceptionData(int32_t egoId) {
        const osi3::GroundTruth* gt = getGroundTruth();
        
        // Translate from OSI to ACC format
        return common::DataTranslator::fromOSIGroundTruth(*gt, egoId);
    }
};

} // namespace esmini_wrapper
```

### Data Transformation Pipeline

The perception library operates on ACC data structures:

```cpp
// Setup transformation pipeline
auto perceptionModule = std::make_unique<perception::PerceptionModule>(
    std::make_unique<perception::EsminiPerceptionProvider>(osiAccess));

// All transformers work with common::PerceptionData
perceptionModule->addTransformer(
    std::make_unique<perception::CoordinateTransformer>(
        egoId, 
        perception::CoordinateTransformer::CoordSystem::EGO_RELATIVE));

perceptionModule->addTransformer(
    std::make_unique<perception::RelativeStateCalculator>());

perceptionModule->addTransformer(
    std::make_unique<perception::VehicleFilterTransformer>(
        100.0,  // max distance
        180.0)); // FOV angle

// Update and get ACC-formatted data
perceptionModule->update();
const common::PerceptionData& data = perceptionModule->getLatestData();

// Data is now ready for IPC transmission or local use
// All fields are simple types (double, int32_t, std::vector)
```

### Custom Transformers

External applications can add custom transformers:

```cpp
class MyCustomTransformer : public perception::IDataTransformer {
public:
    common::PerceptionData transform(
        const common::PerceptionData& input) override {
        common::PerceptionData output = input;
        
        // Your custom transformation logic on ACC data
        for (auto& vehicle : output.trackedVehicles) {
            // Transform position, velocity, etc.
            vehicle.current.position.x = applyCustomTransform(
                vehicle.current.position.x);
        }
        
        return output;
    }
};

// Use it
perceptionModule->addTransformer(std::make_unique<MyCustomTransformer>());
```

### IPC Preparation (Future)

The ACC data structures are designed for easy serialization:

```cpp
// Example: Future IPC interface
namespace ipc {

class ACCDataPublisher {
public:
    // Publish perception data to external apps
    void publish(const common::PerceptionData& data) {
        // Serialize to shared memory, socket, etc.
        // All types in common::* are POD-friendly
    }
    
    // Publish control commands
    void publish(const common::ControlCommand& cmd) {
        // ...
    }
    
    // Publish ACC state
    void publish(const common::ACCState& state) {
        // ...
    }
};

class ACCDataSubscriber {
public:
    // External apps can subscribe to data
    bool tryReceive(common::PerceptionData& data);
    bool tryReceive(common::ACCState& state);
};

} // namespace ipc
```

## Implementation Phases

### Phase 1: Foundation Library (libesmini_wrapper)
**Goal:** Create low-level esmini wrapper library

**Tasks:**
1. Set up CMake project structure with libraries
2. Implement SimulationEngine class
3. Implement OSIAccess class
4. Create library CMakeLists.txt with proper export/install
5. Test with minimal executable

**Deliverables:**
- libesmini_wrapper.so/.dll
- Public headers in include/
- Simple test app that loads scenario
- CMake find_package support

**Estimated Effort:** 3-4 hours

### Phase 2: Common Library (libcommon)
**Goal:** Create shared utilities library

**Tasks:**
1. Implement Logger class
2. Implement Config class (YAML support)
3. Add Math utilities
4. Create library CMakeLists.txt
5. Add unit tests

**Deliverables:**
- libcommon.so/.dll
- Logger, Config, Math utilities
- Unit tests passing

**Estimated Effort:** 2-3 hours

### Phase 3: Perception Library (libperception)
**Goal:** Create perception abstraction with transformation pipeline

**Tasks:**
1. Implement IPerceptionProvider interface
2. Implement EsminiPerceptionProvider
3. Implement PerceptionModule with transformer pipeline
4. Implement VehicleTracker
5. Create standard transformers (Coordinate, Filter, Smoothing)
6. Add unit tests

**Deliverables:**
- libperception.so/.dll
- Working data transformation pipeline
- Unit tests for transformers
- Example showing custom transformer

**Estimated Effort:** 4-5 hours

### Phase 4: Control Library (libcontrol)
**Goal:** Create control abstraction library

**Tasks:**
1. Implement IControlTarget interface
2. Implement EsminiControlTarget
3. Implement ControlModule with smoothing
4. Add unit tests
5. Test with manual control

**Deliverables:**
- libcontrol.so/.dll
- Control abstraction working
- Smoothing functional

**Estimated Effort:** 2-3 hours

### Phase 5: Controllers Library (libcontrollers)
**Goal:** Implement controller algorithms

**Tasks:**
1. Implement IController interface
2. Implement ControllerFactory with registration
3. Implement ACCController
4. Port ACC algorithm from osi2
5. Add unit tests for control law

**Deliverables:**
- libcontrollers.so/.dll
- Working ACC implementation
- Factory pattern functional
- Easy to add new controllers

**Estimated Effort:** 3-4 hours

### Phase 6: Application Layer
**Goal:** Create main application

**Tasks:**
1. Implement ACCApplication class
2. Wire up all libraries
3. Add command-line parsing
4. Create configuration file
5. Test end-to-end

**Deliverables:**
- acc_application executable
- Complete integration
- Matches osi2 behavior

**Estimated Effort:** 2-3 hours

### Phase 7: Testing & Documentation
**Goal:** Ensure quality and usability

**Tasks:**
1. Add integration tests
2. Performance profiling
3. Compare with osi2
4. Write README for each library
5. Create usage examples

**Deliverables:**
- Test suite
- Documentation
- Examples for external apps
- Performance report

**Estimated Effort:** 2-3 hours

## Total Estimated Effort: 18-25 hours

## Library Usage Examples

### Example 1: Standalone Perception with IPC
```cpp
// External application using only perception library
#include <perception/PerceptionModule.h>
#include <common/Types.h>

int main() {
    // Use custom data source
    auto provider = std::make_unique<MyCustomProvider>();
    auto perception = perception::PerceptionModule(std::move(provider));
    
    // Add transformations for your needs
    perception.addTransformer(
        std::make_unique<perception::CoordinateTransformer>(0, 
            perception::CoordinateTransformer::CoordSystem::EGO_RELATIVE));
    
    while (running) {
        perception.update();
        
        // Get ACC-formatted data (ready for IPC)
        const common::PerceptionData& data = perception.getLatestData();
        
        // Send to external application via IPC
        // Data is in ACC format, not esmini/OSI format
        ipcPublisher.send(data);
    }
}
```

### Example 2: Custom Controller
```cpp
// External application with custom controller
#include <controllers/IController.h>
#include <controllers/ControllerFactory.h>

class MyController : public controllers::IController {
    // Implement your control logic
};

REGISTER_CONTROLLER("MyController", MyController);

int main() {
    auto controller = ControllerFactory::instance().create("MyController");
    // Use controller with any data source
}
```

### Example 3: Headless Simulation
```cpp
// External application using libraries headlessly
#include <esmini_wrapper/SimulationEngine.h>
#include <perception/PerceptionModule.h>
#include <control/ControlModule.h>

int main() {
    auto sim = std::make_unique<esmini_wrapper::SimulationEngine>();
    sim->initialize("scenario.xosc", true /* headless */);
    
    // Setup perception and control
    // Run without visualization
    while (sim->isRunning()) {
        sim->step(0.01);
        // Your logic
    }
}
```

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

## Library Dependencies

```
libcommon (standalone)
    ↓
libesmini_wrapper → esminiLib
    ↓
libperception → libesmini_wrapper, libcommon, OSI protobuf
    ↓
libcontrol → libesmini_wrapper, libcommon
    ↓
libcontrollers → libperception, libcontrol, libcommon
    ↓
acc_application → all libraries
```

### Building Individual Libraries

```bash
# Build only foundation
cd libs/esmini_wrapper
mkdir build && cd build
cmake .. && make
make install

# Build only perception (requires esmini_wrapper)
cd libs/perception
mkdir build && cd build
cmake .. && make
make install

# External app can now link against installed libraries
```

## Extension Points

The layered architecture makes it easy to extend:

### 1. New Data Sources
Implement `IPerceptionProvider` to use data from:
- Custom simulators
- Real sensors
- Recorded datasets
- Network streams

### 2. New Control Targets
Implement `IControlTarget` to control:
- Different simulators
- Real vehicles
- Hardware-in-the-loop setups

### 3. New Controllers
Use factory pattern to add:
- Lane Keep Assist (LKA)
- Automatic Emergency Braking (AEB)
- Traffic Jam Assist (TJA)
- Custom algorithms

### 4. Custom Data Transformations
Implement `IDataTransformer` for:
- Coordinate system conversions
- Sensor noise simulation
- Data fusion algorithms
- Privacy filters

### 5. External Applications
Use libraries independently:
- Perception-only apps
- Control-only apps
- Analysis tools
- Data recorders

## Success Criteria

1. ✅ Builds successfully on Linux
2. ✅ Runs acc_scenario.xosc without errors
3. ✅ Ego vehicle follows target vehicle maintaining safe distance
4. ✅ Behavior matches osi2 implementation
5. ✅ Configurable parameters work correctly
6. ✅ Clean, documented code
7. ✅ Extensible architecture demonstrated
8. ✅ ACC data structures independent of esmini/OSI
9. ✅ Data translation layer working correctly
10. ✅ Data structures suitable for IPC/serialization

## Next Steps

After reviewing this design:
1. Confirm architecture approach
2. Adjust any design decisions
3. Begin Phase 1 implementation
4. Iterate based on feedback
