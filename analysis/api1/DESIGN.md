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

## Layered Library Architecture

### Design Philosophy

The architecture is split into **independent, reusable libraries** with clear interfaces between layers. This allows:
- External applications to use only what they need
- Easy data transformation at each layer boundary
- Independent testing and development
- Flexible deployment (libraries can be used separately)

### Architecture Layers

```
┌─────────────────────────────────────────────────┐
│         Application Layer                       │
│  ┌───────────────────────────────────────────┐  │
│  │  acc_application                          │  │ ← Executable
│  │  (Ties everything together)               │  │
│  └────────────────┬──────────────────────────┘  │
└─────────────────┬─┴──────────────────────────────┘
                  │
┌─────────────────▼──────────────────────────────┐
│      Controller Layer (libcontrollers)         │
│  ┌──────────────────────────────────────────┐  │
│  │  IController, ACCController, etc.        │  │ ← Business Logic
│  │  (Control algorithms)                    │  │
│  └──────┬─────────────────────────┬─────────┘  │
└─────────┼─────────────────────────┼────────────┘
          │                         │
    ┌─────▼────────┐         ┌──────▼──────────┐
    │ Perception   │         │    Control      │
    │  Library     │         │    Library      │
┌───┴──────────────┴─────────┴─────────────────┴──┐
│      Abstraction Layer                           │
│  ┌──────────────────┐  ┌────────────────────┐   │
│  │  libperception   │  │  libcontrol        │   │ ← Abstraction
│  │  (Data transform)│  │  (Command API)     │   │
│  └────────┬─────────┘  └───────┬────────────┘   │
└───────────┼────────────────────┼─────────────────┘
            │                    │
            └──────────┬─────────┘
                       │
┌──────────────────────▼──────────────────────────┐
│      Foundation Layer (libesmini_wrapper)       │
│  ┌──────────────────────────────────────────┐   │
│  │  SimulationEngine, OSI Access            │   │ ← Infrastructure
│  │  (Low-level esmini API wrapper)          │   │
│  └─────────────────┬────────────────────────┘   │
└────────────────────┼─────────────────────────────┘
                     │
            ┌────────▼─────────┐
            │    esminiLib     │  ← External dependency
            │    (Binary)      │
            └──────────────────┘
```

### Library Structure

```
analysis/api1/
├── libs/
│   ├── esmini_wrapper/              # Layer 1: Foundation
│   │   ├── include/
│   │   │   └── esmini_wrapper/
│   │   │       ├── SimulationEngine.h
│   │   │       ├── OSIAccess.h
│   │   │       └── Types.h
│   │   ├── src/
│   │   │   ├── SimulationEngine.cpp
│   │   │   └── OSIAccess.cpp
│   │   └── CMakeLists.txt
│   │
│   ├── perception/                  # Layer 2: Abstraction (Perception)
│   │   ├── include/
│   │   │   └── perception/
│   │   │       ├── IPerceptionProvider.h    # Interface for data source
│   │   │       ├── PerceptionModule.h
│   │   │       ├── VehicleTracker.h
│   │   │       ├── DataTransformers.h       # Transform pipeline
│   │   │       └── PerceptionTypes.h
│   │   ├── src/
│   │   │   ├── PerceptionModule.cpp
│   │   │   ├── VehicleTracker.cpp
│   │   │   └── DataTransformers.cpp
│   │   └── CMakeLists.txt
│   │
│   ├── control/                     # Layer 2: Abstraction (Control)
│   │   ├── include/
│   │   │   └── control/
│   │   │       ├── IControlTarget.h         # Interface for control target
│   │   │       ├── ControlModule.h
│   │   │       ├── ControlCommand.h
│   │   │       └── ControlTypes.h
│   │   ├── src/
│   │   │   └── ControlModule.cpp
│   │   └── CMakeLists.txt
│   │
│   ├── controllers/                 # Layer 3: Business Logic
│   │   ├── include/
│   │   │   └── controllers/
│   │   │       ├── IController.h
│   │   │       ├── ACCController.h
│   │   │       ├── ControllerFactory.h
│   │   │       └── ControllerTypes.h
│   │   ├── src/
│   │   │   ├── ACCController.cpp
│   │   │   └── ControllerFactory.cpp
│   │   └── CMakeLists.txt
│   │
│   └── common/                      # Shared utilities
│       ├── include/
│       │   └── common/
│       │       ├── Logger.h
│       │       ├── Config.h
│       │       └── Math.h
│       ├── src/
│       │   ├── Logger.cpp
│       │   └── Config.cpp
│       └── CMakeLists.txt
│
├── apps/
│   └── acc_application/             # Layer 4: Application
│       ├── src/
│       │   └── main.cpp
│       └── CMakeLists.txt
│
├── scenarios/
│   └── acc_scenario.xosc
├── config/
│   └── acc_config.yaml
├── tests/                           # Unit and integration tests
│   ├── unit/
│   └── integration/
├── CMakeLists.txt                   # Root CMake
└── README.md
```

## Library Descriptions

### Layer 1: Foundation - libesmini_wrapper

**Purpose:** Low-level wrapper around esminiLib API
**Dependencies:** esminiLib (external)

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
