# Simulation Middleware - Complete Architecture Design

## Executive Summary

This document describes a **3-tier middleware architecture** that bridges simulators with downstream applications:

```
┌─────────────────────────────────────────────────────────────────────────┐
│  TIER 1: SIMULATOR LAYER (esmini, CarMaker, IPG, etc.)                  │
│  • Vehicle dynamics    • Scene state    • Physics simulation            │
└───────────────────────────┬─────────────────────────────────────────────┘
                            │ C++ API Linking (libesmini.so, libCarMaker.so)
                            │ SE_*, CM_*, etc.
┌───────────────────────────▼─────────────────────────────────────────────┐
│  TIER 2: MIDDLEWARE LAYER (This Application - sim_middleware)           │
│  • Defines canonical data structures (middleware::data::*)              │
│  • Adapts simulator data → middleware format                            │
│  • Exposes IPC interfaces (UDP, TCP, SOME/IP, WebSocket, etc.)         │
│  • Manages data flow and transformation                                 │
└───────────────────────────┬─────────────────────────────────────────────┘
                            │ IPC (UDP, TCP, SOME/IP, WebSocket)
                            │ Middleware data structures ONLY
┌───────────────────────────▼─────────────────────────────────────────────┐
│  TIER 3: APPLICATION LAYER (ACC, Visualization, Logging, etc.)          │
│  • Consumes perception data via IPC                                     │
│  • Produces control commands via IPC                                    │
│  • Uses middleware data format ONLY                                     │
│  • Language agnostic (Python, MATLAB, C++, JavaScript, etc.)            │
└─────────────────────────────────────────────────────────────────────────┘
```

### Key Architectural Principles

1. **Middleware Owns Data Format**: The middleware defines the canonical data structures that ALL applications use
2. **Simulator Adaptation**: Simulators adapt TO the middleware format (translation layer)
3. **IPC-Only Application Interface**: Applications never link to simulator code - only IPC
4. **Multiple IPC Protocols**: UDP, TCP, SOME/IP, WebSocket - applications choose their transport
5. **Pluggable Simulators**: Switch simulators without changing application code
6. **Bidirectional Data Flow**: Perception data flows down, control commands flow up

## Architecture Overview

### Three-Tier Design

```
╔═══════════════════════════════════════════════════════════════════════════╗
║                         TIER 1: SIMULATOR LAYER                           ║
╚═══════════════════════════════════════════════════════════════════════════╝

    ┌──────────────┐      ┌──────────────┐      ┌──────────────┐
    │   esmini     │      │  CarMaker    │      │   Custom     │
    │   Library    │      │   Library    │      │  Simulator   │
    └──────┬───────┘      └──────┬───────┘      └──────┬───────┘
           │                     │                      │
           │ SE_GetObjectState() │ CM_GetVehicle()     │ GetState()
           │ SE_ReportSpeed()    │ CM_SetSpeed()        │ SetControl()
           │                     │                      │
           └──────────┬──────────┴──────────────────────┘
                      │ C++ Linking (shared libraries)
                      │
╔═══════════════════════▼═══════════════════════════════════════════════════╗
║                    TIER 2: MIDDLEWARE LAYER                               ║
║                    (sim_middleware executable)                            ║
╚═══════════════════════════════════════════════════════════════════════════╝

    ┌─────────────────────────────────────────────────────────────────────┐
    │  SIMULATOR ADAPTERS (Inbound - C++ API)                             │
    │  ┌────────────┐  ┌────────────┐  ┌────────────┐                   │
    │  │  Esmini    │  │ CarMaker   │  │  Custom    │                   │
    │  │  Adapter   │  │  Adapter   │  │  Adapter   │                   │
    │  └─────┬──────┘  └─────┬──────┘  └─────┬──────┘                   │
    │        │                │                │                          │
    │        └────────────────┼────────────────┘                          │
    │                         │                                           │
    │                         ▼                                           │
    │         ┌───────────────────────────────────┐                      │
    │         │  MIDDLEWARE DATA STRUCTURES       │                      │
    │         │  (Canonical Format - THE format)  │                      │
    │         │  • VehicleState                   │                      │
    │         │  • SceneState                     │                      │
    │         │  • ControlCommand                 │                      │
    │         │  • SensorData                     │                      │
    │         └───────────────┬───────────────────┘                      │
    │                         │                                           │
    │                         ▼                                           │
    │         ┌───────────────────────────────────┐                      │
    │         │  DATA PROCESSING CORE             │                      │
    │         │  • Transformation                 │                      │
    │         │  • Filtering                      │                      │
    │         │  • Aggregation                    │                      │
    │         │  • Validation                     │                      │
    │         │  • History management             │                      │
    │         └───────────────┬───────────────────┘                      │
    │                         │                                           │
    └─────────────────────────┼───────────────────────────────────────────┘
                              │
    ┌─────────────────────────┼───────────────────────────────────────────┐
    │  IPC ADAPTERS (Outbound - Network)                                  │
    │  ┌────────┐ ┌────────┐ ┌──────────┐ ┌──────────┐ ┌──────────┐    │
    │  │  UDP   │ │  TCP   │ │ SOME/IP  │ │WebSocket │ │  Custom  │    │
    │  │ Server │ │ Server │ │  Server  │ │  Server  │ │   IPC    │    │
    │  └───┬────┘ └───┬────┘ └────┬─────┘ └────┬─────┘ └────┬─────┘    │
    └──────┼──────────┼───────────┼────────────┼────────────┼───────────┘
           │          │           │            │            │
           │ UDP      │ TCP       │ SOME/IP    │ WebSocket  │ Custom
           │          │           │            │            │
╔══════════▼══════════▼═══════════▼════════════▼════════════▼═══════════════╗
║                    TIER 3: APPLICATION LAYER                              ║
╚═══════════════════════════════════════════════════════════════════════════╝

    ┌────────────┐  ┌────────────┐  ┌────────────┐  ┌────────────┐
    │    ACC     │  │Visualization│ │  Logging   │  │  Analysis  │
    │Application │  │    Tool     │  │  Service   │  │    Tool    │
    │ (Python)   │  │ (Web/JS)    │  │   (C++)    │  │ (MATLAB)   │
    └────────────┘  └────────────┘  └────────────┘  └────────────┘
    
    • Consume: VehicleState, SceneState, SensorData (perception)
    • Produce: ControlCommand (actuation)
    • Use middleware data format ONLY
    • Connect via ANY supported IPC protocol
    • NO simulator library dependencies
```

### Data Flow

**Perception Path (Simulator → Applications)**
```
Simulator State (simulator-specific)
    ↓
[Simulator Adapter] translates to middleware format
    ↓
Middleware Data (VehicleState, SceneState) - canonical format
    ↓
[Processing Core] transforms/filters/validates
    ↓
[IPC Adapters] serialize & publish
    ↓
Applications receive via IPC (UDP/TCP/SOME-IP/etc.)
```

**Control Path (Applications → Simulator)**
```
Application Decision
    ↓
[IPC Adapter] receives ControlCommand (middleware format)
    ↓
Middleware validates command
    ↓
[Simulator Adapter] translates to simulator API
    ↓
Simulator executes control
```

## Middleware Data Structures (Canonical Format)

**Key Point**: This is THE data format. Applications ONLY see these structures.

### vehicle_state.h

```cpp
namespace middleware::data {

// Canonical vehicle state - simulator-independent
struct VehicleState {
    // Identity
    uint64_t id;
    double timestamp;           // seconds since epoch
    
    // Position (global ENU coordinates)
    struct {
        double x, y, z;         // meters
        double heading;         // radians (0 = East, CCW)
        double pitch;           // radians
        double roll;            // radians
    } pose;
    
    // Velocity (global frame)
    struct {
        double vx, vy, vz;      // m/s
        double speed;           // scalar m/s
        double heading_rate;    // rad/s (yaw rate)
    } velocity;
    
    // Acceleration (global frame)
    struct {
        double ax, ay, az;      // m/s²
        double accel;           // longitudinal m/s²
    } acceleration;
    
    // Geometry
    struct {
        double length;          // meters (front to back)
        double width;           // meters (side to side)
        double height;          // meters (ground to top)
    } dimensions;
    
    // Road context
    struct {
        int32_t roadId;         // -1 if off-road
        int32_t laneId;         // -1 if unknown
        double laneOffset;      // meters from lane center (+ = left)
        double sCoord;          // meters along road centerline
    } roadPosition;
    
    // Classification
    enum class Type : uint32_t {
        UNKNOWN = 0,
        CAR = 1,
        TRUCK = 2,
        MOTORCYCLE = 3,
        PEDESTRIAN = 4,
        BICYCLE = 5,
        BUS = 6,
        TRAILER = 7
    } type;
    
    // Status flags (bitfield)
    enum Flags : uint32_t {
        BRAKE_LIGHTS    = 1 << 0,
        LEFT_INDICATOR  = 1 << 1,
        RIGHT_INDICATOR = 1 << 2,
        HAZARD_LIGHTS   = 1 << 3,
        HEADLIGHTS      = 1 << 4,
        REVERSE         = 1 << 5
    };
    uint32_t flags;
    
    // Quality indicators
    float confidence;           // [0, 1] - detection confidence
    uint32_t reserved[4];       // Future use
};

static_assert(sizeof(VehicleState) == 192, "VehicleState size changed");

} // namespace middleware::data
```

### scene_state.h

```cpp
namespace middleware::data {

// Scene state - environmental and road context
struct SceneState {
    double timestamp;
    uint64_t frameNumber;
    
    // Road geometry at reference point (usually ego position)
    struct {
        double curvature;       // 1/m (+ = left curve)
        double slope;           // radians (+ = uphill)
        double speedLimit;      // m/s (0 = unknown)
        int32_t laneCount;
        double roadWidth;       // meters
    } roadGeometry;
    
    // Environmental conditions
    struct {
        double visibility;      // meters
        double precipitation;   // mm/h (rain rate)
        double temperature;     // celsius
        double windSpeed;       // m/s
        double windDirection;   // radians (meteorological)
    } environment;
    
    // Time of day
    struct {
        uint32_t hour;          // [0, 23]
        uint32_t minute;        // [0, 59]
        uint32_t second;        // [0, 59]
        bool isDaytime;
    } timeOfDay;
    
    uint32_t reserved[8];       // Future use
};

} // namespace middleware::data
```

### control_command.h

```cpp
namespace middleware::data {

// Control command - how applications command vehicle behavior
struct ControlCommand {
    uint64_t vehicleId;         // Target vehicle ID
    double timestamp;           // Command timestamp
    uint64_t sequenceNumber;    // Monotonic sequence for ordering
    
    enum class Mode : uint32_t {
        SPEED = 0,              // Direct speed control
        ACCELERATION = 1,       // Acceleration setpoint
        THROTTLE_BRAKE = 2,     // Pedal positions [0, 1]
        TRAJECTORY = 3,         // Path following with waypoints
        POSITION = 4            // Teleport to position (debug only)
    } mode;
    
    // Union of different control modes
    union {
        // SPEED mode
        struct {
            double targetSpeed;  // m/s
            double tolerance;    // m/s (acceptable deviation)
        } speed;
        
        // ACCELERATION mode
        struct {
            double targetAccel;  // m/s²
            double maxJerk;      // m/s³ (rate limit)
        } acceleration;
        
        // THROTTLE_BRAKE mode
        struct {
            float throttle;      // [0, 1]
            float brake;         // [0, 1]
            float steer;         // [-1, 1] (left negative)
        } pedals;
        
        // TRAJECTORY mode
        struct {
            double waypoints[32][2];  // x, y pairs (max 32 waypoints)
            uint32_t waypointCount;
            double targetSpeed;       // m/s along trajectory
            double lookaheadTime;     // seconds
        } trajectory;
        
        // POSITION mode (debug/testing)
        struct {
            double x, y, z;
            double heading, pitch, roll;
        } position;
    };
    
    // Safety limits
    struct {
        double maxSpeed;        // m/s
        double maxAccel;        // m/s²
        double maxDecel;        // m/s²
    } limits;
    
    // Metadata
    uint32_t priority;          // Higher = more important
    uint32_t reserved[4];
};

static_assert(sizeof(ControlCommand) <= 512, "ControlCommand too large");

} // namespace middleware::data
```

### sensor_data.h

```cpp
namespace middleware::data {

// Sensor data - raw perception (optional, for advanced applications)
struct SensorData {
    uint64_t vehicleId;
    double timestamp;
    
    // Lidar point cloud
    struct {
        float* points;          // x,y,z,intensity interleaved
        size_t pointCount;
        uint32_t sensorId;
    } lidar;
    
    // Camera image
    struct {
        uint8_t* data;
        uint32_t width, height;
        enum Format : uint32_t {
            RGB8 = 0,
            RGBA8 = 1,
            BGR8 = 2,
            GRAY8 = 3
        } format;
        uint32_t sensorId;
    } camera;
    
    // Radar detections
    struct RadarTarget {
        double range;           // meters
        double azimuth;         // radians
        double elevation;       // radians
        double rangeRate;       // m/s (doppler)
        float rcs;              // radar cross section (dBsm)
    };
    RadarTarget* radarTargets;
    size_t radarCount;
    
    uint32_t reserved[4];
};

} // namespace middleware::data
```

## Simulator Adapters (Tier 1 → Tier 2)

**Purpose**: Translate simulator-specific data ↔ middleware canonical format

**Key Point**: One adapter per simulator. Applications never see simulator APIs.

### simulator_interface.h

```cpp
namespace middleware::simulator {

// Abstract simulator interface
class ISimulator {
public:
    virtual ~ISimulator() = default;
    
    // Lifecycle
    virtual bool initialize() = 0;
    virtual void shutdown() = 0;
    virtual bool step(double dt) = 0;
    virtual bool isRunning() const = 0;
    
    // OUTBOUND: Simulator → Middleware (perception)
    virtual std::vector<middleware::data::VehicleState> getVehicles() = 0;
    virtual middleware::data::SceneState getScene() = 0;
    virtual middleware::data::SensorData getSensors(uint64_t vehicleId) = 0;
    
    // INBOUND: Middleware → Simulator (control)
    virtual bool applyControl(const middleware::data::ControlCommand& cmd) = 0;
    
    // Metadata
    virtual const char* getName() const = 0;
    virtual const char* getVersion() const = 0;
    virtual uint64_t getEgoVehicleId() const = 0;
    virtual double getSimulationTime() const = 0;
};

// Factory for creating simulator instances
class SimulatorFactory {
public:
    enum class Type {
        ESMINI,
        CARMAKER,
        CUSTOM
    };
    
    static std::unique_ptr<ISimulator> create(Type type, const std::string& config);
    static std::unique_ptr<ISimulator> createFromConfig(const std::string& configFile);
};

} // namespace middleware::simulator
```

### esmini_adapter.h

```cpp
namespace middleware::simulator {

// esmini simulator adapter
class EsminiAdapter : public ISimulator {
public:
    struct Config {
        std::string scenarioFile;
        bool headless;
        bool disableControllers;
        double timestep;
    };
    
    explicit EsminiAdapter(const Config& config);
    ~EsminiAdapter() override;
    
    // Lifecycle
    bool initialize() override;
    void shutdown() override;
    bool step(double dt) override;
    bool isRunning() const override;
    
    // OUTBOUND: esmini → middleware format
    std::vector<middleware::data::VehicleState> getVehicles() override {
        std::vector<middleware::data::VehicleState> vehicles;
        
        int count = SE_GetNumberOfObjects();
        for (int i = 0; i < count; i++) {
            SE_ScenarioObjectState esminiState;
            if (SE_GetObjectState(i, &esminiState) != 0) {
                continue;
            }
            
            // TRANSLATE: esmini → middleware
            middleware::data::VehicleState v{};
            v.id = esminiState.id;
            v.timestamp = esminiState.timestamp;
            
            // Position
            v.pose.x = esminiState.x;
            v.pose.y = esminiState.y;
            v.pose.z = esminiState.z;
            v.pose.heading = esminiState.h;
            v.pose.pitch = esminiState.p;
            v.pose.roll = esminiState.r;
            
            // Velocity
            v.velocity.vx = esminiState.speed * cos(esminiState.h);
            v.velocity.vy = esminiState.speed * sin(esminiState.h);
            v.velocity.vz = 0.0;
            v.velocity.speed = esminiState.speed;
            v.velocity.heading_rate = 0.0;  // esmini doesn't provide this
            
            // Acceleration (compute from history if available)
            v.acceleration.ax = 0.0;
            v.acceleration.ay = 0.0;
            v.acceleration.az = 0.0;
            v.acceleration.accel = 0.0;
            
            // Dimensions
            v.dimensions.length = esminiState.boundingbox.dimensions.length_;
            v.dimensions.width = esminiState.boundingbox.dimensions.width_;
            v.dimensions.height = esminiState.boundingbox.dimensions.height_;
            
            // Road position
            v.roadPosition.roadId = esminiState.roadId;
            v.roadPosition.laneId = esminiState.laneId;
            v.roadPosition.laneOffset = esminiState.laneOffset;
            v.roadPosition.sCoord = esminiState.s;
            
            // Type (map esmini type to middleware type)
            v.type = mapVehicleType(esminiState.model_id);
            v.flags = 0;
            v.confidence = 1.0;  // Perfect sensor
            
            vehicles.push_back(v);
        }
        
        return vehicles;
    }
    
    middleware::data::SceneState getScene() override {
        middleware::data::SceneState scene{};
        scene.timestamp = SE_GetSimulationTime();
        scene.frameNumber = frameNumber_++;
        
        // Get road geometry at ego position
        SE_RoadInfo roadInfo;
        if (SE_GetRoadInfoAtDistance(egoId_, 0.0, &roadInfo, 0) == 0) {
            scene.roadGeometry.curvature = roadInfo.local_curvature;
            scene.roadGeometry.slope = roadInfo.angle;
            scene.roadGeometry.speedLimit = roadInfo.speed_limit;
        }
        
        // Environment (esmini doesn't provide this - use defaults)
        scene.environment.visibility = 1000.0;
        scene.environment.precipitation = 0.0;
        scene.environment.temperature = 20.0;
        
        return scene;
    }
    
    middleware::data::SensorData getSensors(uint64_t vehicleId) override {
        middleware::data::SensorData sensors{};
        sensors.vehicleId = vehicleId;
        sensors.timestamp = SE_GetSimulationTime();
        
        // esmini provides OSI ground truth - translate to middleware format
        int size;
        const char* osi_data = SE_GetOSIGroundTruthRaw(&size);
        if (osi_data) {
            translateOSIToMiddleware(osi_data, size, sensors);
        }
        
        return sensors;
    }
    
    // INBOUND: middleware → esmini
    bool applyControl(const middleware::data::ControlCommand& cmd) override {
        using Mode = middleware::data::ControlCommand::Mode;
        
        switch (cmd.mode) {
            case Mode::SPEED:
                SE_ReportObjectSpeed(cmd.vehicleId, cmd.speed.targetSpeed);
                return true;
                
            case Mode::ACCELERATION: {
                // esmini doesn't have direct acceleration control
                // Compute target speed from current speed + accel * dt
                double currentSpeed = getCurrentSpeed(cmd.vehicleId);
                double targetSpeed = currentSpeed + cmd.acceleration.targetAccel * timestep_;
                SE_ReportObjectSpeed(cmd.vehicleId, targetSpeed);
                return true;
            }
            
            case Mode::POSITION:
                SE_ReportObjectPos(cmd.vehicleId, 
                                  cmd.position.x, cmd.position.y, cmd.position.z,
                                  cmd.position.heading, cmd.position.pitch, cmd.position.roll);
                return true;
                
            default:
                return false;
        }
    }
    
    // Metadata
    const char* getName() const override { return "esmini"; }
    const char* getVersion() const override { return SE_GetVersion(); }
    uint64_t getEgoVehicleId() const override { return egoId_; }
    double getSimulationTime() const override { return SE_GetSimulationTime(); }
    
private:
    Config config_;
    uint64_t egoId_;
    uint64_t frameNumber_;
    double timestep_;
    
    middleware::data::VehicleState::Type mapVehicleType(int esminiType);
    void translateOSIToMiddleware(const char* osi, int size, middleware::data::SensorData& sensors);
    double getCurrentSpeed(uint64_t vehicleId);
};

} // namespace middleware::simulator
```

### carmaker_adapter.h

```cpp
namespace middleware::simulator {

// CarMaker simulator adapter
class CarMakerAdapter : public ISimulator {
public:
    struct Config {
        std::string projectPath;
        std::string testrunName;
        std::string vehicleModel;
        bool useIPG;            // Use IPG communication
        uint16_t ipgPort;
    };
    
    explicit CarMakerAdapter(const Config& config);
    ~CarMakerAdapter() override;
    
    bool initialize() override;
    void shutdown() override;
    bool step(double dt) override;
    bool isRunning() const override;
    
    // OUTBOUND: CarMaker → middleware format
    std::vector<middleware::data::VehicleState> getVehicles() override {
        std::vector<middleware::data::VehicleState> vehicles;
        
        // Get ego vehicle from CarMaker
        tCMVehicle* cmVeh = CMGetVehicle();
        if (!cmVeh) return vehicles;
        
        // TRANSLATE: CarMaker → middleware
        middleware::data::VehicleState v{};
        v.id = 0;  // Ego vehicle
        v.timestamp = CMGetTime();
        
        // Position (CarMaker uses different coordinate system)
        v.pose.x = cmVeh->Fr1.t_0[0];
        v.pose.y = cmVeh->Fr1.t_0[1];
        v.pose.z = cmVeh->Fr1.t_0[2];
        
        // Orientation (convert CarMaker Euler angles)
        v.pose.heading = cmVeh->Fr1.yaw;
        v.pose.pitch = cmVeh->Fr1.pitch;
        v.pose.roll = cmVeh->Fr1.roll;
        
        // Velocity
        v.velocity.vx = cmVeh->v[0];
        v.velocity.vy = cmVeh->v[1];
        v.velocity.vz = cmVeh->v[2];
        v.velocity.speed = sqrt(v.velocity.vx * v.velocity.vx + 
                               v.velocity.vy * v.velocity.vy);
        v.velocity.heading_rate = cmVeh->omega[2];
        
        // Acceleration
        v.acceleration.ax = cmVeh->a[0];
        v.acceleration.ay = cmVeh->a[1];
        v.acceleration.az = cmVeh->a[2];
        v.acceleration.accel = cmVeh->a[0];  // Longitudinal
        
        // Dimensions
        v.dimensions.length = cmVeh->length;
        v.dimensions.width = cmVeh->width;
        v.dimensions.height = cmVeh->height;
        
        // Road position (from CarMaker Road module)
        tCMRoad* road = CMGetRoad();
        if (road) {
            v.roadPosition.roadId = road->roadId;
            v.roadPosition.laneId = road->laneId;
            v.roadPosition.laneOffset = road->lateralOffset;
            v.roadPosition.sCoord = road->sCoord;
        }
        
        v.type = middleware::data::VehicleState::Type::CAR;
        v.confidence = 1.0;
        
        vehicles.push_back(v);
        
        // Get traffic vehicles if available
        addTrafficVehicles(vehicles);
        
        return vehicles;
    }
    
    middleware::data::SceneState getScene() override;
    middleware::data::SensorData getSensors(uint64_t vehicleId) override;
    
    // INBOUND: middleware → CarMaker
    bool applyControl(const middleware::data::ControlCommand& cmd) override {
        using Mode = middleware::data::ControlCommand::Mode;
        
        switch (cmd.mode) {
            case Mode::SPEED:
                CMSetSpeed(cmd.speed.targetSpeed);
                return true;
                
            case Mode::ACCELERATION:
                CMSetAccel(cmd.acceleration.targetAccel);
                return true;
                
            case Mode::THROTTLE_BRAKE:
                CMSetThrottle(cmd.pedals.throttle);
                CMSetBrake(cmd.pedals.brake);
                CMSetSteer(cmd.pedals.steer);
                return true;
                
            default:
                return false;
        }
    }
    
    const char* getName() const override { return "CarMaker"; }
    const char* getVersion() const override { return CMGetVersion(); }
    uint64_t getEgoVehicleId() const override { return 0; }
    double getSimulationTime() const override { return CMGetTime(); }
    
private:
    Config config_;
    void* cmHandle_;
    void* ipgHandle_;
    
    void addTrafficVehicles(std::vector<middleware::data::VehicleState>& vehicles);
};

} // namespace middleware::simulator
```

## IPC Adapters (Tier 2 → Tier 3)

**Purpose**: Expose middleware data to applications via network protocols

**Key Point**: Applications connect via IPC, never link to simulator libraries

### ipc_interface.h

```cpp
namespace middleware::ipc {

// Abstract IPC adapter interface
class IIPCAdapter {
public:
    virtual ~IIPCAdapter() = default;
    
    // Lifecycle
    virtual bool initialize() = 0;
    virtual void shutdown() = 0;
    
    // PUBLISH: Middleware → Applications (perception)
    virtual bool publishVehicles(const std::vector<middleware::data::VehicleState>& vehicles) = 0;
    virtual bool publishScene(const middleware::data::SceneState& scene) = 0;
    virtual bool publishSensors(const middleware::data::SensorData& sensors) = 0;
    
    // RECEIVE: Applications → Middleware (control)
    virtual bool receiveCommand(middleware::data::ControlCommand& cmd) = 0;
    virtual bool hasCommand() const = 0;
    virtual size_t receiveCommands(std::vector<middleware::data::ControlCommand>& cmds, size_t maxCount) = 0;
    
    // Status
    virtual bool isConnected() const = 0;
    virtual size_t clientCount() const = 0;
    virtual const char* getName() const = 0;
    
    // Statistics
    struct Stats {
        uint64_t messagesSent;
        uint64_t messagesReceived;
        uint64_t bytesSent;
        uint64_t bytesReceived;
        double avgLatency;      // ms
    };
    virtual Stats getStats() const = 0;
};

} // namespace middleware::ipc
```

### udp_adapter.h

```cpp
namespace middleware::ipc {

// UDP adapter - simple multicast/unicast
class UDPAdapter : public IIPCAdapter {
public:
    struct Config {
        // Publishing (perception data out)
        std::string publishAddress;   // e.g., "239.255.0.1" (multicast) or "127.0.0.1"
        uint16_t publishPort;         // e.g., 48198
        bool multicast;
        
        // Receiving (control commands in)
        std::string receiveAddress;   // e.g., "0.0.0.0" (any)
        uint16_t receivePort;         // e.g., 53995
        
        // Options
        size_t bufferSize;
        int32_t ttl;                  // multicast TTL
    };
    
    explicit UDPAdapter(const Config& config);
    ~UDPAdapter() override;
    
    bool initialize() override;
    void shutdown() override;
    
    bool publishVehicles(const std::vector<middleware::data::VehicleState>& vehicles) override;
    bool publishScene(const middleware::data::SceneState& scene) override;
    bool publishSensors(const middleware::data::SensorData& sensors) override;
    
    bool receiveCommand(middleware::data::ControlCommand& cmd) override;
    bool hasCommand() const override;
    size_t receiveCommands(std::vector<middleware::data::ControlCommand>& cmds, size_t maxCount) override;
    
    bool isConnected() const override { return publishSocket_ >= 0; }
    size_t clientCount() const override { return 0; }  // UDP is connectionless
    const char* getName() const override { return "UDP"; }
    Stats getStats() const override { return stats_; }
    
private:
    Config config_;
    int publishSocket_;
    int receiveSocket_;
    Stats stats_;
    
    // Serialization
    size_t serializeVehicles(const std::vector<middleware::data::VehicleState>& vehicles, 
                            uint8_t* buffer, size_t bufferSize);
    size_t serializeScene(const middleware::data::SceneState& scene,
                         uint8_t* buffer, size_t bufferSize);
    bool deserializeCommand(const uint8_t* buffer, size_t size,
                           middleware::data::ControlCommand& cmd);
};

} // namespace middleware::ipc
```

### tcp_adapter.h

```cpp
namespace middleware::ipc {

// TCP adapter - connection-oriented, reliable
class TCPAdapter : public IIPCAdapter {
public:
    struct Config {
        uint16_t port;
        size_t maxClients;
        size_t bufferSize;
        bool blocking;
        uint32_t keepaliveInterval;  // seconds
    };
    
    explicit TCPAdapter(const Config& config);
    ~TCPAdapter() override;
    
    bool initialize() override;
    void shutdown() override;
    
    bool publishVehicles(const std::vector<middleware::data::VehicleState>& vehicles) override;
    bool publishScene(const middleware::data::SceneState& scene) override;
    bool publishSensors(const middleware::data::SensorData& sensors) override;
    
    bool receiveCommand(middleware::data::ControlCommand& cmd) override;
    bool hasCommand() const override;
    size_t receiveCommands(std::vector<middleware::data::ControlCommand>& cmds, size_t maxCount) override;
    
    bool isConnected() const override;
    size_t clientCount() const override { return clients_.size(); }
    const char* getName() const override { return "TCP"; }
    Stats getStats() const override { return stats_; }
    
private:
    Config config_;
    int serverSocket_;
    
    struct Client {
        int socket;
        std::string address;
        uint16_t port;
        double lastActivity;
    };
    std::vector<Client> clients_;
    
    Stats stats_;
    
    void acceptClients();
    void removeDeadClients();
    bool sendToClient(Client& client, const uint8_t* data, size_t size);
    size_t receiveFromClients(uint8_t* buffer, size_t bufferSize);
};

} // namespace middleware::ipc
```

### someip_adapter.h

```cpp
namespace middleware::ipc {

// SOME/IP adapter - automotive standard (using vsomeip)
class SOMEIPAdapter : public IIPCAdapter {
public:
    struct Config {
        std::string applicationName;
        uint16_t serviceId;
        uint16_t instanceId;
        std::string configFile;  // vsomeip JSON config
    };
    
    explicit SOMEIPAdapter(const Config& config);
    ~SOMEIPAdapter() override;
    
    bool initialize() override;
    void shutdown() override;
    
    // Publish as SOME/IP events
    bool publishVehicles(const std::vector<middleware::data::VehicleState>& vehicles) override;
    bool publishScene(const middleware::data::SceneState& scene) override;
    bool publishSensors(const middleware::data::SensorData& sensors) override;
    
    // Receive via SOME/IP methods
    bool receiveCommand(middleware::data::ControlCommand& cmd) override;
    bool hasCommand() const override;
    size_t receiveCommands(std::vector<middleware::data::ControlCommand>& cmds, size_t maxCount) override;
    
    bool isConnected() const override;
    size_t clientCount() const override;
    const char* getName() const override { return "SOME/IP"; }
    Stats getStats() const override { return stats_; }
    
private:
    Config config_;
    std::shared_ptr<vsomeip::application> app_;
    Stats stats_;
    
    std::queue<middleware::data::ControlCommand> commandQueue_;
    std::mutex queueMutex_;
    
    // vsomeip callbacks
    void onMessage(const std::shared_ptr<vsomeip::message>& msg);
    void onAvailability(vsomeip::service_t service, vsomeip::instance_t instance, bool available);
};

} // namespace middleware::ipc
```

### websocket_adapter.h

```cpp
namespace middleware::ipc {

// WebSocket adapter - for web-based visualization tools
class WebSocketAdapter : public IIPCAdapter {
public:
    struct Config {
        uint16_t port;
        std::string webRoot;       // Serve static files (HTML/JS)
        bool enableHTTP;           // Also serve HTTP
        size_t maxClients;
        std::string corsOrigin;    // CORS policy
    };
    
    explicit WebSocketAdapter(const Config& config);
    ~WebSocketAdapter() override;
    
    bool initialize() override;
    void shutdown() override;
    
    // Publish as JSON messages
    bool publishVehicles(const std::vector<middleware::data::VehicleState>& vehicles) override;
    bool publishScene(const middleware::data::SceneState& scene) override;
    bool publishSensors(const middleware::data::SensorData& sensors) override;
    
    // Receive JSON commands
    bool receiveCommand(middleware::data::ControlCommand& cmd) override;
    bool hasCommand() const override;
    size_t receiveCommands(std::vector<middleware::data::ControlCommand>& cmds, size_t maxCount) override;
    
    bool isConnected() const override;
    size_t clientCount() const override;
    const char* getName() const override { return "WebSocket"; }
    Stats getStats() const override { return stats_; }
    
private:
    Config config_;
    void* wsServer_;  // websocketpp server
    Stats stats_;
    
    std::queue<middleware::data::ControlCommand> commandQueue_;
    std::mutex queueMutex_;
    
    // JSON serialization
    std::string toJSON(const std::vector<middleware::data::VehicleState>& vehicles);
    std::string toJSON(const middleware::data::SceneState& scene);
    bool fromJSON(const std::string& json, middleware::data::ControlCommand& cmd);
};

} // namespace middleware::ipc
```

## Middleware Core

### middleware_engine.h

```cpp
namespace middleware::core {

// Main middleware engine - orchestrates everything
class MiddlewareEngine {
public:
    struct Config {
        // Simulator config
        middleware::simulator::SimulatorFactory::Type simulatorType;
        std::string simulatorConfig;
        
        // IPC configs
        std::vector<std::unique_ptr<middleware::ipc::IIPCAdapter>> ipcAdapters;
        
        // Processing options
        double updateRate;         // Hz (e.g., 100 Hz)
        size_t historySize;        // Frames to keep
        bool enableValidation;
        bool enableRecording;
        std::string recordingPath;
    };
    
    explicit MiddlewareEngine(const Config& config);
    ~MiddlewareEngine();
    
    // Lifecycle
    bool initialize();
    void shutdown();
    
    // Main loop
    void run();           // Run until simulator stops
    void step();          // Single step
    bool isRunning() const;
    
    // Status
    struct Status {
        double simulationTime;
        uint64_t frameNumber;
        size_t vehicleCount;
        size_t ipcClientCount;
        double updateRate;
        double avgProcessingTime;
    };
    Status getStatus() const;
    
private:
    Config config_;
    std::unique_ptr<middleware::simulator::ISimulator> simulator_;
    std::vector<std::unique_ptr<middleware::ipc::IIPCAdapter>> ipcAdapters_;
    
    // Data pipeline
    void processPerception();
    void processControl();
    void publishData();
    
    // History management
    struct FrameData {
        std::vector<middleware::data::VehicleState> vehicles;
        middleware::data::SceneState scene;
        double timestamp;
    };
    std::deque<FrameData> history_;
    
    // Statistics
    Status status_;
    std::chrono::steady_clock::time_point lastUpdate_;
};

} // namespace middleware::core
```

## Main Application

### main.cpp

```cpp
#include "middleware_engine.h"
#include "config_parser.h"

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "Usage: sim_middleware <config.yaml>" << std::endl;
        return 1;
    }
    
    // Parse configuration
    auto config = middleware::config::parse(argv[1]);
    if (!config) {
        std::cerr << "Failed to parse config file" << std::endl;
        return 1;
    }
    
    // Create middleware engine
    middleware::core::MiddlewareEngine engine(*config);
    
    if (!engine.initialize()) {
        std::cerr << "Failed to initialize middleware" << std::endl;
        return 1;
    }
    
    std::cout << "Middleware initialized successfully" << std::endl;
    std::cout << "Waiting for applications to connect..." << std::endl;
    
    // Run main loop
    engine.run();
    
    // Cleanup
    engine.shutdown();
    std::cout << "Middleware shutdown complete" << std::endl;
    
    return 0;
}
```

### config.yaml

```yaml
# Simulation Middleware Configuration

simulator:
  type: esmini  # Options: esmini, carmaker
  
  # esmini-specific
  esmini:
    scenario_file: "scenarios/acc_scenario.xosc"
    headless: false
    disable_controllers: true
    timestep: 0.01
  
  # CarMaker-specific (not used if type=esmini)
  carmaker:
    project_path: "/path/to/carmaker/project"
    testrun: "ACC_Test"
    vehicle_model: "Sedan_Medium"

middleware:
  update_rate: 100.0  # Hz
  history_size: 100   # frames
  enable_validation: true
  enable_recording: false
  recording_path: "data/recording.bin"

ipc:
  # UDP adapter
  - type: udp
    publish_address: "239.255.0.1"
    publish_port: 48198
    multicast: true
    receive_address: "0.0.0.0"
    receive_port: 53995
    buffer_size: 65536
  
  # TCP adapter
  - type: tcp
    port: 50000
    max_clients: 10
    buffer_size: 65536
    blocking: false
  
  # SOME/IP adapter
  - type: someip
    application_name: "sim_middleware"
    service_id: 0x1234
    instance_id: 0x5678
    config_file: "vsomeip_config.json"
  
  # WebSocket adapter
  - type: websocket
    port: 8080
    web_root: "web/"
    enable_http: true
    max_clients: 20
```

## Application Integration

### Example: ACC Application (Python via UDP)

```python
#!/usr/bin/env python3
"""
ACC application - connects to middleware via UDP
"""

import socket
import struct
import time

# Middleware data structures (must match middleware::data)
class VehicleState:
    def __init__(self, data):
        # Parse binary data from middleware
        # Format matches middleware::data::VehicleState
        self.id = struct.unpack('Q', data[0:8])[0]
        self.timestamp = struct.unpack('d', data[8:16])[0]
        self.x = struct.unpack('d', data[16:24])[0]
        self.y = struct.unpack('d', data[24:32])[0]
        # ... parse rest of structure

class ControlCommand:
    def __init__(self, vehicle_id, target_speed):
        self.vehicle_id = vehicle_id
        self.timestamp = time.time()
        self.mode = 0  # SPEED mode
        self.target_speed = target_speed
    
    def serialize(self):
        # Pack to binary format matching middleware::data::ControlCommand
        data = struct.pack('Q', self.vehicle_id)  # vehicleId
        data += struct.pack('d', self.timestamp)   # timestamp
        data += struct.pack('I', self.mode)        # mode
        data += struct.pack('d', self.target_speed) # speed.targetSpeed
        return data

def main():
    # Connect to middleware
    recv_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    recv_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    recv_sock.bind(('', 48198))
    
    # Join multicast group
    mreq = struct.pack('4sl', socket.inet_aton('239.255.0.1'), socket.INADDR_ANY)
    recv_sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
    
    send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    
    print("ACC application connected to middleware")
    print("Receiving perception data and sending control commands...")
    
    while True:
        # Receive perception data from middleware
        data, addr = recv_sock.recvfrom(65536)
        
        # Parse vehicle states
        vehicles = parse_vehicles(data)
        
        if not vehicles:
            continue
        
        ego = vehicles[0]
        
        # Simple ACC logic
        target_speed = 20.0  # m/s
        
        # Find lead vehicle
        lead = find_lead_vehicle(ego, vehicles[1:])
        if lead:
            # Following mode
            distance = lead.x - ego.x
            time_gap = distance / max(ego.speed, 0.1)
            if time_gap < 2.0:
                target_speed = min(ego.speed - 2.0, lead.speed)
        
        # Send control command back to middleware
        cmd = ControlCommand(ego.id, target_speed)
        send_sock.sendto(cmd.serialize(), ('127.0.0.1', 53995))
        
        print(f"Frame: ego_speed={ego.speed:.1f}, target={target_speed:.1f}")

if __name__ == '__main__':
    main()
```

## Project Structure

```
sim_middleware/
├── CMakeLists.txt
├── README.md
├── config.yaml                      # Main configuration
│
├── middleware/                      # Core middleware code
│   ├── data/                        # Data structures (CANONICAL FORMAT)
│   │   ├── vehicle_state.h
│   │   ├── scene_state.h
│   │   ├── control_command.h
│   │   └── sensor_data.h
│   │
│   ├── simulator/                   # Simulator adapters (inbound)
│   │   ├── simulator_interface.h
│   │   ├── simulator_factory.cpp
│   │   ├── esmini_adapter.h
│   │   ├── esmini_adapter.cpp
│   │   ├── carmaker_adapter.h
│   │   └── carmaker_adapter.cpp
│   │
│   ├── ipc/                         # IPC adapters (outbound)
│   │   ├── ipc_interface.h
│   │   ├── udp_adapter.h
│   │   ├── udp_adapter.cpp
│   │   ├── tcp_adapter.h
│   │   ├── tcp_adapter.cpp
│   │   ├── someip_adapter.h
│   │   ├── someip_adapter.cpp
│   │   ├── websocket_adapter.h
│   │   └── websocket_adapter.cpp
│   │
│   ├── core/                        # Middleware engine
│   │   ├── middleware_engine.h
│   │   ├── middleware_engine.cpp
│   │   ├── data_processor.h
│   │   └── data_processor.cpp
│   │
│   └── utils/                       # Utilities
│       ├── config_parser.h
│       ├── serialization.h
│       └── logger.h
│
├── apps/                            # Application examples
│   ├── main.cpp                     # Main middleware executable
│   ├── acc_app.py                   # Python ACC application
│   ├── visualization.html           # Web visualization (WebSocket)
│   └── logger_app.cpp               # C++ data logger
│
└── tests/                           # Unit tests
    ├── test_data_structures.cpp
    ├── test_simulator_adapters.cpp
    └── test_ipc_adapters.cpp
```

## Key Advantages of This Architecture

### 1. **Clear Separation of Concerns**
- **Simulator Layer**: Physics, dynamics (esmini, CarMaker)
- **Middleware Layer**: Data translation, IPC management
- **Application Layer**: Business logic (ACC, viz, logging)

### 2. **Simulator Independence**
- Applications use middleware format ONLY
- Switch simulators without touching application code
- Add new simulators by implementing `ISimulator`

### 3. **Multiple IPC Options**
- UDP: Fast, multicast capable
- TCP: Reliable, connection-oriented
- SOME/IP: Automotive standard
- WebSocket: Web-based tools

### 4. **Language Agnostic**
- Python, MATLAB, JavaScript, C++
- Any language with socket/IPC support
- No simulator library dependencies

### 5. **Scalable & Distributed**
- Run applications on different machines
- Multiple applications simultaneously
- One middleware, many consumers

### 6. **Production Ready**
- Uses automotive standards (SOME/IP)
- Supports CarMaker (industry standard)
- Real-time capable
- Comprehensive error handling

## Implementation Phases

### Phase 1: Core Data Structures (1 day)
- Implement `middleware::data::*`
- Unit tests for all structures
- Serialization/deserialization

### Phase 2: Simulator Adapters (2 days)
- `ISimulator` interface
- `EsminiAdapter` full implementation
- `CarMakerAdapter` stub with documentation
- Integration tests

### Phase 3: IPC Adapters (2 days)
- `IIPCAdapter` interface
- `UDPAdapter` implementation (priority)
- `TCPAdapter` implementation
- `WebSocketAdapter` for visualization

### Phase 4: Middleware Engine (1 day)
- `MiddlewareEngine` core loop
- Configuration parsing
- Data pipeline orchestration

### Phase 5: Application Examples (1 day)
- Python ACC application
- Web visualization
- Data logger

### Phase 6: Testing & Documentation (1 day)
- Integration testing
- Performance benchmarking
- User documentation

**Total: ~8 days for complete system**
