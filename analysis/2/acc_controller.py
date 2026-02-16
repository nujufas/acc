#!/usr/bin/env python3
"""
External ACC Controller for esmini
Uses esminiLib Python bindings to control the Ego vehicle
"""

import sys
import os
import time
import math
import ctypes

# Load esmini library
ESMINI_LIB_PATH = os.path.abspath("../../esmini/bin")

try:
    if sys.platform == "linux" or sys.platform == "linux2":
        se = ctypes.CDLL(os.path.join(ESMINI_LIB_PATH, "libesminiLib.so"))
    elif sys.platform == "darwin":
        se = ctypes.CDLL(os.path.join(ESMINI_LIB_PATH, "libesminiLib.dylib"))
    elif sys.platform == "win32":
        se = ctypes.CDLL(os.path.join(ESMINI_LIB_PATH, "esminiLib.dll"))
    else:
        print(f"ERROR: Unsupported platform: {sys.platform}")
        sys.exit(1)
    print(f"Loaded esminiLib from: {ESMINI_LIB_PATH}")
except Exception as e:
    print(f"ERROR: Could not load esminiLib from {ESMINI_LIB_PATH}")
    print(f"Error: {e}")
    sys.exit(1)

# Define SE_ScenarioObjectState structure
class SE_ScenarioObjectState(ctypes.Structure):
    _fields_ = [
        ("id", ctypes.c_int),
        ("model_id", ctypes.c_int),
        ("ctrl_type", ctypes.c_int),
        ("timestamp", ctypes.c_float),
        ("x", ctypes.c_float),
        ("y", ctypes.c_float),
        ("z", ctypes.c_float),
        ("h", ctypes.c_float),
        ("p", ctypes.c_float),
        ("r", ctypes.c_float),
        ("roadId", ctypes.c_int),
        ("junctionId", ctypes.c_int),
        ("t", ctypes.c_float),
        ("laneId", ctypes.c_int),
        ("laneOffset", ctypes.c_float),
        ("s", ctypes.c_float),
        ("speed", ctypes.c_float),
        ("centerOffsetX", ctypes.c_float),
        ("centerOffsetY", ctypes.c_float),
        ("centerOffsetZ", ctypes.c_float),
        ("width", ctypes.c_float),
        ("length", ctypes.c_float),
        ("height", ctypes.c_float),
        ("objectType", ctypes.c_int),
        ("objectCategory", ctypes.c_int),
        ("wheel_angle", ctypes.c_float),
        ("wheel_rot", ctypes.c_float),
        ("visibilityMask", ctypes.c_int),
    ]

# Configure return types for esmini functions
se.SE_GetObjectState.argtypes = [ctypes.c_int, ctypes.POINTER(SE_ScenarioObjectState)]
se.SE_GetObjectState.restype = ctypes.c_int
se.SE_GetSimulationTime.restype = ctypes.c_float
se.SE_GetQuitFlag.restype = ctypes.c_int
se.SE_Step.restype = ctypes.c_int
se.SE_Init.restype = ctypes.c_int
se.SE_ReportObjectSpeed.argtypes = [ctypes.c_int, ctypes.c_float]
se.SE_ReportObjectSpeed.restype = ctypes.c_int


class ACCController:
    """Adaptive Cruise Control Controller"""
    
    def __init__(self, time_gap=1.0, set_speed_kmh=120.0, max_accel=3.0, max_decel=8.0):
        """
        Initialize ACC controller
        
        Args:
            time_gap: Desired time headway in seconds (default: 1.0s)
            set_speed_kmh: Target cruise speed in km/h (default: 120)
            max_accel: Maximum acceleration in m/s² (default: 3.0)
            max_decel: Maximum deceleration in m/s² (default: 8.0)
        """
        self.time_gap = time_gap
        self.set_speed_ms = set_speed_kmh / 3.6  # Convert to m/s
        self.max_accel = max_accel
        self.max_decel = max_decel
        
        # Controller gains (tunable)
        self.kp_distance = 0.5  # Proportional gain for distance error
        self.kp_velocity = 0.8  # Proportional gain for velocity error
        self.kd = 0.3  # Derivative gain
        
        # State tracking
        self.prev_distance_error = 0.0
        self.prev_time = 0.0
        
        print(f"ACC Controller initialized:")
        print(f"  Time Gap: {self.time_gap}s")
        print(f"  Set Speed: {set_speed_kmh} km/h ({self.set_speed_ms:.2f} m/s)")
        print(f"  Max Accel: {self.max_accel} m/s²")
        print(f"  Max Decel: {self.max_decel} m/s²")
    
    def calculate_distance(self, ego_pos, target_pos):
        """Calculate Euclidean distance between two vehicles"""
        dx = target_pos['x'] - ego_pos['x']
        dy = target_pos['y'] - ego_pos['y']
        return math.sqrt(dx*dx + dy*dy)
    
    def is_in_same_lane(self, ego_lane_id, target_lane_id):
        """Check if both vehicles are in the same lane"""
        return ego_lane_id == target_lane_id
    
    def calculate_control(self, ego_state, target_state, dt):
        """
        Calculate ACC control output (acceleration)
        
        Args:
            ego_state: Dictionary with ego vehicle state (x, y, speed, lane_id)
            target_state: Dictionary with target vehicle state (x, y, speed, lane_id) or None
            dt: Time step in seconds
            
        Returns:
            Acceleration command in m/s²
        """
        ego_speed = ego_state['speed']
        
        # If no target vehicle or not in same lane, use cruise control mode
        if target_state is None or not self.is_in_same_lane(ego_state['lane_id'], target_state['lane_id']):
            return self._cruise_control(ego_speed)
        
        # Calculate relative distance and velocity
        distance = self.calculate_distance(
            {'x': ego_state['x'], 'y': ego_state['y']},
            {'x': target_state['x'], 'y': target_state['y']}
        )
        target_speed = target_state['speed']
        relative_velocity = ego_speed - target_speed  # Positive if closing in
        
        # Desired following distance based on time gap
        desired_distance = self.time_gap * ego_speed + 5.0  # 5m minimum safety margin
        
        # Distance error (positive = too close, negative = too far)
        distance_error = desired_distance - distance
        
        # Time-to-collision check
        if relative_velocity > 0 and distance > 0:
            ttc = distance / relative_velocity
        else:
            ttc = float('inf')
        
        # Derivative of distance error
        if dt > 0:
            distance_error_rate = (distance_error - self.prev_distance_error) / dt
        else:
            distance_error_rate = 0.0
        
        # ACC control law: proportional + derivative control
        # If closing in too fast, apply stronger braking
        if ttc < 3.0 and distance < desired_distance:  # Emergency braking condition
            accel = -self.max_decel * 0.5  # Strong deceleration
        elif distance_error > 0:  # Too close
            accel = -self.kp_distance * distance_error - self.kp_velocity * relative_velocity
        else:  # Too far - accelerate towards set speed
            accel = min(self.max_accel, -self.kp_distance * distance_error - self.kp_velocity * relative_velocity * 0.5)
        
        # Limit acceleration to not exceed set speed
        if ego_speed >= self.set_speed_ms and accel > 0:
            accel = min(0.0, accel)  # Allow deceleration, prevent acceleration
        
        # Apply acceleration limits
        accel = max(-self.max_decel, min(self.max_accel, accel))
        
        # Update previous state
        self.prev_distance_error = distance_error
        
        return accel
    
    def _cruise_control(self, ego_speed):
        """Simple cruise control mode when no target vehicle"""
        speed_error = self.set_speed_ms - ego_speed
        
        if abs(speed_error) < 0.5:  # Within tolerance
            return 0.0
        
        # Proportional control to reach set speed
        accel = self.kp_velocity * speed_error
        return max(-self.max_decel, min(self.max_accel, accel))


def get_vehicle_state(obj_index):
    """Get vehicle state from esmini"""
    state_struct = SE_ScenarioObjectState()
    if se.SE_GetObjectState(obj_index, ctypes.byref(state_struct)) != 0:
        raise Exception(f"Failed to get state for object {obj_index}")
    
    state = {
        'x': state_struct.x,
        'y': state_struct.y,
        'z': state_struct.z,
        'speed': state_struct.speed,
        'heading': state_struct.h,
        'lane_id': state_struct.laneId,
        'road_id': state_struct.roadId,
    }
    return state


def main():
    """Main control loop"""
    # Initialize esmini
    scenario_file = "xosc/acc-test-external.xosc"
    
    if not os.path.exists(scenario_file):
        print(f"ERROR: Scenario file not found: {scenario_file}")
        sys.exit(1)
    
    print(f"Loading scenario: {scenario_file}")
    
    # Initialize esmini with external control (headless mode for testing)
    if se.SE_Init(scenario_file.encode('ascii'), 0, 1, 0, 0) != 0:
        print("ERROR: Failed to initialize esmini")
        sys.exit(1)
    
    print("esmini initialized successfully")
    print("Starting to read vehicle states...")
    
    # Get object indices
    ego_id = 0  # Ego vehicle (first object)
    target_id = 1  # Target vehicle (second object)
    
    # Initialize ACC controller
    acc = ACCController(
        time_gap=1.0,
        set_speed_kmh=120.0,
        max_accel=3.0,
        max_decel=8.0
    )
    
    # Simulation parameters
    dt = 0.02  # 20ms time step (50 Hz)
    prev_time = 0.0
    
    print("\n" + "="*60)
    print("Starting ACC control loop...")
    print("="*60)
    print(f"{'Time':>6} {'EgoSpd':>8} {'TgtSpd':>8} {'Dist':>8} {'Accel':>8} {'Mode':>10} {'EgoPos':>8}")
    print("-"*60)
    sys.stdout.flush()
    
    try:
        iteration = 0
        while se.SE_GetQuitFlag() == 0:
            iteration += 1
            # Step simulation
            if se.SE_Step() != 0:
                break
            
            current_time = se.SE_GetSimulationTime()
            
            # Get vehicle states
            ego_state = get_vehicle_state(ego_id)
            
            # Check if target vehicle exists and get its state
            try:
                target_state = get_vehicle_state(target_id)
            except:
                target_state = None
            
            # Calculate control
            accel = acc.calculate_control(ego_state, target_state, dt)
            
            # Apply control - integrate acceleration to get new speed
            new_speed = max(0.0, ego_state['speed'] + accel * dt)
            
            # Report speed to esmini - with mode=additive, default controller will handle position update
            se.SE_ReportObjectSpeed(ego_id, new_speed)
            
            # Print status every 0.5 seconds
            if current_time - prev_time >= 0.5:
                ego_speed_kmh = ego_state['speed'] * 3.6
                
                if target_state and acc.is_in_same_lane(ego_state['lane_id'], target_state['lane_id']):
                    target_speed_kmh = target_state['speed'] * 3.6
                    distance = acc.calculate_distance(
                        {'x': ego_state['x'], 'y': ego_state['y']},
                        {'x': target_state['x'], 'y': target_state['y']}
                    )
                    mode = "FOLLOWING"
                    print(f"{current_time:6.2f} {ego_speed_kmh:8.2f} {target_speed_kmh:8.2f} {distance:8.2f} {accel:8.2f} {mode:>10} EgoPos={ego_state['x']:7.1f}", flush=True)
                else:
                    mode = "CRUISE"
                    print(f"{current_time:6.2f} {ego_speed_kmh:8.2f} {'---':>8} {'---':>8} {accel:8.2f} {mode:>10} EgoPos={ego_state['x']:7.1f}", flush=True)
                
                prev_time = current_time
            
            time.sleep(dt)
    
    except KeyboardInterrupt:
        print("\n\nStopped by user")
    
    finally:
        print("\n" + "="*60)
        print("Simulation ended")
        print("="*60)
        se.SE_Close()


if __name__ == "__main__":
    main()
