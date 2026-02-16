#!/usr/bin/env python3
"""
External ACC Controller for esmini
Uses esminiLib Python bindings to control the Ego vehicle
"""

import sys
import os
import time
import math

# Add esmini lib path
ESMINI_LIB_PATH = os.path.abspath("../../esmini/bin")
sys.path.append(ESMINI_LIB_PATH)

try:
    from esminiLib import *
except ImportError:
    print(f"ERROR: Could not import esminiLib from {ESMINI_LIB_PATH}")
    print("Make sure esmini Python bindings are available")
    sys.exit(1)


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
        
        # Derivative of distance error
        if dt > 0:
            distance_error_rate = (distance_error - self.prev_distance_error) / dt
        else:
            distance_error_rate = 0.0
        
        # ACC control law: proportional + derivative control
        # Negative error (too far) -> accelerate
        # Positive error (too close) -> decelerate
        accel = (-self.kp_distance * distance_error 
                 - self.kp_velocity * relative_velocity
                 - self.kd * distance_error_rate)
        
        # Limit to set speed
        if ego_speed >= self.set_speed_ms and accel > 0:
            accel = 0.0
        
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
    state = {
        'x': SE_GetObjectPositionX(obj_index),
        'y': SE_GetObjectPositionY(obj_index),
        'z': SE_GetObjectPositionZ(obj_index),
        'speed': SE_GetObjectSpeed(obj_index),
        'heading': SE_GetObjectHeading(obj_index),
        'lane_id': SE_GetObjectLaneId(obj_index),
        'road_id': SE_GetObjectRoadId(obj_index),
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
    
    # Initialize esmini with external control
    if SE_Init(scenario_file, 0, 1, 0, 0) != 0:
        print("ERROR: Failed to initialize esmini")
        sys.exit(1)
    
    print("esmini initialized successfully")
    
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
    print(f"{'Time':>6} {'EgoSpd':>8} {'TgtSpd':>8} {'Dist':>8} {'Accel':>8} {'Mode':>10}")
    print("-"*60)
    
    try:
        while SE_GetQuitFlag() == 0:
            # Step simulation
            if SE_Step() != 0:
                break
            
            current_time = SE_GetSimulationTime()
            
            # Get vehicle states
            ego_state = get_vehicle_state(ego_id)
            
            # Check if target vehicle exists and get its state
            try:
                target_state = get_vehicle_state(target_id)
            except:
                target_state = None
            
            # Calculate control
            accel = acc.calculate_control(ego_state, target_state, dt)
            
            # Apply control to ego vehicle
            SE_ReportObjectSpeed(ego_id, ego_state['speed'] + accel * dt)
            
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
                    print(f"{current_time:6.2f} {ego_speed_kmh:8.2f} {target_speed_kmh:8.2f} {distance:8.2f} {accel:8.2f} {mode:>10}")
                else:
                    mode = "CRUISE"
                    print(f"{current_time:6.2f} {ego_speed_kmh:8.2f} {'---':>8} {'---':>8} {accel:8.2f} {mode:>10}")
                
                prev_time = current_time
            
            time.sleep(dt)
    
    except KeyboardInterrupt:
        print("\n\nStopped by user")
    
    finally:
        print("\n" + "="*60)
        print("Simulation ended")
        print("="*60)
        SE_Close()


if __name__ == "__main__":
    main()
