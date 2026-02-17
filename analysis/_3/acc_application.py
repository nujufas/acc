#!/usr/bin/env python3
"""
Independent ACC Application using IPC (UDP) to communicate with esmini

This application:
1. Receives OSI groundtruth data from esmini via UDP
2. Extracts vehicle states (ego and target)
3. Calculates ACC control
4. Sends vehicle state commands back to esmini via UDP
"""

import socket
import struct
import time
import sys
import math

# Try to import OSI protobuf - if not available, we'll use raw parsing
try:
    sys.path.insert(0, '../../esmini/scripts')
    from osi3.osi_groundtruth_pb2 import GroundTruth
    OSI_AVAILABLE = True
    print("OSI protobuf available")
except ImportError:
    OSI_AVAILABLE = False
    print("Warning: OSI protobuf not available, using simplified state extraction")


class ACCController:
    """Adaptive Cruise Control algorithm"""
    
    def __init__(self, time_gap=1.0, set_speed_kmh=120.0, max_accel=3.0, max_decel=8.0):
        self.time_gap = time_gap
        self.set_speed = set_speed_kmh / 3.6  # Convert to m/s
        self.max_accel = max_accel
        self.max_decel = max_decel
        
        # Controller gains
        self.kp_distance = 0.5
        self.kp_velocity = 0.8
        self.kd = 0.3
        
        # State
        self.prev_distance_error = 0.0
        
        print(f"ACC Controller initialized:")
        print(f"  Time Gap: {self.time_gap}s")
        print(f"  Set Speed: {set_speed_kmh} km/h ({self.set_speed:.2f} m/s)")
        print(f"  Max Accel: {self.max_accel} m/s²")
        print(f"  Max Decel: {self.max_decel} m/s²")
    
    def calculate_distance(self, ego_pos, target_pos):
        """Calculate Euclidean distance"""
        dx = target_pos['x'] - ego_pos['x']
        dy = target_pos['y'] - ego_pos['y']
        return math.sqrt(dx*dx + dy*dy)
    
    def is_in_same_lane(self, ego_lane_id, target_lane_id):
        """Check if vehicles are in same lane"""
        return ego_lane_id == target_lane_id
    
    def calculate_control(self, ego_state, target_state, dt):
        """Calculate ACC acceleration command"""
        
        # Check if we have a valid target in the same lane
        if target_state is None or not self.is_in_same_lane(ego_state['lane_id'], target_state['lane_id']):
            # Cruise mode - accelerate to set speed
            speed_error = self.set_speed - ego_state['speed']
            accel = self.kp_velocity * speed_error
            accel = max(-self.max_decel, min(self.max_accel, accel))
            return accel
        
        # Following mode - maintain safe distance
        distance = self.calculate_distance(
            {'x': ego_state['x'], 'y': ego_state['y']},
            {'x': target_state['x'], 'y': target_state['y']}
        )
        
        # Calculate desired distance (time gap based)
        desired_distance = ego_state['speed'] * self.time_gap
        
        # Distance error
        distance_error = distance - desired_distance
        
        # Relative velocity
        relative_velocity = target_state['speed'] - ego_state['speed']
        
        # Calculate TTC (Time To Collision) for emergency braking
        if relative_velocity < -0.1:  # Approaching
            ttc = distance / abs(relative_velocity)
            if ttc < 2.0:  # Emergency braking threshold
                return -self.max_decel
        
        # PD controller
        # P term: distance error
        p_term = self.kp_distance * distance_error
        
        # D term: rate of distance error change
        d_term = self.kd * (distance_error - self.prev_distance_error) / max(dt, 0.001)
        self.prev_distance_error = distance_error
        
        # Velocity matching term
        v_term = self.kp_velocity * relative_velocity
        
        # Combine terms
        accel = p_term + d_term + v_term
        
        # Limit acceleration
        accel = max(-self.max_decel, min(self.max_accel, accel))
        
        return accel


class IPCInterface:
    """Handle UDP communication with esmini"""
    
    def __init__(self, osi_recv_port=48190, cmd_send_port=53995, cmd_send_ip='127.0.0.1'):
        # Socket for receiving OSI data from esmini
        self.osi_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.osi_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.osi_sock.bind(('', osi_recv_port))
        self.osi_sock.settimeout(0.1)  # 100ms timeout
        
        # Socket for sending commands to esmini
        self.cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.cmd_addr = (cmd_send_ip, cmd_send_port)
        
        print(f"IPC Interface initialized:")
        print(f"  Receiving OSI on port: {osi_recv_port}")
        print(f"  Sending commands to: {cmd_send_ip}:{cmd_send_port}")
    
    def receive_osi_data(self):
        """Receive and parse OSI groundtruth data"""
        try:
            data, addr = self.osi_sock.recvfrom(65536)
            
            if not OSI_AVAILABLE:
                # Simple fallback - not parsing OSI, just return None
                return None
            
            # Parse OSI message
            gt = GroundTruth()
            gt.ParseFromString(data)
            
            return gt
            
        except socket.timeout:
            return None
        except Exception as e:
            print(f"Error receiving OSI data: {e}")
            return None
    
    def send_vehicle_state(self, heading, speed, wheel_angle=0.0):
        """
        Send vehicle state to esmini UDPDriverController
        Format: VEHICLE_STATE_H mode (stateH = 4)
        Header: version (int), mode (int), object_id (int), frame_nr (int)
        Data: heading (double), speed (double), wheelAngle (double), deadReckon (byte)
        """
        try:
            # Pack message with header
            dead_reckon = 1  # Enable dead reckoning
            message = struct.pack('iiiidddB', 
                1,           # version
                4,           # mode: stateH (heading, speed, wheel angle)
                0,           # object ID (ego vehicle)
                0,           # frame number (not used here)
                heading,     # heading in radians
                speed,       # speed in m/s
                wheel_angle, # wheel angle in radians
                dead_reckon  # dead reckoning flag
            )
            self.cmd_sock.sendto(message, self.cmd_addr)
            return True
        except Exception as e:
            print(f"Error sending vehicle state: {e}")
            return False
    
    def close(self):
        """Close sockets"""
        self.osi_sock.close()
        self.cmd_sock.close()


def extract_vehicle_states(gt):
    """Extract ego and target vehicle states from OSI groundtruth"""
    if gt is None or not OSI_AVAILABLE:
        return None, None
    
    ego_state = None
    target_state = None
    
    # Find ego (id=0) and target (id=1) vehicles
    for obj in gt.moving_object:
        state = {
            'id': obj.id.value,
            'x': obj.base.position.x,
            'y': obj.base.position.y,
            'z': obj.base.position.z,
            'heading': obj.base.orientation.yaw,
            'speed': math.sqrt(
                obj.base.velocity.x**2 + 
                obj.base.velocity.y**2
            ),
            'lane_id': -1  # OSI doesn't directly provide lane_id, need to infer
        }
        
        # Simple lane inference based on y-position (for straight road)
        # Assuming lanes at y = -1.5 (lane -1) and y = 1.5 (lane -2)
        if state['y'] < 0:
            state['lane_id'] = -1
        else:
            state['lane_id'] = -2
        
        if state['id'] == 0:
            ego_state = state
        elif state['id'] == 1:
            target_state = state
    
    return ego_state, target_state


def main():
    print("="*60)
    print("Independent ACC Application with IPC")
    print("="*60)
    
    if not OSI_AVAILABLE:
        print("\nWARNING: Running without OSI support")
        print("Install OSI protobuf to enable full functionality")
        print("For now, the app will start but won't process data correctly\n")
    
    # Initialize components
    acc = ACCController(
        time_gap=1.0,
        set_speed_kmh=120.0,
        max_accel=3.0,
        max_decel=8.0
    )
    
    ipc = IPCInterface()
    
    # Control parameters
    dt = 0.02  # 20ms (50 Hz)
    prev_time = time.time()
    iteration = 0
    
    # For calculating speed from acceleration
    current_speed = 1.0  # Initial speed (m/s)
    current_heading = 0.0  # Initial heading
    current_speed = 0.0    # Initial speed
    
    print("\n" + "="*60)
    print("Starting ACC control loop...")
    print("Sending initial command to esmini...")
    # Send initial command to trigger esmini to start sending OSI data
    ipc.send_vehicle_state(current_heading, current_speed)
    time.sleep(0.1)  # Give esmini time to process
    
    print("Waiting for OSI data from esmini...")
    print("="*60)
    print(f"{'Time':>6} {'EgoSpd':>8} {'TgtSpd':>8} {'Dist':>8} {'Accel':>8} {'Mode':>10}")
    print("-"*60)
    
    try:
        while True:
            iteration += 1
            current_time = time.time()
            
            # Receive OSI data
            gt = ipc.receive_osi_data()
            
            if gt is not None:
                # Extract vehicle states
                ego_state, target_state = extract_vehicle_states(gt)
                
                if ego_state is not None:
                    # Update current states
                    current_speed = ego_state['speed']
                    current_heading = ego_state['heading']
                    
                    # Calculate ACC control
                    accel = acc.calculate_control(ego_state, target_state, dt)
                    
                    # Integrate acceleration to speed
                    new_speed = max(0.0, current_speed + accel * dt)
                    
                    # Send vehicle state back to esmini
                    ipc.send_vehicle_state(current_heading, new_speed)
                    
                    # Print status every 0.5 seconds
                    if current_time - prev_time >= 0.5:
                        ego_speed_kmh = current_speed * 3.6
                        
                        if target_state and acc.is_in_same_lane(ego_state['lane_id'], target_state['lane_id']):
                            target_speed_kmh = target_state['speed'] * 3.6
                            distance = acc.calculate_distance(
                                {'x': ego_state['x'], 'y': ego_state['y']},
                                {'x': target_state['x'], 'y': target_state['y']}
                            )
                            mode = "FOLLOWING"
                            print(f"{gt.timestamp.seconds + 1e-9*gt.timestamp.nanos:6.2f} {ego_speed_kmh:8.2f} {target_speed_kmh:8.2f} {distance:8.2f} {accel:8.2f} {mode:>10}")
                        else:
                            mode = "CRUISE"
                            print(f"{gt.timestamp.seconds + 1e-9*gt.timestamp.nanos:6.2f} {ego_speed_kmh:8.2f} {'---':>8} {'---':>8} {accel:8.2f} {mode:>10}")
                        
                        prev_time = current_time
            
            # Sleep to maintain control rate
            time.sleep(dt)
            
    except KeyboardInterrupt:
        print("\n\nShutting down ACC application...")
    finally:
        ipc.close()
        print("ACC application terminated")


if __name__ == '__main__':
    main()
