"""
OSI receiver with vehicle control capability.
Receives OSI data from esmini and sends control commands (throttle/brake) back.

This implements a simple Adaptive Cruise Control (ACC) logic:
- Maintains target speed when no vehicle ahead
- Adjusts speed to maintain safe following distance
"""

from socket import socket, AF_INET, SOCK_DGRAM, timeout
import struct
import sys
import os
import time

# Add current directory to path to find osi3 module
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from osi3.osi_groundtruth_pb2 import GroundTruth

# Configuration
OSI_PORT = 48198
CONTROL_BASE_PORT = 53995
EGO_ID = 0  # Control first vehicle

# UDPDriver input modes
INPUT_MODE_DRIVER_INPUT = 1  # throttle, brake, steering
INPUT_MODE_STATE_XYH = 3     # position and heading

# ACC parameters
TARGET_SPEED = 20.0  # m/s (~72 km/h)
SAFE_TIME_GAP = 2.0  # seconds
MIN_DISTANCE = 10.0  # meters
MAX_THROTTLE = 1.0
MAX_BRAKE = 1.0


class OSIReceiver:
    """Receives and parses OSI GroundTruth messages from esmini via UDP"""
    
    def __init__(self, port=OSI_PORT, timeout_sec=5):
        self.port = port
        self.buffersize = 8208  # MAX OSI data size + header
        self.sock = socket(AF_INET, SOCK_DGRAM)
        self.sock.settimeout(timeout_sec)
        self.sock.bind(('127.0.0.1', port))
        self.osi_msg = GroundTruth()
        print(f'OSI Receiver listening on 127.0.0.1:{port}')
    
    def receive(self):
        """Receive and parse a complete OSI message (may arrive in multiple parts)"""
        done = False
        next_index = 1
        complete_msg = b''
        
        while not done:
            msg = self.sock.recvfrom(self.buffersize)[0]
            
            # Extract header: counter(int) + size(unsigned int) + frame
            header_size = 4 + 4
            counter, size, frame = struct.unpack('iI{}s'.format(len(msg) - header_size), msg)
            
            if not (len(frame) == size == len(msg) - 8):
                print('Error: Invalid message lengths')
                return None
            
            if counter == 1:  # New message
                complete_msg = b''
                next_index = 1
            
            if counter == 1 or abs(counter) == next_index:
                complete_msg += frame
                next_index += 1
                if counter < 0:  # Negative means end of message
                    done = True
            else:
                next_index = 1  # Out of sync, reset
        
        self.osi_msg.ParseFromString(complete_msg)
        return self.osi_msg
    
    def close(self):
        """Close the UDP socket"""
        self.sock.close()


class VehicleController:
    """Sends control commands to esmini via UDPDriver"""
    
    def __init__(self, vehicle_id=0, base_port=CONTROL_BASE_PORT):
        self.vehicle_id = vehicle_id
        self.port = base_port + vehicle_id
        self.sock = socket(AF_INET, SOCK_DGRAM)
        self.addr = ('127.0.0.1', self.port)
        self.version = 1
        self.frame_nr = 0
        print(f'Vehicle Controller for ID={vehicle_id} sending to port {self.port}')
    
    def send_driver_input(self, throttle=0.0, brake=0.0, steering=0.0):
        """
        Send driver input control message.
        
        Args:
            throttle: 0.0 to 1.0 (accelerator pedal position)
            brake: 0.0 to 1.0 (brake pedal position)
            steering: -1.0 to 1.0 (steering wheel angle, normalized)
        """
        # Clamp values
        throttle = max(0.0, min(1.0, throttle))
        brake = max(0.0, min(1.0, brake))
        steering = max(-1.0, min(1.0, steering))
        
        # Pack message: version, mode, object_id, frame, throttle, brake, clutch, steering, handbrake
        msg = struct.pack(
            'iiiiddddB',
            self.version,
            INPUT_MODE_DRIVER_INPUT,
            self.vehicle_id,
            self.frame_nr,
            throttle,
            brake,
            0.0,  # clutch (not used)
            steering,
            0     # handbrake
        )
        
        self.sock.sendto(msg, self.addr)
        self.frame_nr += 1
    
    def close(self):
        """Close the UDP socket"""
        self.sock.close()


class SimpleACC:
    """Simple Adaptive Cruise Control logic"""
    
    def __init__(self, ego_id, target_speed=TARGET_SPEED):
        self.ego_id = ego_id
        self.target_speed = target_speed
        self.safe_time_gap = SAFE_TIME_GAP
        self.min_distance = MIN_DISTANCE
    
    def compute_control(self, ego_obj, lead_obj=None):
        """
        Compute throttle and brake based on ego state and leading vehicle.
        
        Returns:
            (throttle, brake) tuple
        """
        if ego_obj is None:
            return (0.0, 0.0)
        
        ego_speed = ego_obj.base.velocity.x
        
        # No leading vehicle - cruise control mode
        if lead_obj is None:
            if ego_speed < self.target_speed:
                throttle = min(0.5, (self.target_speed - ego_speed) / 5.0)
                return (throttle, 0.0)
            elif ego_speed > self.target_speed:
                brake = min(0.3, (ego_speed - self.target_speed) / 10.0)
                return (0.0, brake)
            else:
                return (0.0, 0.0)
        
        # Leading vehicle present - ACC mode
        ego_pos = ego_obj.base.position.x
        lead_pos = lead_obj.base.position.x
        lead_speed = lead_obj.base.velocity.x
        
        # Calculate relative distance and velocity
        distance = lead_pos - ego_pos
        relative_speed = ego_speed - lead_speed
        
        # Desired distance based on time gap
        desired_distance = max(self.min_distance, ego_speed * self.safe_time_gap)
        
        # Distance error
        distance_error = distance - desired_distance
        
        # Simple PD controller
        if distance_error < 0:  # Too close - brake
            brake_intensity = min(0.8, -distance_error / 20.0)
            if relative_speed > 0:  # And approaching
                brake_intensity += min(0.2, relative_speed / 10.0)
            return (0.0, min(MAX_BRAKE, brake_intensity))
        
        elif distance_error > 10.0:  # Far enough - accelerate
            if ego_speed < min(self.target_speed, lead_speed):
                throttle = min(0.6, distance_error / 30.0)
                return (throttle, 0.0)
        
        # In optimal range - maintain speed
        if ego_speed < lead_speed:
            return (0.2, 0.0)
        elif ego_speed > lead_speed:
            return (0.0, 0.1)
        
        return (0.0, 0.0)


def find_ego_and_lead(osi_msg, ego_id):
    """
    Find ego vehicle and leading vehicle from OSI message.
    
    Returns:
        (ego_obj, lead_obj) tuple or (None, None)
    """
    if len(osi_msg.moving_object) == 0:
        return (None, None)
    
    ego_obj = None
    
    # Find ego vehicle (object with matching ID or first object)
    for obj in osi_msg.moving_object:
        if obj.id.value == ego_id:
            ego_obj = obj
            break
    
    if ego_obj is None:
        ego_obj = osi_msg.moving_object[0]
    
    # Find leading vehicle (closest vehicle ahead in same lane)
    lead_obj = None
    min_distance = float('inf')
    ego_x = ego_obj.base.position.x
    ego_y = ego_obj.base.position.y
    
    for obj in osi_msg.moving_object:
        if obj.id.value == ego_obj.id.value:
            continue
        
        obj_x = obj.base.position.x
        obj_y = obj.base.position.y
        
        # Check if ahead and in similar lateral position (same lane)
        if obj_x > ego_x and abs(obj_y - ego_y) < 2.0:
            distance = obj_x - ego_x
            if distance < min_distance:
                min_distance = distance
                lead_obj = obj
    
    return (ego_obj, lead_obj)


def main():
    """Main control loop"""
    print("=" * 60)
    print("OSI-based Vehicle Controller with Simple ACC")
    print("=" * 60)
    print()
    print("Configuration:")
    print(f"  Target Speed: {TARGET_SPEED:.1f} m/s ({TARGET_SPEED * 3.6:.1f} km/h)")
    print(f"  Safe Time Gap: {SAFE_TIME_GAP:.1f} seconds")
    print(f"  Minimum Distance: {MIN_DISTANCE:.1f} meters")
    print()
    print("Starting receiver and controller...")
    print()
    
    receiver = OSIReceiver()
    controller = VehicleController(vehicle_id=EGO_ID)
    acc = SimpleACC(ego_id=EGO_ID, target_speed=TARGET_SPEED)
    
    try:
        msg_count = 0
        last_print_time = time.time()
        
        while True:
            try:
                # Receive OSI data
                osi_msg = receiver.receive()
                if osi_msg is None:
                    continue
                
                msg_count += 1
                
                # Find ego and leading vehicle
                ego_obj, lead_obj = find_ego_and_lead(osi_msg, EGO_ID)
                
                if ego_obj is None:
                    continue
                
                # Compute control commands
                throttle, brake = acc.compute_control(ego_obj, lead_obj)
                
                # Send control commands
                controller.send_driver_input(throttle=throttle, brake=brake, steering=0.0)
                
                # Print status every 0.5 seconds
                current_time = time.time()
                if current_time - last_print_time >= 0.5:
                    ego_speed = ego_obj.base.velocity.x
                    ego_x = ego_obj.base.position.x
                    
                    print(f"\r[{msg_count:04d}] t={osi_msg.timestamp.seconds}.{osi_msg.timestamp.nanos//1000000:03d}s | "
                          f"Ego: x={ego_x:6.1f}m v={ego_speed:5.2f}m/s ({ego_speed*3.6:5.1f}km/h)", end='')
                    
                    if lead_obj:
                        lead_x = lead_obj.base.position.x
                        lead_speed = lead_obj.base.velocity.x
                        distance = lead_x - ego_x
                        print(f" | Lead: x={lead_x:6.1f}m v={lead_speed:5.2f}m/s dist={distance:5.1f}m", end='')
                    else:
                        print(f" | No lead vehicle" + " " * 35, end='')
                    
                    print(f" | Ctrl: T={throttle:.2f} B={brake:.2f}", end='', flush=True)
                    last_print_time = current_time
                
            except timeout:
                print('\nTimeout - no data received for 5 seconds')
                break
                
    except KeyboardInterrupt:
        print('\n\nStopped by user')
    finally:
        receiver.close()
        controller.close()
        print('\nController closed')


if __name__ == '__main__':
    main()
