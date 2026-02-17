"""
Simple OSI receiver for testing esmini OSI communication.
Based on esmini's testUDPDriver-minimalistic-example-osi.py

Prerequisites:
    Python 3
    pip install protobuf==3.20.2

Usage:
    python3 osi_receiver.py
"""

from socket import socket, AF_INET, SOCK_DGRAM, timeout
import struct
import sys
import os

# Add current directory to path to find osi3 module
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from osi3.osi_groundtruth_pb2 import GroundTruth

OSI_PORT = 48198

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
        
        # Large messages might be split into multiple parts
        # esmini adds a counter: 0, 1, 2... (negative means last part)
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
            
            # Compose complete message
            if counter == 1 or abs(counter) == next_index:
                complete_msg += frame
                next_index += 1
                if counter < 0:  # Negative means end of message
                    done = True
            else:
                next_index = 1  # Out of sync, reset
        
        # Parse and return message
        self.osi_msg.ParseFromString(complete_msg)
        return self.osi_msg
    
    def close(self):
        """Close the UDP socket"""
        self.sock.close()


def main():
    """Simple test: receive and print OSI data"""
    receiver = OSIReceiver()
    
    print('Waiting for OSI data from esmini...')
    print('Start esmini with: ./esmini/bin/esmini --headless --osc <scenario.xosc> --osi_receiver_ip 127.0.0.1')
    print()
    
    try:
        msg_count = 0
        while True:
            try:
                msg = receiver.receive()
                msg_count += 1
                
                print(f'\n=== Message #{msg_count} ===')
                print(f'Timestamp: {msg.timestamp.seconds}.{msg.timestamp.nanos:09d}')
                print(f'Moving objects: {len(msg.moving_object)}')
                
                for i, obj in enumerate(msg.moving_object):
                    print(f'\nObject[{i}] id={obj.id.value}')
                    print(f'  Position: x={obj.base.position.x:.2f} y={obj.base.position.y:.2f} z={obj.base.position.z:.2f}')
                    print(f'  Rotation: yaw={obj.base.orientation.yaw:.2f} pitch={obj.base.orientation.pitch:.2f} roll={obj.base.orientation.roll:.2f}')
                    print(f'  Velocity: x={obj.base.velocity.x:.2f} y={obj.base.velocity.y:.2f} z={obj.base.velocity.z:.2f}')
                
                if len(msg.stationary_object) > 0:
                    print(f'\nStationary objects: {len(msg.stationary_object)}')
                
            except timeout:
                print('Timeout - no data received for 5 seconds')
                break
                
    except KeyboardInterrupt:
        print('\nStopped by user')
    finally:
        receiver.close()
        print('Receiver closed')


if __name__ == '__main__':
    main()
