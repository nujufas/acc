#!/usr/bin/env python3
"""
Simple OSI receiver test
"""
import socket
import sys
import time

def main():
    print("Simple OSI UDP Receiver Test")
    print("="*60)
    
    # Create UDP socket
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', 48190))
    sock.settimeout(10.0)  # 10 second timeout
    
    print("Listening on UDP port 48190...")
    print("Waiting for data...")
    
    packet_count = 0
    start_time = time.time()
    
    try:
        while packet_count < 50:  # Receive 50 packets then stop
            try:
                data, addr = sock.recvfrom(65536)
                packet_count += 1
                
                if packet_count == 1:
                    print(f"\n✓ First packet received from {addr}")
                    print(f"  Size: {len(data)} bytes")
                    print(f"  First 50 bytes: {data[:50].hex()}")
                
                if packet_count % 10 == 0:
                    elapsed = time.time() - start_time
                    rate = packet_count / elapsed
                    print(f"Received {packet_count} packets ({rate:.1f} Hz)")
                    
            except socket.timeout:
                print("\n✗ Timeout - no data received for 10 seconds")
                break
                
    except KeyboardInterrupt:
        print("\n\nInterrupted by user")
    
    finally:
        elapsed = time.time() - start_time
        sock.close()
        print(f"\n{'='*60}")
        print(f"Total packets received: {packet_count}")
        print(f"Duration: {elapsed:.2f}s")
        if packet_count > 0:
            print(f"Average rate: {packet_count/elapsed:.1f} Hz")
        print(f"{'='*60}")

if __name__ == '__main__':
    main()
