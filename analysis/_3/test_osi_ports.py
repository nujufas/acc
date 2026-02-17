#!/usr/bin/env python3
"""Test OSI receiver to discover which port esmini is actually using"""

import socket
import sys

ports_to_try = [48190, 48195, 48198, 48199, 48200]

print("Testing OSI ports...")
for port in ports_to_try:
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(('', port))
        sock.settimeout(2.0)
        print(f"Listening on port {port}...")
        
        try:
            data, addr = sock.recvfrom(65535)
            print(f"\n✓ RECEIVED DATA ON PORT {port}!")
            print(f"  From: {addr}")
            print(f"  Size: {len(data)} bytes")
            sock.close()
            sys.exit(0)
        except socket.timeout:
            print(f"  No data on port {port}")
        sock.close()
    except Exception as e:
        print(f"  Error on port {port}: {e}")

print("\nNo OSI data received on any tested port")
