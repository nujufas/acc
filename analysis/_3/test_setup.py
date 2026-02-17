#!/usr/bin/env python3
"""Quick test to verify IPC communication setup"""

import socket
import time

print("Testing IPC setup...")
print()

# Test 1: Can we create OSI receiver socket?
try:
    osi_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    osi_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    osi_sock.bind(('', 48190))
    osi_sock.settimeout(1.0)
    print("✓ OSI receiver socket created on port 48190")
    osi_sock.close()
except Exception as e:
    print(f"✗ Failed to create OSI receiver: {e}")
    exit(1)

# Test 2: Can we create command sender socket?
try:
    cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    print("✓ Command sender socket created")
    cmd_sock.close()
except Exception as e:
    print(f"✗ Failed to create command sender: {e}")
    exit(1)

# Test 3: Can we import OSI?
try:
    import sys
    sys.path.insert(0, '../../esmini/scripts')
    from osi3.osi_groundtruth_pb2 import GroundTruth
    print("✓ OSI protobuf available")
except ImportError as e:
    print(f"⚠ OSI protobuf not available: {e}")
    print("  App will run in fallback mode")

print()
print("IPC setup verification complete!")
print()
print("Ready to run:")
print("  Terminal 1: ./run_acc.sh")
print("  Terminal 2: ./run_esmini.sh")
