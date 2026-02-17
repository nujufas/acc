#!/bin/bash
# Simple OSI communication test

cd "$(dirname "$0")"

echo "=== OSI Communication Test ==="
echo ""
echo "Starting OSI receiver in background..."
python3 osi_receiver.py &
RECEIVER_PID=$!

# Give receiver time to start
sleep 1

echo "Starting esmini simulation..."
../../esmini/bin/esmini --headless --fixed_timestep 0.05 --osc simple_scenario.xosc --osi_receiver_ip 127.0.0.1

# Wait a bit for messages to be processed
sleep 1

echo ""
echo "Stopping receiver..."
kill $RECEIVER_PID 2>/dev/null

echo "Test complete!"
