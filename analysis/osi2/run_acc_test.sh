#!/bin/bash
# ACC test with external vehicle control

cd "$(dirname "$0")"

echo "=== ACC Control Test ==="
echo ""
echo "This test demonstrates Adaptive Cruise Control:"
echo "  - Ego vehicle controlled by Python ACC algorithm"
echo "  - Target vehicle drives at constant speed"
echo "  - ACC maintains safe following distance"
echo ""
echo "Starting vehicle controller in background..."
python3 vehicle_controller.py &
CONTROLLER_PID=$!

# Give controller time to start
sleep 2

echo "Starting esmini simulation..."
../../esmini/bin/esmini --window 60 60 800 400 \
                         --osc acc_scenario.xosc \
                         --osi_receiver_ip 127.0.0.1 \
                         --fixed_timestep 0.05

# Wait a bit for clean shutdown
sleep 1

echo ""
echo "Stopping controller..."
kill $CONTROLLER_PID 2>/dev/null

echo "Test complete!"
