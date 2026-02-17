#!/bin/bash
# Simple test - start controller and esmini with visualization

cd "$(dirname "$0")"

echo "Starting ACC controller..."
python3 vehicle_controller.py &
CONTROLLER_PID=$!

echo "Waiting for controller to initialize..."
sleep 2

echo "Starting esmini (close window to stop)..."
../../esmini/bin/esmini --window 60 60 800 400 \
                         --osc acc_scenario.xosc \
                         --osi_receiver_ip 127.0.0.1 \
                         --fixed_timestep 0.05

echo ""
echo "Cleaning up..."
kill $CONTROLLER_PID 2>/dev/null
wait $CONTROLLER_PID 2>/dev/null

echo "Done!"
