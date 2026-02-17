#!/bin/bash
# Test the IPC-based ACC system
# This script runs both esmini and ACC app in parallel

cd "$(dirname "$0")"

echo "======================================"
echo "Testing IPC-based ACC System"
echo "======================================"
echo ""
echo "This will start:"
echo "  1. esmini (sending OSI via UDP)"
echo "  2. ACC application (receiving OSI, sending commands)"
echo ""
echo "Press Ctrl+C to stop both processes"
echo ""

# Function to cleanup on exit
cleanup() {
    echo ""
    echo "Stopping processes..."
    kill $ESMINI_PID $ACC_PID 2>/dev/null
    wait $ESMINI_PID $ACC_PID 2>/dev/null
    echo "Test complete"
    exit 0
}

trap cleanup INT TERM

# Start ACC application first (so it's ready to receive)
echo "Starting ACC application..."
python3 acc_application.py &
ACC_PID=$!
sleep 2

# Start esmini
echo "Starting esmini..."
./run_esmini.sh &
ESMINI_PID=$!

# Wait for both processes
wait $ACC_PID $ESMINI_PID
