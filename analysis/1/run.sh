#!/bin/bash

# Run ACC test scenario
# Change to the directory where this script is located
cd "$(dirname "$0")"

# Path to esmini executable
ESMINI_BIN="../../esmini/bin/esmini"

# Check if esmini exists
if [ ! -f "$ESMINI_BIN" ]; then
    echo "Error: esmini not found at $ESMINI_BIN"
    exit 1
fi

# Run the test scenario
echo "Running ACC test scenario..."
echo "Scenario: xosc/acc-test.xosc"
echo "=========================================="

$ESMINI_BIN --osc xosc/acc-test.xosc \
    --window 60 60 1024 576 \
    --info_text 2 \
    --record acc_test_output.dat \
    --osi_file acc_test_output.osi

echo ""
echo "=========================================="
echo "Test completed!"
echo "Output files:"
echo "  - acc_test_output.dat (recorded positions/states)"
echo "  - acc_test_output.osi (OSI sensor data)"
