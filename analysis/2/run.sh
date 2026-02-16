#!/bin/bash

# Run ACC test with external Python controller
# Change to the directory where this script is located
cd "$(dirname "$0")"

# Check Python version
PYTHON_CMD=$(which python3)
if [ -z "$PYTHON_CMD" ]; then
    echo "Error: python3 not found"
    exit 1
fi

echo "====================================================="
echo "  ACC Test with External Python Controller"
echo "====================================================="
echo "Python: $PYTHON_CMD"
echo "Scenario: xosc/acc-test-external.xosc"
echo ""
echo "The Python ACC controller will:"
echo "  - Read vehicle states from esmini"
echo "  - Calculate ACC control outputs"
echo "  - Send speed commands back to esmini"
echo ""
echo "====================================================="
echo ""

# Run the Python ACC controller
# It will initialize esmini internally using esminiLib
$PYTHON_CMD acc_controller.py

echo ""
echo "====================================================="
echo "Test completed!"
echo "====================================================="
