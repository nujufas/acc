#!/bin/bash
# Run the independent ACC application

cd "$(dirname "$0")"

echo "Starting independent ACC application..."
echo "Listening for OSI data on port 48198"
echo "Sending commands to esmini on port 53995"
echo ""

python3 acc_application.py
