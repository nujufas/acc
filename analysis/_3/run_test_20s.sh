#!/bin/bash
# Run 20-second test with orchestrator

cd "$(dirname "$0")"

echo "Running 20-second ACC test..."
python3 orchestrator.py --duration 20

echo ""
echo "Test complete. Check logs/ directory for results."
