#!/bin/bash
# Run ACC system with orchestrator

# Ensure we're in the right directory
cd "$(dirname "$0")"

# Make sure scripts are executable
chmod +x orchestrator.py

# Run with default settings (continuous monitoring)
echo "Starting ACC System with Orchestrator"
echo "Press Ctrl+C to stop"
echo ""

python3 orchestrator.py

echo ""
echo "Orchestrator stopped"
