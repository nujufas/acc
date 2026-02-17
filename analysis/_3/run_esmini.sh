#!/bin/bash
# Run esmini with OSI UDP output enabled

cd "$(dirname "$0")"

echo "Starting esmini with OSI UDP output..."
echo "OSI data will be sent to 127.0.0.1:48190 (esmini default)"
echo ""

../../esmini/bin/esmini \
    --osc xosc/acc-test-ipc.xosc \
    --window 1024 576 \
    --trails 2 \
    --osi_receiver_ip 127.0.0.1 \
    --osi_file \
    --info_text 2
