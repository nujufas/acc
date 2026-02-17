#!/bin/bash
# Test what port esmini actually sends OSI data to

cd /home/nuju/repo/acc/analysis/3

# Start listener in background - try both common ports
python3 -c "
import socket
import select
sockets = []
for port in [48190, 48198]:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(('', port))
    sockets.append((s, port))
    print(f'Listening on port {port}...')

timeout = 6
while timeout > 0:
    readable, _, _ = select.select([s[0] for s in sockets], [], [], 1)
    if readable:
        for s in sockets:
            if s[0] in readable:
                data, addr = s[0].recvfrom(65535)
                print(f'✓ Received {len(data)} bytes from {addr} on port {s[1]}')
                exit(0)
    timeout -= 1
print('✗ No data received on any port')
" &
LISTENER_PID=$!

sleep 1

# Start esmini with --osi_file to enable OSI output
../../esmini/bin/esmini --headless --osc xosc/acc-test-ipc.xosc --osi_receiver_ip 127.0.0.1 --osi_file /tmp/osi_test.osi > /dev/null 2>&1 &
ESMINI_PID=$!

# Wait for listener
sleep 4

# Cleanup
kill $ESMINI_PID 2>/dev/null
kill $LISTENER_PID 2>/dev/null
wait

echo "Test complete"
