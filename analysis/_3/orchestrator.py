#!/usr/bin/env python3
"""
ACC System Orchestrator
=======================
Coordinates esmini simulator and ACC application, providing:
- Process lifecycle management
- Health monitoring
- Data collection and logging
- Control interface
"""

import sys
import os
import time
import socket
import subprocess
import signal
import json
import csv
from datetime import datetime
from threading import Thread, Event
from pathlib import Path

# Add esmini scripts to path for OSI
sys.path.insert(0, '../../esmini/scripts')

try:
    from osi3.osi_groundtruth_pb2 import GroundTruth
    OSI_AVAILABLE = True
except ImportError:
    OSI_AVAILABLE = False
    print("Warning: OSI not available, monitoring will be limited")


class ProcessManager:
    """Manages subprocess lifecycle"""
    
    def __init__(self, name, command, cwd=None):
        self.name = name
        self.command = command
        self.cwd = cwd or os.getcwd()
        self.process = None
        self.start_time = None
        
    def start(self):
        """Start the process"""
        if self.process is not None:
            print(f"[{self.name}] Already running (PID: {self.process.pid})")
            return False
            
        try:
            print(f"[{self.name}] Starting: {' '.join(self.command)}")
            self.process = subprocess.Popen(
                self.command,
                cwd=self.cwd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                bufsize=1,
                universal_newlines=True
            )
            self.start_time = time.time()
            print(f"[{self.name}] Started with PID: {self.process.pid}")
            return True
        except Exception as e:
            print(f"[{self.name}] Failed to start: {e}")
            return False
    
    def stop(self):
        """Stop the process gracefully"""
        if self.process is None:
            return
            
        print(f"[{self.name}] Stopping (PID: {self.process.pid})...")
        try:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                print(f"[{self.name}] Force killing...")
                self.process.kill()
                self.process.wait()
        except Exception as e:
            print(f"[{self.name}] Error stopping: {e}")
        finally:
            self.process = None
            self.start_time = None
            
    def is_running(self):
        """Check if process is still running"""
        if self.process is None:
            return False
        return self.process.poll() is None
    
    def get_output(self, lines=10):
        """Get recent output lines"""
        if self.process is None or self.process.stdout is None:
            return []
        
        output = []
        try:
            for _ in range(lines):
                line = self.process.stdout.readline()
                if line:
                    output.append(line.strip())
                else:
                    break
        except:
            pass
        return output
    
    def uptime(self):
        """Get process uptime in seconds"""
        if self.start_time is None:
            return 0
        return time.time() - self.start_time


class DataMonitor:
    """Monitors OSI data from esmini"""
    
    def __init__(self, port=48190):
        self.port = port
        self.socket = None
        self.running = False
        self.thread = None
        self.latest_data = {}
        self.stats = {
            'packets_received': 0,
            'packets_lost': 0,
            'last_timestamp': 0
        }
        
    def start(self):
        """Start monitoring thread"""
        if self.running:
            return
            
        if not OSI_AVAILABLE:
            print("[Monitor] OSI not available, skipping data monitoring")
            return
            
        try:
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.socket.bind(('', self.port))
            self.socket.settimeout(1.0)
            print(f"[Monitor] Listening on UDP port {self.port}")
            
            self.running = True
            self.thread = Thread(target=self._monitor_loop, daemon=True)
            self.thread.start()
        except Exception as e:
            print(f"[Monitor] Failed to start: {e}")
    
    def stop(self):
        """Stop monitoring thread"""
        self.running = False
        if self.thread:
            self.thread.join(timeout=2)
        if self.socket:
            self.socket.close()
            self.socket = None
    
    def _monitor_loop(self):
        """Background monitoring loop"""
        while self.running:
            try:
                data, _ = self.socket.recvfrom(65535)
                self._process_osi_data(data)
            except socket.timeout:
                continue
            except Exception as e:
                if self.running:
                    print(f"[Monitor] Error: {e}")
    
    def _process_osi_data(self, data):
        """Parse and store OSI data"""
        try:
            gt = GroundTruth()
            gt.ParseFromString(data)
            
            timestamp = gt.timestamp.seconds + gt.timestamp.nanos / 1e9
            
            # Check for packet loss
            if self.stats['last_timestamp'] > 0:
                expected_dt = 0.02  # 50 Hz
                actual_dt = timestamp - self.stats['last_timestamp']
                if actual_dt > expected_dt * 1.5:
                    self.stats['packets_lost'] += 1
            
            self.stats['packets_received'] += 1
            self.stats['last_timestamp'] = timestamp
            
            # Extract vehicle states
            self.latest_data = {
                'timestamp': timestamp,
                'vehicles': []
            }
            
            for mv in gt.moving_object:
                if mv.id in [0, 1]:  # Ego and target
                    vehicle = {
                        'id': mv.id,
                        'x': mv.base.position.x,
                        'y': mv.base.position.y,
                        'speed': (mv.base.velocity.x**2 + mv.base.velocity.y**2)**0.5,
                        'heading': mv.base.orientation.yaw,
                        'lane_id': mv.assigned_lane_id[0].value if mv.assigned_lane_id else -1
                    }
                    self.latest_data['vehicles'].append(vehicle)
                    
        except Exception as e:
            pass  # Silent fail to avoid spam
    
    def get_latest_data(self):
        """Get latest parsed OSI data"""
        return self.latest_data.copy() if self.latest_data else None
    
    def get_stats(self):
        """Get monitoring statistics"""
        return self.stats.copy()


class DataLogger:
    """Logs simulation data to CSV"""
    
    def __init__(self, output_dir='logs'):
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(exist_ok=True)
        self.csv_file = None
        self.csv_writer = None
        self.start_time = None
        
    def start(self):
        """Start logging to timestamped file"""
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        filename = self.output_dir / f'acc_test_{timestamp}.csv'
        
        self.csv_file = open(filename, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            'sim_time', 'ego_x', 'ego_y', 'ego_speed', 'ego_heading', 'ego_lane',
            'target_x', 'target_y', 'target_speed', 'target_heading', 'target_lane',
            'distance', 'relative_speed'
        ])
        self.start_time = time.time()
        print(f"[Logger] Writing to: {filename}")
    
    def log_data(self, data):
        """Log data point to CSV"""
        if self.csv_writer is None or not data:
            return
            
        vehicles = {v['id']: v for v in data.get('vehicles', [])}
        ego = vehicles.get(0, {})
        target = vehicles.get(1, {})
        
        # Calculate derived values
        distance = -1
        rel_speed = 0
        if ego and target:
            dx = target.get('x', 0) - ego.get('x', 0)
            dy = target.get('y', 0) - ego.get('y', 0)
            distance = (dx**2 + dy**2)**0.5
            rel_speed = target.get('speed', 0) - ego.get('speed', 0)
        
        self.csv_writer.writerow([
            data.get('timestamp', 0),
            ego.get('x', 0), ego.get('y', 0), ego.get('speed', 0),
            ego.get('heading', 0), ego.get('lane_id', -1),
            target.get('x', 0), target.get('y', 0), target.get('speed', 0),
            target.get('heading', 0), target.get('lane_id', -1),
            distance, rel_speed
        ])
    
    def stop(self):
        """Close log file"""
        if self.csv_file:
            self.csv_file.close()
            self.csv_file = None
            self.csv_writer = None
            print("[Logger] Log file closed")


class Orchestrator:
    """Main orchestration controller"""
    
    def __init__(self):
        self.acc_manager = ProcessManager(
            "ACC",
            ["python3", "acc_application.py"],
            cwd=os.getcwd()
        )
        
        self.esmini_manager = ProcessManager(
            "esmini",
            [
                "../../esmini/bin/esmini",
                "--window", "60", "60", "800", "400",
                "--osc", "xosc/acc-test-ipc.xosc",
                "--osi_receiver_ip", "127.0.0.1",
                "--osi_file"
            ],
            cwd=os.getcwd()
        )
        
        # Note: DataMonitor disabled because ACC application binds to OSI port
        # self.monitor = DataMonitor(port=48190)
        self.monitor = None
        self.logger = DataLogger()
        self.running = False
        
    def start(self):
        """Start all components in correct order"""
        print("="*60)
        print("ACC System Orchestrator Starting")
        print("="*60)
        
        # Start monitoring first (if enabled)
        if self.monitor:
            self.monitor.start()
            time.sleep(0.5)
        
        # Start ACC application
        if not self.acc_manager.start():
            print("Failed to start ACC application")
            return False
        time.sleep(2)  # Wait for ACC to initialize
        
        # Start esmini
        if not self.esmini_manager.start():
            print("Failed to start esmini")
            self.acc_manager.stop()
            return False
        time.sleep(1)
        
        # Start logging
        self.logger.start()
        
        self.running = True
        print("="*60)
        print("All components started successfully")
        print("="*60)
        return True
    
    def stop(self):
        """Stop all components gracefully"""
        print("\n" + "="*60)
        print("Stopping ACC System")
        print("="*60)
        
        self.running = False
        
        # Stop in reverse order
        self.logger.stop()
        self.esmini_manager.stop()
        self.acc_manager.stop()
        if self.monitor:
            self.monitor.stop()
        
        print("All components stopped")
    
    def status(self):
        """Get status of all components"""
        status_dict = {
            'acc': {
                'running': self.acc_manager.is_running(),
                'uptime': self.acc_manager.uptime(),
                'pid': self.acc_manager.process.pid if self.acc_manager.process else None
            },
            'esmini': {
                'running': self.esmini_manager.is_running(),
                'uptime': self.esmini_manager.uptime(),
                'pid': self.esmini_manager.process.pid if self.esmini_manager.process else None
            }
        }
        if self.monitor:
            status_dict['monitor'] = self.monitor.get_stats()
            status_dict['latest_data'] = self.monitor.get_latest_data()
        return status_dict
    
    def monitor_loop(self, duration=None):
        """Run monitoring loop, optionally for specified duration"""
        print("\nMonitoring (Ctrl+C to stop)...")
        print("-"*60)
        
        start_time = time.time()
        last_log_time = start_time
        
        try:
            while self.running:
                current_time = time.time()
                
                # Check if processes are still running
                if not self.acc_manager.is_running():
                    print("[Alert] ACC application stopped unexpectedly")
                    break
                if not self.esmini_manager.is_running():
                    print("[Alert] esmini stopped unexpectedly")
                    break
                
                # Log data every cycle (only if monitor is active)
                if self.monitor:
                    data = self.monitor.get_latest_data()
                    if data:
                        self.logger.log_data(data)
                    
                    # Print status every 2 seconds
                    if current_time - last_log_time >= 2.0:
                        self._print_status(data)
                        last_log_time = current_time
                
                # Check duration limit
                if duration and (current_time - start_time) >= duration:
                    print(f"\nTest duration ({duration}s) completed")
                    break
                
                time.sleep(0.1)
                
        except KeyboardInterrupt:
            print("\n\nInterrupted by user")
    
    def _print_status(self, data):
        """Print current system status"""
        if not data or 'vehicles' not in data:
            return
            
        vehicles = {v['id']: v for v in data['vehicles']}
        ego = vehicles.get(0)
        target = vehicles.get(1)
        
        if ego and target:
            dx = target['x'] - ego['x']
            dy = target['y'] - ego['y']
            distance = (dx**2 + dy**2)**0.5
            
            print(f"t={data['timestamp']:6.2f}s  "
                  f"Ego: {ego['speed']*3.6:5.1f} km/h (lane {ego['lane_id']})  "
                  f"Target: {target['speed']*3.6:5.1f} km/h (lane {target['lane_id']})  "
                  f"Dist: {distance:5.1f}m")
        
        # Monitor disabled - stats not available
        # stats = self.monitor.get_stats()
        # if stats['packets_received'] % 50 == 0:  # Every 50 packets
        #     loss_rate = 0
        #     if stats['packets_received'] > 0:
        #         loss_rate = stats['packets_lost'] / stats['packets_received'] * 100
        #     print(f"  [Stats] Packets: {stats['packets_received']}, "
        #           f"Lost: {stats['packets_lost']} ({loss_rate:.1f}%)")


def main():
    """Main entry point"""
    import argparse
    
    parser = argparse.ArgumentParser(description='ACC System Orchestrator')
    parser.add_argument('--duration', type=int, help='Test duration in seconds')
    parser.add_argument('--no-logging', action='store_true', help='Disable data logging')
    args = parser.parse_args()
    
    orchestrator = Orchestrator()
    
    # Disable logging if requested
    if args.no_logging:
        orchestrator.logger = None
    
    # Start system
    if not orchestrator.start():
        return 1
    
    try:
        # Monitor
        orchestrator.monitor_loop(duration=args.duration)
    finally:
        # Cleanup
        orchestrator.stop()
    
    # Print final stats
    print("\n" + "="*60)
    print("Final Statistics")
    print("="*60)
    status = orchestrator.status()
    print(f"ACC uptime: {status['acc']['uptime']:.1f}s")
    print(f"esmini uptime: {status['esmini']['uptime']:.1f}s")
    # Monitor disabled to avoid port conflict with ACC application
    # print(f"Packets received: {status['monitor']['packets_received']}")
    # print(f"Packets lost: {status['monitor']['packets_lost']}")
    
    return 0


if __name__ == '__main__':
    sys.exit(main())
