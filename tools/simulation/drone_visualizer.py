"""
3D Drone Orientation Visualizer
Reads real-time data from Teensy serial output and displays drone orientation
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d import Axes3D
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import serial
import re
from collections import deque

class DroneVisualizer:
    def __init__(self, port='COM15', baudrate=115200):
        """Initialize the drone visualizer"""
        self.port = port
        self.baudrate = baudrate
        self.serial_conn = None
        
        # Drone orientation (Euler angles in degrees)
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        
        # History for plotting
        self.history_length = 200
        self.roll_history = deque(maxlen=self.history_length)
        self.pitch_history = deque(maxlen=self.history_length)
        self.yaw_history = deque(maxlen=self.history_length)
        self.time_history = deque(maxlen=self.history_length)
        self.time_counter = 0
        
        # RC inputs
        self.throttle = 0.0
        self.rc_roll = 0.0
        self.rc_pitch = 0.0
        self.rc_yaw = 0.0
        
        # Status
        self.armed = False
        self.ahrs_ok = False
        self.rc_ok = False
        
        # Setup matplotlib
        self.setup_plots()
        
    def setup_plots(self):
        """Setup the matplotlib figure with 3D drone and graphs"""
        self.fig = plt.figure(figsize=(16, 9))
        self.fig.canvas.manager.set_window_title('Drone Flight Visualizer')
        
        # 3D drone visualization (larger, top-left)
        self.ax_3d = self.fig.add_subplot(2, 3, (1, 4), projection='3d')
        self.ax_3d.set_xlim([-2, 2])
        self.ax_3d.set_ylim([-2, 2])
        self.ax_3d.set_zlim([-2, 2])
        self.ax_3d.set_xlabel('X (Roll)')
        self.ax_3d.set_ylabel('Y (Pitch)')
        self.ax_3d.set_zlabel('Z (Yaw)')
        self.ax_3d.set_title('Drone 3D Orientation', fontsize=14, fontweight='bold')
        
        # Roll graph
        self.ax_roll = self.fig.add_subplot(2, 3, 2)
        self.ax_roll.set_title('Roll (°)', fontsize=10)
        self.ax_roll.set_ylim([-180, 180])
        self.ax_roll.grid(True, alpha=0.3)
        self.line_roll, = self.ax_roll.plot([], [], 'r-', linewidth=2, label='Roll')
        self.ax_roll.axhline(y=0, color='k', linestyle='--', alpha=0.3)
        self.ax_roll.legend(loc='upper right')
        
        # Pitch graph
        self.ax_pitch = self.fig.add_subplot(2, 3, 3)
        self.ax_pitch.set_title('Pitch (°)', fontsize=10)
        self.ax_pitch.set_ylim([-180, 180])
        self.ax_pitch.grid(True, alpha=0.3)
        self.line_pitch, = self.ax_pitch.plot([], [], 'g-', linewidth=2, label='Pitch')
        self.ax_pitch.axhline(y=0, color='k', linestyle='--', alpha=0.3)
        self.ax_pitch.legend(loc='upper right')
        
        # Yaw graph
        self.ax_yaw = self.fig.add_subplot(2, 3, 5)
        self.ax_yaw.set_title('Yaw (°)', fontsize=10)
        self.ax_yaw.set_ylim([-180, 180])
        self.ax_yaw.grid(True, alpha=0.3)
        self.line_yaw, = self.ax_yaw.plot([], [], 'b-', linewidth=2, label='Yaw')
        self.ax_yaw.axhline(y=0, color='k', linestyle='--', alpha=0.3)
        self.ax_yaw.legend(loc='upper right')
        
        # Status display
        self.ax_status = self.fig.add_subplot(2, 3, 6)
        self.ax_status.axis('off')
        self.status_text = self.ax_status.text(0.5, 0.5, '', 
                                               ha='center', va='center',
                                               fontsize=12, family='monospace')
        
        plt.tight_layout()
        
    def rotation_matrix(self, roll, pitch, yaw):
        """Create rotation matrix from Euler angles (degrees)"""
        # Convert to radians
        r = np.radians(roll)
        p = np.radians(pitch)
        y = np.radians(yaw)
        
        # Roll (X-axis rotation)
        Rx = np.array([
            [1, 0, 0],
            [0, np.cos(r), -np.sin(r)],
            [0, np.sin(r), np.cos(r)]
        ])
        
        # Pitch (Y-axis rotation)
        Ry = np.array([
            [np.cos(p), 0, np.sin(p)],
            [0, 1, 0],
            [-np.sin(p), 0, np.cos(p)]
        ])
        
        # Yaw (Z-axis rotation)
        Rz = np.array([
            [np.cos(y), -np.sin(y), 0],
            [np.sin(y), np.cos(y), 0],
            [0, 0, 1]
        ])
        
        # Combined rotation: Rz * Ry * Rx
        return Rz @ Ry @ Rx
    
    def create_drone_geometry(self):
        """Create quadcopter drone geometry"""
        # Drone dimensions
        arm_length = 1.0
        motor_radius = 0.15
        body_size = 0.3
        
        # Define drone parts
        vertices = []
        
        # Body (center square)
        body = np.array([
            [-body_size, -body_size, 0],
            [body_size, -body_size, 0],
            [body_size, body_size, 0],
            [-body_size, body_size, 0],
            [-body_size, -body_size, 0.1],
            [body_size, -body_size, 0.1],
            [body_size, body_size, 0.1],
            [-body_size, body_size, 0.1]
        ])
        
        # Arms (4 arms to motors)
        arms = []
        motor_positions = [
            (arm_length, arm_length),   # Front-right
            (-arm_length, arm_length),  # Front-left
            (-arm_length, -arm_length), # Rear-left
            (arm_length, -arm_length)   # Rear-right
        ]
        
        return body, motor_positions, arm_length, motor_radius
    
    def draw_drone(self):
        """Draw the drone in 3D - OPTIMIZED for speed"""
        self.ax_3d.clear()
        self.ax_3d.set_xlim([-2, 2])
        self.ax_3d.set_ylim([-2, 2])
        self.ax_3d.set_zlim([-2, 2])
        self.ax_3d.set_xlabel('X')
        self.ax_3d.set_ylabel('Y')
        self.ax_3d.set_zlabel('Z')
        
        # Get rotation matrix
        R = self.rotation_matrix(self.roll, self.pitch, self.yaw)
        
        # Simplified drone - just arms and motors (much faster!)
        colors = ['red', 'green', 'blue', 'yellow']
        labels = ['FL', 'FR', 'RL', 'RR']
        arm_length = 1.0
        
        motor_positions = [
            (arm_length, arm_length),   # Front-right
            (-arm_length, arm_length),  # Front-left
            (-arm_length, -arm_length), # Rear-left
            (arm_length, -arm_length)   # Rear-right
        ]
        
        # Draw arms (just lines - fast!)
        for mx, my in motor_positions:
            arm_start = np.array([0, 0, 0])
            arm_end = np.array([mx, my, 0])
            
            rotated_start = R @ arm_start
            rotated_end = R @ arm_end
            
            self.ax_3d.plot([rotated_start[0], rotated_end[0]],
                           [rotated_start[1], rotated_end[1]],
                           [rotated_start[2], rotated_end[2]],
                           'k-', linewidth=5)
        
        # Draw motors (simple circles - much faster than spheres!)
        for i, (mx, my) in enumerate(motor_positions):
            motor_pos = R @ np.array([mx, my, 0])
            self.ax_3d.scatter(motor_pos[0], motor_pos[1], motor_pos[2],
                             color=colors[i], s=500, alpha=0.9, edgecolors='black', linewidths=2)
            
            # Motor labels
            self.ax_3d.text(motor_pos[0], motor_pos[1], motor_pos[2] + 0.3,
                           labels[i], color=colors[i], fontsize=11, fontweight='bold')
        
        # Draw orientation arrows (simplified)
        arrow_length = 1.2
        
        # X-axis (Roll) - Red
        x_axis = R @ np.array([arrow_length, 0, 0])
        self.ax_3d.plot([0, x_axis[0]], [0, x_axis[1]], [0, x_axis[2]],
                       'r-', linewidth=3, alpha=0.8)
        
        # Y-axis (Pitch) - Green  
        y_axis = R @ np.array([0, arrow_length, 0])
        self.ax_3d.plot([0, y_axis[0]], [0, y_axis[1]], [0, y_axis[2]],
                       'g-', linewidth=3, alpha=0.8)
        
        # Z-axis (Yaw) - Blue
        z_axis = R @ np.array([0, 0, arrow_length])
        self.ax_3d.plot([0, z_axis[0]], [0, z_axis[1]], [0, z_axis[2]],
                       'b-', linewidth=3, alpha=0.8)
        
        # Title with orientation values
        title = f'Roll: {self.roll:+6.1f}°  Pitch: {self.pitch:+6.1f}°  Yaw: {self.yaw:+6.1f}°'
        if self.armed:
            title = '⚠️ ARMED ⚠️\n' + title
            self.ax_3d.set_facecolor((1.0, 0.9, 0.9))  # Light red background
        else:
            title = '🛑 DISARMED\n' + title
            self.ax_3d.set_facecolor('white')
            
        self.ax_3d.set_title(title, fontsize=12, fontweight='bold')
        
    def update_graphs(self):
        """Update the orientation graphs"""
        # Update roll graph
        if len(self.time_history) > 1:
            self.line_roll.set_data(list(self.time_history), list(self.roll_history))
            self.ax_roll.set_xlim(self.time_history[0], self.time_history[-1])
            
            self.line_pitch.set_data(list(self.time_history), list(self.pitch_history))
            self.ax_pitch.set_xlim(self.time_history[0], self.time_history[-1])
            
            self.line_yaw.set_data(list(self.time_history), list(self.yaw_history))
            self.ax_yaw.set_xlim(self.time_history[0], self.time_history[-1])
    
    def update_status(self):
        """Update status display"""
        status = f"""
╔══════════════════════════════════╗
║      FLIGHT STATUS               ║
╠══════════════════════════════════╣
║ AHRS:    {'✓ OK' if self.ahrs_ok else '✗ NO'}                    ║
║ Armed:   {'✓ YES' if self.armed else '✗ NO'}                   ║
╠══════════════════════════════════╣
║      RC INPUTS                   ║
╠══════════════════════════════════╣
║ Roll:    {self.rc_roll:+6.2f}                ║
║ Pitch:   {self.rc_pitch:+6.2f}                ║
║ Yaw:     {self.rc_yaw:+6.2f}                ║
║ Throttle: {self.throttle:5.1f}%                ║
╚══════════════════════════════════╝
        """
        self.status_text.set_text(status)
        
        # Color status based on armed state
        if self.armed:
            self.status_text.set_color('red')
        else:
            self.status_text.set_color('black')
    
    def parse_serial_line(self, line):
        """Parse serial data from Teensy"""
        try:
            # Parse orientation: R/P/Y columns
            # Expected format: "... | R:-0.7 P:-1.5 Y:311.3 | ..."
            rpy_match = re.search(r'R:([-\d.]+)\s+P:([-\d.]+)\s+Y:([-\d.]+)', line)
            if rpy_match:
                self.roll = float(rpy_match.group(1))
                self.pitch = float(rpy_match.group(2))
                self.yaw = float(rpy_match.group(3))
            
            # Parse throttle: T:XX%
            throttle_match = re.search(r'T:(\d+)%', line)
            if throttle_match:
                self.throttle = float(throttle_match.group(1))
            
            # Parse armed status
            if 'ARM |' in line:
                self.armed = True
            elif 'DIS |' in line:
                self.armed = False
            
            # Parse AHRS status
            if 'AHRS:OK' in line:
                self.ahrs_ok = True
            elif 'AHRS:NO' in line:
                self.ahrs_ok = False
                
        except Exception as e:
            print(f"Parse error: {e}")
    
    def read_serial(self):
        """Read data from serial port"""
        if self.serial_conn is None:
            try:
                self.serial_conn = serial.Serial(self.port, self.baudrate, timeout=0.1)
                print(f"Connected to {self.port}")
            except Exception as e:
                print(f"Serial connection error: {e}")
                return
        
        try:
            if self.serial_conn.in_waiting:
                line = self.serial_conn.readline().decode('utf-8', errors='ignore').strip()
                if line:
                    self.parse_serial_line(line)
                    
                    # Update history
                    self.roll_history.append(self.roll)
                    self.pitch_history.append(self.pitch)
                    self.yaw_history.append(self.yaw)
                    self.time_history.append(self.time_counter)
                    self.time_counter += 0.1  # Approximate 100ms per update
        except Exception as e:
            print(f"Read error: {e}")
            self.serial_conn = None
    
    def animate(self, frame):
        """Animation callback - OPTIMIZED"""
        # Only read limited serial data per frame
        for _ in range(3):  # Max 3 lines per frame
            self.read_serial()
        
        self.draw_drone()
        
        # Update graphs less frequently for speed
        if frame % 2 == 0:  # Every other frame
            self.update_graphs()
        
        # Update status even less frequently
        if frame % 5 == 0:  # Every 5th frame
            self.update_status()
        
        return []
    
    def run(self):
        """Start the visualization"""
        print("Starting Drone Visualizer...")
        print(f"Connecting to {self.port} @ {self.baudrate} baud")
        print("Close the window to exit.\n")
        
        # Faster refresh: 25ms = 40 FPS (was 50ms = 20 FPS)
        ani = FuncAnimation(self.fig, self.animate, interval=25, blit=False)
        plt.show()
        
        if self.serial_conn:
            self.serial_conn.close()


if __name__ == "__main__":
    import sys
    
    # Parse command line arguments
    port = 'COM15'  # Default
    if len(sys.argv) > 1:
        port = sys.argv[1]
    
    print("""
╔═══════════════════════════════════════════════════════════╗
║          3D DRONE ORIENTATION VISUALIZER                  ║
║                                                           ║
║  Reads real-time data from Teensy flight controller      ║
║  and displays drone orientation in 3D                    ║
╚═══════════════════════════════════════════════════════════╝
    """)
    
    visualizer = DroneVisualizer(port=port)
    visualizer.run()
