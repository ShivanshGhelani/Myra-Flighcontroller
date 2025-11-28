#!/usr/bin/env python3
"""
Motor PWM Control GUI
Interactive control for all 4 motors with real-time PWM adjustment
"""

import tkinter as tk
from tkinter import ttk
import serial
import serial.tools.list_ports
import threading
import time

class MotorControlGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("Motor PWM Control - Fusion Flight Controller")
        self.root.geometry("900x700")
        self.root.configure(bg='#2b2b2b')
        
        self.serial_port = None
        self.is_connected = False
        
        # Motor PWM values
        self.pwm_values = {
            'FL': tk.IntVar(value=1000),
            'FR': tk.IntVar(value=1000),
            'RL': tk.IntVar(value=1000),
            'RR': tk.IntVar(value=1000)
        }
        
        self.create_widgets()
        
    def create_widgets(self):
        # Title
        title = tk.Label(self.root, text="🚁 MOTOR PWM CONTROL", 
                        font=('Arial', 24, 'bold'), 
                        bg='#2b2b2b', fg='#00ff00')
        title.pack(pady=20)
        
        # Connection Frame
        conn_frame = tk.Frame(self.root, bg='#2b2b2b')
        conn_frame.pack(pady=10)
        
        tk.Label(conn_frame, text="COM Port:", 
                font=('Arial', 12), bg='#2b2b2b', fg='white').pack(side=tk.LEFT, padx=5)
        
        self.port_combo = ttk.Combobox(conn_frame, width=15, font=('Arial', 11))
        self.port_combo.pack(side=tk.LEFT, padx=5)
        self.refresh_ports()
        
        self.connect_btn = tk.Button(conn_frame, text="Connect", 
                                     command=self.toggle_connection,
                                     font=('Arial', 11, 'bold'),
                                     bg='#00aa00', fg='white',
                                     width=10)
        self.connect_btn.pack(side=tk.LEFT, padx=5)
        
        refresh_btn = tk.Button(conn_frame, text="🔄", 
                               command=self.refresh_ports,
                               font=('Arial', 11),
                               bg='#444444', fg='white',
                               width=3)
        refresh_btn.pack(side=tk.LEFT, padx=5)
        
        # Status
        self.status_label = tk.Label(self.root, text="❌ Not Connected", 
                                     font=('Arial', 12, 'bold'),
                                     bg='#2b2b2b', fg='#ff3333')
        self.status_label.pack(pady=5)
        
        # Main Control Frame
        control_frame = tk.Frame(self.root, bg='#2b2b2b')
        control_frame.pack(pady=20, fill=tk.BOTH, expand=True, padx=20)
        
        # Create 4 motor controls in 2x2 grid
        motors = [('FL', 0, 0), ('FR', 0, 1), ('RL', 1, 0), ('RR', 1, 1)]
        
        for motor, row, col in motors:
            self.create_motor_control(control_frame, motor, row, col)
        
        # Quick Action Buttons
        action_frame = tk.Frame(self.root, bg='#2b2b2b')
        action_frame.pack(pady=20)
        
        tk.Button(action_frame, text="ALL → 1000μs\n(ARM)", 
                 command=lambda: self.set_all_motors(1000),
                 font=('Arial', 11, 'bold'),
                 bg='#0066cc', fg='white',
                 width=15, height=2).grid(row=0, column=0, padx=10)
        
        tk.Button(action_frame, text="ALL → 1050μs", 
                 command=lambda: self.set_all_motors(1050),
                 font=('Arial', 11, 'bold'),
                 bg='#0088cc', fg='white',
                 width=15, height=2).grid(row=0, column=1, padx=10)
        
        tk.Button(action_frame, text="ALL → 1100μs", 
                 command=lambda: self.set_all_motors(1100),
                 font=('Arial', 11, 'bold'),
                 bg='#00aacc', fg='white',
                 width=15, height=2).grid(row=0, column=2, padx=10)
        
        tk.Button(action_frame, text="ALL → 1150μs", 
                 command=lambda: self.set_all_motors(1150),
                 font=('Arial', 11, 'bold'),
                 bg='#00cccc', fg='white',
                 width=15, height=2).grid(row=0, column=3, padx=10)
        
        tk.Button(action_frame, text="🛑 STOP ALL\n(1000μs)", 
                 command=self.emergency_stop,
                 font=('Arial', 12, 'bold'),
                 bg='#cc0000', fg='white',
                 width=20, height=2).grid(row=1, column=0, columnspan=4, pady=10)
        
        # Auto Test Button
        tk.Button(action_frame, text="🔍 AUTO FIND START THRESHOLD", 
                 command=self.auto_test,
                 font=('Arial', 11, 'bold'),
                 bg='#ff8800', fg='white',
                 width=40, height=2).grid(row=2, column=0, columnspan=4, pady=10)
        
    def create_motor_control(self, parent, motor_name, row, col):
        frame = tk.LabelFrame(parent, text=f"  {motor_name} Motor  ", 
                             font=('Arial', 14, 'bold'),
                             bg='#3a3a3a', fg='#00ff00',
                             relief=tk.RAISED, borderwidth=3)
        frame.grid(row=row, column=col, padx=15, pady=15, sticky='nsew')
        parent.grid_rowconfigure(row, weight=1)
        parent.grid_columnconfigure(col, weight=1)
        
        # PWM Value Display
        value_label = tk.Label(frame, textvariable=self.pwm_values[motor_name],
                              font=('Arial', 36, 'bold'),
                              bg='#3a3a3a', fg='#00ffff')
        value_label.pack(pady=10)
        
        tk.Label(frame, text="μs", font=('Arial', 14), 
                bg='#3a3a3a', fg='#aaaaaa').pack()
        
        # Slider
        slider = tk.Scale(frame, from_=1000, to=2000,
                         orient=tk.HORIZONTAL,
                         variable=self.pwm_values[motor_name],
                         command=lambda v, m=motor_name: self.on_slider_change(m, v),
                         font=('Arial', 10),
                         bg='#4a4a4a', fg='white',
                         highlightbackground='#3a3a3a',
                         troughcolor='#666666',
                         activebackground='#00aaff',
                         length=250)
        slider.pack(pady=10, padx=10)
        
        # Quick buttons
        btn_frame = tk.Frame(frame, bg='#3a3a3a')
        btn_frame.pack(pady=5)
        
        for delta, text in [(-50, '-50'), (-10, '-10'), (-1, '-1'), 
                           (+1, '+1'), (+10, '+10'), (+50, '+50')]:
            tk.Button(btn_frame, text=text,
                     command=lambda m=motor_name, d=delta: self.adjust_motor(m, d),
                     font=('Arial', 9),
                     bg='#555555', fg='white',
                     width=4).pack(side=tk.LEFT, padx=2)
        
        # Individual stop button
        tk.Button(frame, text="STOP",
                 command=lambda m=motor_name: self.set_motor(m, 1000),
                 font=('Arial', 10, 'bold'),
                 bg='#aa0000', fg='white',
                 width=10).pack(pady=5)
    
    def refresh_ports(self):
        ports = [port.device for port in serial.tools.list_ports.comports()]
        self.port_combo['values'] = ports
        if ports:
            self.port_combo.current(0)
    
    def toggle_connection(self):
        if self.is_connected:
            self.disconnect()
        else:
            self.connect()
    
    def connect(self):
        port = self.port_combo.get()
        if not port:
            self.status_label.config(text="❌ No port selected", fg='#ff3333')
            return
        
        try:
            self.serial_port = serial.Serial(port, 115200, timeout=0.1)
            time.sleep(2)  # Wait for Arduino reset
            self.is_connected = True
            self.status_label.config(text=f"✅ Connected to {port}", fg='#00ff00')
            self.connect_btn.config(text="Disconnect", bg='#aa0000')
            
            # Start reading thread
            self.read_thread = threading.Thread(target=self.read_serial, daemon=True)
            self.read_thread.start()
            
        except Exception as e:
            self.status_label.config(text=f"❌ Error: {str(e)}", fg='#ff3333')
    
    def disconnect(self):
        if self.serial_port:
            self.serial_port.close()
            self.serial_port = None
        self.is_connected = False
        self.status_label.config(text="❌ Disconnected", fg='#ff3333')
        self.connect_btn.config(text="Connect", bg='#00aa00')
    
    def read_serial(self):
        """Read serial output in background"""
        while self.is_connected and self.serial_port:
            try:
                if self.serial_port.in_waiting:
                    line = self.serial_port.readline().decode('utf-8', errors='ignore').strip()
                    if line:
                        print(f"[Teensy] {line}")
            except:
                pass
            time.sleep(0.01)
    
    def send_command(self, cmd):
        if self.is_connected and self.serial_port:
            try:
                self.serial_port.write(f"{cmd}\n".encode())
                print(f"[Sent] {cmd}")
            except Exception as e:
                print(f"Error sending: {e}")
    
    def on_slider_change(self, motor, value):
        self.set_motor(motor, int(float(value)))
    
    def set_motor(self, motor, value):
        value = max(1000, min(2000, value))
        self.pwm_values[motor].set(value)
        self.send_command(f"{motor.lower()} {value}")
    
    def adjust_motor(self, motor, delta):
        current = self.pwm_values[motor].get()
        new_value = max(1000, min(2000, current + delta))
        self.set_motor(motor, new_value)
    
    def set_all_motors(self, value):
        for motor in ['FL', 'FR', 'RL', 'RR']:
            self.set_motor(motor, value)
    
    def emergency_stop(self):
        self.set_all_motors(1000)
        self.status_label.config(text="🛑 EMERGENCY STOP - All motors at 1000μs", fg='#ffaa00')
        self.root.after(2000, lambda: self.status_label.config(
            text=f"✅ Connected to {self.port_combo.get()}", fg='#00ff00'))
    
    def auto_test(self):
        if not self.is_connected:
            self.status_label.config(text="❌ Connect first!", fg='#ff3333')
            return
        
        self.send_command("test")
        self.status_label.config(text="🔍 Running auto test...", fg='#ffaa00')

def main():
    root = tk.Tk()
    app = MotorControlGUI(root)
    root.mainloop()

if __name__ == "__main__":
    main()
