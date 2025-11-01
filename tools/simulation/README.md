# 🚁 3D Drone Orientation Visualizer

Real-time 3D visualization of your quadcopter's orientation reading data directly from the Teensy flight controller.

## Features

- **3D Drone Model**: Live quadcopter visualization with proper orientation
- **Real-time Graphs**: Roll, Pitch, and Yaw plotted over time
- **Status Display**: Armed state, AHRS status, RC inputs
- **Color-coded Motors**: FL (Red), FR (Green), RL (Blue), RR (Yellow)
- **Orientation Axes**: X (Roll-Red), Y (Pitch-Green), Z (Yaw-Blue)

## Installation

### 1. Install Python Dependencies

```bash
cd tools/simulation
pip install -r requirements.txt
```

Or install manually:
```bash
pip install numpy matplotlib pyserial
```

### 2. Connect Hardware

- Teensy 4.1 connected via USB (COM15)
- Arduino Nano 33 BLE providing AHRS data
- Flight controller running and outputting serial data

## Usage

### Basic Usage (Default COM15):

```bash
python drone_visualizer.py
```

### Custom Serial Port:

```bash
python drone_visualizer.py COM3      # Windows
python drone_visualizer.py /dev/ttyACM0  # Linux
```

### What You'll See:

```
╔═════════════════════════════════════════════════════╗
║  WINDOW LAYOUT                                      ║
╠═════════════════════════════════════════════════════╣
║                                                     ║
║  ┌─────────────────┐  ┌──────────┐  ┌──────────┐  ║
║  │                 │  │  Roll    │  │  Pitch   │  ║
║  │   3D Drone      │  │  Graph   │  │  Graph   │  ║
║  │   Orientation   │  └──────────┘  └──────────┘  ║
║  │                 │                               ║
║  │                 │  ┌──────────┐  ┌──────────┐  ║
║  │                 │  │  Yaw     │  │  Status  │  ║
║  └─────────────────┘  │  Graph   │  │  Display │  ║
║                       └──────────┘  └──────────┘  ║
╚═════════════════════════════════════════════════════╝
```

## Controls

- **Close Window**: Stop visualization
- **Window Resize**: Drag to resize
- **3D View**: Matplotlib 3D controls (rotate, zoom)

## Data Format

The visualizer reads Teensy serial output:

```
Status: ARM | MODE | AHRS | THR/YAW | R/P/Y | RAW_RC | MOTORS
---------------------------------------------------------------
ARM | MAN | AHRS:OK | T:25% Y:0.50 | R:-2.3 P:1.5 Y:45.2 | ...
```

### Parsed Values:
- **Roll/Pitch/Yaw**: From `R:X.X P:X.X Y:X.X` columns
- **Armed Status**: `ARM` or `DIS`
- **AHRS Status**: `AHRS:OK` or `AHRS:NO`
- **Throttle**: From `T:XX%`

## Visualization Details

### 3D Drone Model:
- **Body**: Gray box at center
- **Arms**: Black lines to motors
- **Motors**: Colored spheres
  - FL (Front-Left): Red
  - FR (Front-Right): Green
  - RL (Rear-Left): Blue
  - RR (Rear-Right): Yellow

### Orientation Axes:
- **X-axis (Roll)**: Red arrow
- **Y-axis (Pitch)**: Green arrow
- **Z-axis (Yaw)**: Blue arrow

### Graphs:
- **Roll**: Red line, ±180° range
- **Pitch**: Green line, ±180° range
- **Yaw**: Blue line, ±180° range
- **History**: Last 200 samples (~20 seconds @ 10Hz)

### Status Display:
```
╔══════════════════════════════════╗
║      FLIGHT STATUS               ║
╠══════════════════════════════════╣
║ AHRS:    ✓ OK                    ║
║ Armed:   ✗ NO                    ║
╠══════════════════════════════════╣
║      RC INPUTS                   ║
╠══════════════════════════════════╣
║ Roll:    +0.15                   ║
║ Pitch:   -0.22                   ║
║ Yaw:     +0.00                   ║
║ Throttle:  25.0%                 ║
╚══════════════════════════════════╝
```

## Troubleshooting

### "Serial connection error"
- Check COM port number: `python drone_visualizer.py COM3`
- Close other serial monitors (Arduino IDE, PlatformIO)
- Check USB connection

### "No data displayed"
- Verify Teensy is outputting serial data
- Check baud rate matches (115200)
- Look for status messages in serial output

### "Drone orientation not updating"
- Verify AHRS is connected (Arduino Nano)
- Check "AHRS:OK" in serial output
- Ensure I2C communication is working

### "Graphs are empty"
- Wait a few seconds for data to accumulate
- Check if Roll/Pitch/Yaw values are being parsed
- Verify serial format matches expected pattern

## Performance

- **Update Rate**: ~20 FPS (50ms interval)
- **Serial Read**: 115200 baud
- **Graph History**: 200 samples
- **CPU Usage**: Low (single-threaded)

## Tips

1. **Bench Testing**: Great for PID tuning without props
2. **Tilt Drone**: Watch 3D model respond in real-time
3. **RC Input**: Monitor stick positions on status display
4. **Graph Analysis**: Spot oscillations or drift patterns
5. **Armed Warning**: Background turns red when armed

## Example Use Cases

### PID Tuning:
1. Run visualizer
2. Tilt drone manually
3. Watch how quickly it stabilizes in graphs
4. Adjust PID values on web interface
5. Repeat until smooth response

### Pre-flight Check:
1. Power on drone
2. Run visualizer
3. Check AHRS:OK status
4. Verify orientation is correct (level = 0,0,0)
5. Move sticks, verify RC inputs change

### Debug IMU Issues:
1. Watch 3D orientation
2. If drifting: Magnetometer calibration needed
3. If jittery: Check for vibrations/interference
4. If frozen: I2C communication problem

## Requirements

- Python 3.7+
- numpy
- matplotlib
- pyserial
- Windows/Linux/macOS

## License

Part of the Fusion Flight Controller project.
