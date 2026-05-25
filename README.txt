# Zenon Robot 🤖

Differential drive robot that follows predefined trajectories using 
kinematic control. Operated wirelessly via Bluetooth with a real-time 
monitoring interface.

## Repository Structure

## What it does
Zenon is an autonomous mobile robot built on an ESP32 that follows 
different trajectories in real time while a PC interface monitors 
its position live:

- 📐 **Point to Point** – moves to a specific coordinate
- ⭕ **Circle** – follows a circular path
- ∞ **Infinity** – draws a figure-eight
- 🌸 **Four-petal rose** – draws a four-leaf pattern
- ❤️ **Heart** – traces a heart shape
- 〰️ **Splines** – follows smooth custom paths (square or sine wave)

## How it works
The robot estimates its position using **odometry** (wheel encoders).
A **kinematic controller** continuously corrects the trajectory to 
minimize the error between the real and desired path. Commands and 
real-time data are exchanged wirelessly via **Bluetooth**.

The PC interface displays the live trajectory and generates an 
error analysis report (RMS error, X/Y average error) automatically 
saved to your Downloads folder when the mission ends.

## Hardware
- ESP32 microcontroller
- 2 DC motors with encoders (1965 pulses/rev)
- Differential drive chassis
- Wheel radius: 3.25 cm | Wheel base: 23 cm

## Requirements

### ESP32
- Arduino IDE with ESP32 board support
- `BluetoothSerial` library (included with ESP32 core)

### PC Interface
```bash
pip install pyserial matplotlib
```
Python 3.8 or higher recommended.

## Usage

### 1. Flash the ESP32
Upload `zenon_esp32.ino` to your ESP32 board via Arduino IDE.

### 2. Pair via Bluetooth
Search for `Zenon_Robot` on your PC and pair it. Note the COM port 
assigned (e.g. `COM5` on Windows, `/dev/rfcomm0` on Linux).

### 3. Run the interface
```bash
python zenon_interface.py
```

### 4. Connect and send a mission
- Enter your COM port
- Click **CONNECT**
- Select a trajectory and set parameters
- Click **EXECUTE**

## Command format
The interface sends commands automatically in this format:

Example: `3,0.66,0.3,60` → Infinity, amplitude 0.66m, ω=0.3 rad/s, 60s

## Output
At the end of each mission a report is automatically saved:

![Report example](docs/report_example.png)

- RMS trajectory error (m)
- Average X and Y error (m)
- X position vs time plot
- Y position vs time plot