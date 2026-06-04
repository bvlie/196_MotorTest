# PillPort

PillPort is an ESP32-S3-based smart pill dispensing prototype designed to help reduce missed, repeated, or incorrect medication doses. The system accepts two pill bottles, dispenses a programmed number of pills from each bottle, confirms each pill drop using a digital IR beam sensor, and locks after the daily dose cycle is complete.

This repository contains the embedded firmware, Wi-Fi web interface, motor-control logic, and pill-drop verification system used for the ECE 196 final project prototype.

## Current Prototype Behavior

1. A caregiver connects to the ESP32-S3 access point and opens the local PillPort webpage.
2. The caregiver selects a dosage of **1 or 2 pills** for Bottle 1 and Bottle 2.
3. The patient presses the physical dispense button.
4. Motor 1 rotates one gear opening at a time until the IR beam confirms the required number of pills.
5. After Bottle 1 completes, the system waits before starting Bottle 2.
6. Motor 2 repeats the same process for its programmed dosage.
7. The system locks after both bottles finish, preventing another dispense cycle until reset.

If a pill does not drop after one motor step, the system waits for the IR confirmation window and then retries another one-third rotation.

## Key Features

- ESP32-S3 SoftAP Wi-Fi network
- Local browser-based control page at `http://192.168.4.1/`
- Independent Bottle 1 and Bottle 2 dosage settings
- Separate motor calibration for each dispenser mechanism
- Digital IR beam pill-drop confirmation
- Automatic retry when no pill is detected
- Inter-bottle safety delay
- Physical dispense button
- Daily-cycle lockout behavior
- Emergency stop and reset/unlock controls
- FreeRTOS task, queue, mutex, and finite-state-machine architecture

## Hardware Configuration

| Function | GPIO | Notes |
|---|---:|---|
| Physical dispense button | GPIO 6 | Active LOW |
| Digital IR beam sensor | GPIO 4 | Active LOW when beam is broken |
| Motor 1 phase | GPIO 17 | DRV8835 phase input |
| Motor 1 enable / PWM | GPIO 18 | DRV8835 enable input |
| Motor 2 phase | GPIO 33 | DRV8835 phase input |
| Motor 2 enable / PWM | GPIO 34 | DRV8835 enable input |

## Current Motor Calibration

| Motor | Step Time | PWM Speed |
|---|---:|---:|
| Motor 1 | 380 ms | 37% |
| Motor 2 | 400 ms | 34% |

Each motor step is intended to rotate the dispensing gear by approximately one-third of a full rotation, corresponding to one gear opening.

The web interface allows the motor step times and IR timing parameters to be adjusted without reflashing the firmware. Motor PWM speeds remain fixed in the source code.

## Timing Defaults

| Setting | Default Value | Purpose |
|---|---:|---|
| Pill timeout / IR check window | 1200 ms | Wait time after each motor step for pill confirmation |
| Inter-bottle delay | 1200 ms | Extra pause before the next bottle begins |
| Minimum count gap | 80 ms | Helps prevent double-counting from noisy IR transitions |
| Jam threshold | 500 ms | Flags a possible jam if the IR beam stays blocked too long |
| Maximum attempts per pill | 12 | Prevents infinite retries when a bottle is empty or jammed |

## Wi-Fi Web Interface

The ESP32-S3 creates its own Wi-Fi network:

```text
SSID: PillPort
Password: pillstation
Webpage: http://192.168.4.1/
```

No external internet connection is required. The ESP32 hosts the webpage locally, while the connected phone or laptop browser runs the HTML, CSS, and JavaScript interface.

### Web Controls

- Set Bottle 1 dose to 1 or 2 pills
- Set Bottle 2 dose to 1 or 2 pills
- Tune Motor 1 step time
- Tune Motor 2 step time
- Tune IR confirmation timing
- Simulate the physical dispense button
- Test Bottle 1 for one pill
- Test Bottle 2 for one pill
- Emergency stop
- Reset / unlock
- View live JSON system status

## Firmware Architecture

PillPort uses FreeRTOS to separate the system into independent tasks and safely coordinate shared state.

### Main Tasks

- `button_task`  
  Polls the physical dispense button and sends a start command to the dispenser queue.

- `dispenser_fsm_task`  
  Runs the main finite-state-machine logic, controls motors, reads the IR sensor, counts pills, retries failed drops, and handles lockout.

- ESP-IDF Wi-Fi and HTTP server tasks  
  Handle the local access point, webpage requests, status updates, and configuration commands.

### Synchronization

- **Queue:** Sends commands from the button or webpage to the dispenser FSM.
- **Mutex:** Protects shared state such as dosage settings, pill counts, lock status, and event messages.
- **Task delays:** Prevent CPU starvation and watchdog resets.

## Finite-State Machine

The main dispenser states are:

```text
IDLE
DISPENSING
LOCKED
ERROR
```

A simplified flow is:

```text
Button Press
    |
    v
Check Lockout
    |
    v
Bottle 1 Motor Step
    |
    v
IR Confirmation
    |
    +---- No Pill ----> Retry Motor Step
    |
    v
Bottle 1 Target Reached
    |
    v
Inter-Bottle Delay
    |
    v
Bottle 2 Motor Step
    |
    v
IR Confirmation
    |
    +---- No Pill ----> Retry Motor Step
    |
    v
Bottle 2 Target Reached
    |
    v
LOCKED
```

## HTTP Endpoints

| Endpoint | Purpose |
|---|---|
| `/` | Loads the PillPort webpage |
| `/status` | Returns current system status as JSON |
| `/start` | Simulates the physical dispense button |
| `/test?slot=1` | Tests Bottle 1 for one pill |
| `/test?slot=2` | Tests Bottle 2 for one pill |
| `/set?slot=1&dose=1` | Sets Bottle 1 dosage |
| `/set?slot=2&dose=2` | Sets Bottle 2 dosage |
| `/tune?...` | Updates motor step timing and IR parameters |
| `/stop` | Emergency stop |
| `/reset` | Resets counts and unlocks the system |

Example tuning request:

```text
/tune?m1step=380&m2step=400&timeout=1200&mingap=80&jam=500
```

## Build and Upload

This project is intended to be built with PlatformIO using the ESP-IDF framework.

### Requirements

- Visual Studio Code
- PlatformIO extension
- ESP32-S3 development board
- USB cable
- ESP-IDF PlatformIO environment

### Typical PlatformIO Workflow

```bash
pio run
pio run -t upload
pio device monitor
```

If `pio` is not available in the system terminal, use the PlatformIO buttons or terminal inside Visual Studio Code.

## Demo Procedure

1. Power the PillPort prototype.
2. Connect a phone or laptop to the `PillPort` Wi-Fi network.
3. Open `http://192.168.4.1/`.
4. Set Bottle 1 and Bottle 2 dosage values.
5. Confirm the motor step times and IR timing values.
6. Press the physical dispense button.
7. Observe each pill passing through the IR beam.
8. Confirm the webpage status reports the correct pill counts.
9. Press the physical button again and confirm the system remains locked.
10. Use **Reset / Unlock** before the next test cycle.

## Known Limitations

- Dosage and tuning values are currently stored in RAM and reset after a power cycle.
- NVS is initialized for ESP-IDF Wi-Fi support, but the current prototype does not yet persist user settings to NVS.
- The prototype uses one shared IR beam sensor to confirm pill drops from both bottles.
- Mechanical reliability still depends on pill shape, bottle loading, gear alignment, and motor calibration.
- This prototype is for educational demonstration only and is not a certified medical device.

## Future Improvements

- Save dosage and tuning values to NVS
- Add time-based daily scheduling
- Add caregiver notifications
- Add pill inventory tracking
- Add a display or status LEDs
- Add separate pill-drop sensors for each bottle
- Improve mechanical jam detection
- Add enclosure and child-resistant safety features
- Add authenticated caregiver access

## Project Context

PillPort was developed as an ECE 196 final project focused on medication adherence and safer pill dispensing for users who may have difficulty remembering whether a dose has already been taken.

## License

This project is intended for educational and academic use.
