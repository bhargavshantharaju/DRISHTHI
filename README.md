# DRISHTI
### Bandwidth-Aware, Vision-Assisted Teleoperation for Planetary Rovers

**See more. Send less. Explore farther.**

DRISHTI is a bandwidth-aware planetary rover teleoperation platform engineered to make remote robotic exploration more responsive and efficient under constrained communication conditions.

By combining LiDAR-based environmental sensing, camera-based perception, onboard processing, real-time telemetry and adaptive communication monitoring, DRISHTI explores a different approach to rover teleoperation: **transmit meaningful information, not unnecessarily large amounts of raw data.**

The system uses a Raspberry Pi-based onboard computing platform, an ESP32-based motor-control subsystem and a browser-based mission-control dashboard. Its AWARE Link subsystem monitors network conditions and provides configurable bandwidth-management capabilities.

---

## Table of Contents

- [The Mission](#-the-mission)
- [Why DRISHTI?](#-why-drishti)
- [Core Capabilities](#-core-capabilities)
- [System Architecture](#-system-architecture)
- [The AWARE Link System](#-the-aware-link-system)
- [Perception and Environmental Awareness](#-perception-and-environmental-awareness)
- [Hardware Architecture](#-hardware-architecture)
- [Software Stack](#-software-stack)
- [How It Works](#-how-it-works)
- [Getting Started](#-getting-started)
- [Mission Control API](#-mission-control-api)
- [Performance and Validation](#-performance-and-validation)
- [Safety and Operational Considerations](#-safety-and-operational-considerations)
- [Current Development Status](#-current-development-status)
- [Roadmap](#-roadmap)
- [Repository Structure](#-repository-structure)
- [Contributing](#-contributing)
- [Acknowledgements](#-acknowledgements)

---

## 🌌 The Mission

Remote robotic exploration presents a fundamental engineering challenge: the robot must perceive its surroundings and respond to operator commands even when communication resources are limited.

Traditional teleoperation systems can depend heavily on continuous video transmission and high-volume sensor streams. This can consume significant bandwidth, increase latency and make remote operation less efficient when network conditions deteriorate.

DRISHTI investigates a more efficient alternative.

Instead of treating the rover as a simple remotely controlled vehicle, DRISHTI is designed as an intelligent, perception-enabled robotic platform that can process information onboard and communicate useful environmental and operational data to a remote operator.

The objective is to create a rover that remains informative, observable and controllable while operating under bandwidth constraints.

### Our guiding principle

> **Send semantics, not pixels.**

The rover should communicate the information an operator needs to make decisions, rather than relying exclusively on the transmission of raw sensor data.

---

## 🎯 Why DRISHTI?

DRISHTI addresses four interconnected engineering challenges.

| Challenge | DRISHTI's approach |
|---|---|
| Limited communication bandwidth | Monitor network usage and support configurable communication profiles. |
| High-volume sensor data | Explore compact representations of environmental information. |
| Remote environmental awareness | Combine LiDAR and camera-based perception. |
| Reliable rover operation | Separate onboard perception, mission control and low-level motor control. |

The system is developed around the requirements of bandwidth-capped teleoperation, where communication efficiency is a core engineering constraint rather than an afterthought.

---

## 🚀 Core Capabilities

### 1. Real-Time Mission Control

A browser-based dashboard provides an operator interface for interacting with the rover system.

It brings together system health, sensor availability, perception information, rover telemetry and communication monitoring.

### 2. LiDAR-Based Environmental Awareness

The YDLIDAR X2 provides two-dimensional distance measurements for environmental sensing and obstacle awareness.

The onboard system processes LiDAR measurements for visualization and potential compact environmental representations.

### 3. Vision-Assisted Perception

A USB webcam provides visual input to the onboard perception pipeline.

The detection subsystem processes camera frames to extract information about objects in the rover's environment.

### 4. AWARE Link — Adaptive Communication and Network Monitoring

AWARE Link monitors network performance, measures application-level traffic and provides configurable bandwidth-management profiles.

It is designed to make communication performance observable during teleoperation.

### 5. Distributed Rover Control

The computing and control responsibilities are separated:

- Raspberry Pi: onboard processing, perception, API, dashboard and communication.
- ESP32: low-level motor-control interface.
- Motor driver: electrical interface to the rover's DC motors.

### 6. Live System Observability

The backend exposes health, perception, telemetry, bandwidth and rover-control endpoints so that the system can be inspected and tested independently of the dashboard.

---

## 🧠 System Architecture

DRISHTI follows a distributed architecture that separates perception, communication, mission control and motor actuation.

```mermaid
flowchart TB
    OP["Remote Operator"]
    UI["Mission Control Dashboard"]
    API["FastAPI Backend<br/>Raspberry Pi"]

    subgraph PER["Perception Subsystem"]
        CAM["USB Camera"]
        DET["Camera Detection Pipeline"]
        LIDAR["YDLIDAR X2"]
        MAP["LiDAR Processing<br/>Environmental Representation"]
        IMU["MPU6050 IMU"]
    end

    subgraph AWARE["AWARE Link"]
        MON["Network Monitoring"]
        TRAFFIC["Application Traffic Accounting"]
        SHAPER["Configurable TX Bandwidth Shaping"]
    end

    subgraph CONTROL["Rover Control"]
        ESP["ESP32 Controller"]
        DRIVER["L298N Motor Driver"]
        MOTORS["DC Motors"]
    end

    OP <-->|"Operator interaction"| UI
    UI <-->|"HTTP / WebSocket"| API

    CAM --> DET
    LIDAR --> MAP
    DET --> API
    MAP --> API
    IMU --> API

    API <--> MON
    API <--> TRAFFIC
    MON --> SHAPER

    API <-->|"Control and telemetry"| ESP
    ESP --> DRIVER
    DRIVER --> MOTORS
```

### Architectural responsibilities

| Component | Responsibility |
|---|---|
| Mission Control | Operator interaction and system visualization |
| FastAPI backend | API endpoints, telemetry and subsystem coordination |
| Perception pipeline | Camera processing and environmental sensing |
| LiDAR processing | Distance measurements and environmental representation |
| AWARE Link | Network monitoring, traffic measurement and bandwidth management |
| ESP32 firmware | Low-level rover motor-control interface |
| L298N | Motor-driving interface |

The separation allows perception and communication components to evolve without requiring the entire rover-control architecture to be rewritten.

---

## 📡 The AWARE Link System

**AWARE Link is DRISHTI's communication-awareness subsystem.**

Its purpose is to make network conditions measurable and bandwidth constraints manageable during remote operation.

AWARE Link is built around three important functions.

### Network Measurement

The system collects network information, including:

- Interface-level transmitted and received traffic.
- Application-level traffic volume.
- Estimated application traffic rate.
- Wireless signal strength and link information where available.
- Gateway reachability and latency.
- Communication profile and shaping state.

### Bandwidth Profiles

The V5 implementation includes configurable communication profiles:

| Profile | Target bandwidth |
|---|---:|
| High capacity | 1 Mbps |
| Balanced | 750 kbps |
| Restricted | 500 kbps |
| Severe restriction | 250 kbps |
| Uncapped | No configured cap |

These are configurable traffic-management targets, not guaranteed end-to-end application throughput values.

### Traffic Shaping

The traffic-shaping implementation is designed for outbound traffic on the Raspberry Pi.

An important distinction:

- Transmitted traffic can be subjected to the configured egress shaping policy.
- Received traffic is measured but is not directly throttled by this egress shaper.
- Selecting a profile and actually applying it are separate operations.
- The dashboard should distinguish between an available shaper, an active profile and a measurement-only state.

### The Communication Design Philosophy

A central design direction is to reduce the amount of information that must cross the network.

For example, a LiDAR scan can be represented through a set of directional minimum-distance sectors instead of sending every raw point to the remote operator.

The proposed 36-sector representation can communicate the nearest obstacle distance in each direction using a compact data structure.

This is a design target for bandwidth-efficient environmental telemetry; the actual implementation and transmission path should be evaluated separately.

---

## 👁️ Perception and Environmental Awareness

DRISHTI combines multiple sensing modalities to improve the operator's understanding of the rover's surroundings.

### LiDAR

**Sensor:** YDLIDAR X2

The LiDAR subsystem provides two-dimensional range measurements.

The processing pipeline is intended to support:

- Environmental scanning.
- Directional obstacle-distance information.
- Two-dimensional spatial visualization.
- Compact environmental telemetry.

### Camera

**Sensor:** Lenovo Full HD USB Webcam

The camera supplies frames to the onboard perception pipeline.

The system uses frame-queue management to prioritize fresh visual information instead of allowing an accumulation of outdated frames.

This is important for responsive teleoperation.

### Object Detection

The onboard detection subsystem uses a loaded detection model to process camera frames.

Detection results can be integrated with the mission-control interface to provide additional environmental context.

The availability of an individual recognition capability depends on the model and its trained classes.

### IMU

**Sensor:** MPU6050

The IMU provides inertial measurements that can contribute to motion and orientation monitoring.

Its readings form part of the broader rover telemetry architecture.

---

## 🔩 Hardware Architecture

The prototype uses modular hardware so that sensing, computation and actuation can be developed independently.

| Hardware | Role |
|---|---|
| Raspberry Pi | Onboard computing and communication |
| ESP32 DevKit | Motor-control interface |
| YDLIDAR X2 | 2D environmental sensing |
| USB Webcam | Visual input |
| MPU6050 | Inertial measurement |
| L298N Motor Driver | DC motor control |
| DC Gear Motors | Rover movement |
| Rover Chassis | Mechanical platform |
| Power System | Battery-powered operation |

### Hardware Design Philosophy

The architecture separates high-level intelligence from low-level actuation.

The Raspberry Pi handles computationally demanding workloads such as camera processing, LiDAR processing, API services and network monitoring.

The ESP32 handles the motor-control interface, allowing the rover to retain a separate low-level control subsystem.

This division reduces unnecessary coupling between the perception software and motor-control firmware.

---

## 💻 Software Stack

| Technology | Purpose |
|---|---|
| Python | Backend and perception development |
| FastAPI | Backend API framework |
| Uvicorn | ASGI application server |
| WebSockets | Live communication |
| Raspberry Pi OS | Onboard operating system |
| OpenCV / camera stack | Camera acquisition and processing |
| LiDAR driver integration | Range-data acquisition |
| ESP32 firmware | Embedded control |
| HTML, CSS and JavaScript | Mission-control dashboard |
| Linux networking tools | Network measurement and traffic management |

The precise dependency versions and firmware build information should be taken from the repository's dependency files and firmware source.

---

## 🔄 How It Works

A typical DRISHTI operating cycle consists of the following stages.

### Stage 1 — Sensor Acquisition

The camera and LiDAR acquire environmental information. The IMU provides inertial data.

### Stage 2 — Onboard Processing

The Raspberry Pi receives sensor information and processes it through the relevant perception modules.

### Stage 3 — Communication Management

AWARE Link monitors application traffic and network conditions. Configured bandwidth policies can be applied to outgoing network traffic.

### Stage 4 — Mission Control

The dashboard presents relevant rover, perception and network information to the remote operator.

### Stage 5 — Operator Command

The operator interacts with the control interface. Control commands are handled by the backend and communicated to the ESP32 control subsystem.

### Stage 6 — Rover Actuation

The ESP32 interfaces with the motor driver to execute the requested motor-control operation.

---

## ⚙️ Getting Started

### Requirements

Before running DRISHTI, ensure that you have:

- A supported Raspberry Pi running Raspberry Pi OS or a compatible Debian-based distribution.
- Python and the dependencies specified by the project.
- A connected and configured YDLIDAR X2.
- A compatible USB camera.
- An ESP32 with the appropriate DRISHTI firmware.
- The rover motor-control hardware configured correctly.
- Network connectivity between the rover computer and the operator device.

### 1. Clone the Repository

```bash
git clone https://github.com/YOUR-USERNAME/DRISHTI-Planetary-Rover.git
cd DRISHTI-Planetary-Rover
```

Replace the URL with the actual repository address.

### 2. Install Dependencies

Follow the installation procedure and dependency files included in the repository.

Do not skip system-level sensor dependencies or hardware permission configuration.

### 3. Configure the System

Review the project's configuration and environment templates.

Set the appropriate values for:

- ESP32 network address.
- Sensor device paths.
- API and dashboard configuration.
- Network interface.
- Communication profiles.

Keep passwords, tokens and private network credentials out of Git.

### 4. Start the Backend

On the configured Raspberry Pi:

```bash
cd /home/venom/DRISHTI
bash ./run-api.sh
```

The current development deployment uses port `8000`.

### 5. Verify System Health

```bash
curl http://127.0.0.1:8000/api/v1/system/health
```

### 6. Open Mission Control

Find the Raspberry Pi's network address:

```bash
hostname -I
```

Open the following address from a device on the same network:

```text
http://RASPBERRY_PI_IP:8000/dashboard
```

For example:

```text
http://YOUR_PI_IP:8000/dashboard
```

The dashboard and sensor status should be verified before attempting rover operation.

---

## 🔌 Mission Control API

The FastAPI backend exposes endpoints for system monitoring, perception, rover control and bandwidth management.

### System

| Endpoint | Purpose |
|---|---|
| `GET /api/v1/system/health` | Overall system health |
| `GET /api/v1/system/metrics` | System performance metrics |
| `GET /api/v1/system/events` | System events |
| `GET /api/v1/system/bandwidth` | Bandwidth status |
| `GET /ws/telemetry` | Telemetry WebSocket |

### Perception

| Endpoint | Purpose |
|---|---|
| `GET /api/v1/perception/health` | Perception subsystem health |
| `GET /api/v1/perception/snapshot` | Perception snapshot |
| `POST /api/v1/perception/start` | Start perception |
| `POST /api/v1/perception/stop` | Stop perception |
| `GET /api/v1/perception/camera/preview` | Camera preview |
| `GET /api/v1/perception/camera/stream` | Camera stream |
| `POST /api/v1/perception/map/save` | Save map |
| `GET /api/v1/perception/map/image` | Map image |
| `WS /ws/perception` | Perception WebSocket |

### Rover Control

| Endpoint | Purpose |
|---|---|
| `GET /api/v1/rover/status` | Rover status |
| `GET /api/v1/rover/config` | Rover configuration |
| `POST /api/v1/rover/bench-mode` | Bench-mode configuration |
| `POST /api/v1/rover/arm` | Arm control subsystem |
| `POST /api/v1/rover/drive` | Drive command |
| `POST /api/v1/rover/stop` | Stop command |
| `POST /api/v1/rover/disarm` | Disarm subsystem |
| `POST /api/v1/rover/reset` | Reset rover control |

### AWARE Link

| Endpoint | Purpose |
|---|---|
| `GET /api/v1/system/bandwidth` | Read bandwidth statistics |
| `POST /api/v1/system/bandwidth/config` | Configure bandwidth settings |
| `POST /api/v1/system/bandwidth/profile` | Select communication profile |
| `POST /api/v1/system/bandwidth/apply` | Apply bandwidth configuration |
| `GET /api/v1/system/bandwidth/prediction` | Read bandwidth prediction |
| `GET /api/v1/system/bandwidth/degradation` | Read degradation information |
| `GET /api/v1/system/bandwidth/video-settings` | Read video settings |

For exact request schemas and response structures, inspect the API implementation and its generated OpenAPI documentation.

---

## 📊 Performance and Validation

DRISHTI is being developed and tested as an integrated hardware-software system.

The following are recorded development observations, not universal performance guarantees.

### Recorded Sensor Results

| Subsystem | Recorded observation |
|---|---|
| YDLIDAR X2 | Approximately 264 points per scan |
| LiDAR scan frequency | Approximately 10.5 Hz |
| LiDAR range | Approximately 0.10–8 m |
| USB camera | 640 × 480 MJPEG at approximately 30 FPS |
| Detection subsystem | Model successfully loaded |
| FastAPI backend | Health endpoint returned `status: ok` |

### Camera Freshness Improvement

A 60-second development test demonstrated the improvement achieved by prioritizing fresh camera frames.

| Measurement | Before | After |
|---|---:|---:|
| Average frame age | 1.063 s | 0.324 s |

The implementation uses small frame queues and processes the newest available frame rather than allowing stale frames to build up.

### AWARE Link — Example Measurement

One recorded measurement session reported:

- Duration: approximately 164.59 seconds.
- Application traffic: approximately 9.60 MB.
- Estimated application traffic rate: approximately 466 kbps.
- Application messages: 912.
- Observed traffic class: preview traffic.
- Selected profile: uncapped.
- Traffic shaper: available but inactive.

These figures describe one test session, not a guaranteed operating-point benchmark or a demonstration of an active bandwidth cap.

### Software Validation

The recorded V5 integration validation reported:

- 66 unit tests passed.
- 35 HTTP paths validated.
- Perception WebSocket registration verified.
- Project-local imports validated.
- Dashboard content validation passed.

Hardware connectivity and motion should be evaluated separately from software test results.

---

## 🛡️ Safety and Operational Considerations

DRISHTI is an experimental mobile robotics platform.

Before testing rover movement:

1. Verify motor-driver wiring and motor polarity.
2. Verify battery voltage, current ratings and electrical connections.
3. Establish a reliable, independent emergency power-isolation method.
4. Test motor direction and stop behaviour with the wheels raised.
5. Confirm ESP32 connectivity and control-command responses.
6. Verify perception and telemetry before performing mobile tests.
7. Keep the rover under direct supervision.

Software stop commands are not a substitute for an independent hardware power cutoff.

The rover should not be operated on the ground until the electrical and motion-control safety arrangements have been verified.

---

## 🧪 Current Development Status

DRISHTI is an evolving engineering prototype.

The current implementation contains the following major components:

| Component | Development status |
|---|---|
| FastAPI backend | Integrated |
| Mission-control dashboard | Integrated |
| YDLIDAR X2 acquisition | Tested with real sensor |
| USB camera acquisition | Tested with real camera |
| Camera detection pipeline | Model loading verified |
| AWARE Link measurement | Implemented and tested |
| Bandwidth traffic shaping | Integrated; activation must be verified |
| ESP32 motor-control bridge | Integration present; connectivity must be verified |
| Autonomous navigation | Further development required |
| Environmental recognition expansion | Further development required |

The state of hardware connectivity, calibration and active communication profiles must always be taken from the live system rather than assumed from the presence of software modules.

---

## 🗺️ Roadmap

DRISHTI's development is focused on progressively improving its perception, communication efficiency and teleoperation capabilities.

### Phase 1 — Core Platform
- [x] Raspberry Pi-based onboard backend
- [x] Browser-based mission-control interface
- [x] LiDAR acquisition integration
- [x] USB camera acquisition
- [x] Camera detection integration
- [x] Rover-control API
- [x] Network measurement subsystem

### Phase 2 — Bandwidth-Aware Teleoperation
- [x] Application-level traffic measurement
- [x] Configurable bandwidth profiles
- [x] Traffic-shaping integration
- [x] Bandwidth prediction and degradation interfaces
- [ ] Validate active shaping under controlled network constraints
- [ ] Quantify command latency and telemetry degradation across profiles

### Phase 3 — Intelligent Environmental Awareness
- [x] LiDAR-based range acquisition
- [x] Camera-based detection pipeline
- [ ] Validate compact directional LiDAR telemetry end to end
- [ ] Expand terrain and door recognition capabilities
- [ ] Improve sensor-data association and environmental representation

### Phase 4 — Advanced Teleoperation
- [ ] Improve behaviour during severe network degradation
- [ ] Evaluate adaptive video and telemetry policies
- [ ] Improve operator assistance
- [ ] Conduct repeatable end-to-end field trials

The roadmap reflects development objectives, not claims that every planned feature is already complete.

---

## 📁 Repository Structure

The repository is organized around the system's primary engineering subsystems.

The exact directory structure is defined by the implementation and should be inspected in the repository.

Conceptually, the project contains:

```text
DRISHTI/
│
├── backend/              # Backend application and API
├── perception/           # Camera and LiDAR processing
├── dashboard/            # Mission-control interface
├── esp32/                # Embedded firmware
├── networking/           # AWARE Link and bandwidth management
├── tests/                # Automated tests and validation
├── docs/                 # Architecture and technical documentation
├── scripts/              # Setup and utility scripts
├── run-api.sh            # Backend launch script
├── requirements.txt      # Python dependencies, if provided
├── .env.example          # Safe configuration template, if provided
├── .gitignore
└── README.md
```

This is a conceptual overview. Refer to the actual repository tree for the authoritative file locations.

---

## 🤝 Contributing

DRISHTI is an engineering project built around embedded systems, robotics, computer vision, networking and distributed software.

Contributions and technical discussions are welcome.

Areas of interest include:

- Robotics and embedded firmware.
- LiDAR processing and environmental mapping.
- Computer vision and object recognition.
- Bandwidth-aware communication.
- Network performance measurement.
- Teleoperation interfaces.
- Sensor integration and hardware testing.

### Contribution Guidelines

1. Understand the existing subsystem architecture.
2. Keep hardware-specific assumptions documented.
3. Add tests when introducing or modifying core functionality.
4. Document configuration changes.
5. Never commit credentials, private network information or hardware-specific secrets.
6. Separate measured results from theoretical performance claims.

---

## 🙌 Acknowledgements

DRISHTI brings together concepts and technologies from embedded systems, robotics, communication networks, computer vision and real-time software engineering.

We acknowledge the developers and maintainers of the open-source tools, hardware libraries and frameworks that make this project possible.

---

## 📜 License

A license has not yet been specified for this repository.

Until an explicit license is added, do not assume that the source code may be reused, modified or redistributed.

---

## 🚀 DRISHTI

**A rover should not need unlimited bandwidth to remain aware of its surroundings.**

DRISHTI explores how perception, intelligent data representation and communication-aware design can make remote robotic exploration more efficient.

**See more. Send less. Explore farther.**
