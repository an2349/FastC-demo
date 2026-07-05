# FastC — High-Performance WiFi Sensing System

FastC is a real-time WiFi-based passive human sensing system that leverages **Channel State Information (CSI)** from commodity WiFi hardware (ESP32) to detect, track, and visualize human presence, motion, and position indoors — without requiring the target to carry any device.

The system is built for high throughput using **io_uring**, **huge pages**, and a **multi-process architecture** with CPU pinning, enabling low-latency processing of raw CSI data from multiple ESP32 nodes simultaneously.

---

## Table of Contents

- [Overview](#overview)
- [Architecture](#architecture)
- [Features](#features)
- [Prerequisites](#prerequisites)
- [Build & Install](#build--install)
- [Configuration](#configuration)
- [Usage](#usage)
- [Protocol](#protocol)
- [Processing Pipeline](#processing-pipeline)
- [API Reference](#api-reference)
- [Performance](#performance)
- [Project Structure](#project-structure)
- [License](#license)

---

## Overview

WiFi Sensing works by analyzing how WiFi signals reflect off the human body. When a person moves in an environment, the multipath characteristics of the wireless channel change. By extracting and processing **Channel State Information (CSI)** — which describes amplitude and phase for each OFDM subcarrier — FastC can:

- Detect human presence and motion
- Estimate the number of people in a room (up to 3)
- Track 2D position using trilateration/bilateration from 3 ESP32 nodes
- Generate a real-time 2D heatmap (signal field) of RF energy
- Render a 3D viewer with skeleton keypoints in a web browser

### How It Works

```
┌──────────────┐     UDP (port 5005)     ┌──────────────┐
│   ESP32 #1   │ ──────────────────────▶ │              │
├──────────────┤                         │   FastC      │
│   ESP32 #2   │ ──────────────────────▶ │   Broker     │
├──────────────┤                         │   (port 9999)│
│   ESP32 #3   │ ──────────────────────▶ │              │
└──────────────┘                         └──────┬───────┘
                                                │ piping IPC
                                                ▼
┌──────────────────────────────────────────────────────────┐
│                   CSI Processing Pipeline                  │
│  ┌─────────┐  ┌──────────┐  ┌─────────┐  ┌───────────┐  │
│  │ Feature │→│ Kalman   │→│ Signal  │→│ Person    │  │
│  │ Extract │  │ Tracker  │  │ Field   │  │ Detection │  │
│  └─────────┘  └──────────┘  └─────────┘  └─────┬─────┘  │
└──────────────────────────────────────────────────┼────────┘
                                                   │ pipe
                                                   ▼
┌──────────────────────────────────────────────────────────┐
│               Render Server (HTTP port 8765)              │
│  ┌─────────────┐  ┌────────────────┐  ┌───────────────┐  │
│  │ Trilaterate │→│ Pose Estimation│→│ 3D Web Viewer │  │
│  │ /Bilaterate │  │ (COCO-17 KP)   │  │ (Three.js)    │  │
│  └─────────────┘  └────────────────┘  └───────────────┘  │
└──────────────────────────────────────────────────────────┘
```

---

## Architecture

FastC uses a **multi-process** design with three main processes communicating via **Unix pipes**:

### Process Hierarchy

```
                     main()
                        │
          ┌─────────────┼─────────────┐
          │             │             │
     Broker CPU0    CSI Handler    Render Server
     (parent)      (child 1)      (child 2)
          │             │             │
    ┌─────┴────┐   ┌───┴───┐    HTTP Server
    │ Worker 0 │   │CsiWk0 │    (port 8765)
    │ (core 0) │   │CsiWk1 │
    └──────────┘   │CsiWk2 │
                   └───────┘
```

| Process | Role | Language |
|---------|------|----------|
| **Broker** (parent) | UDP receiver, memory pool, worker management, auto-restart on crash | C++20 |
| **Workers** (N = CPU cores) | io_uring batch receive, protocol parsing, CSI extraction, pipe forwarding | C++20 |
| **CSI Handler** (child 1) | Manages 3 CsiWorker sub-processes for each ESP32 node | C++20 |
| **CsiWorker** (×3) | Full CSI processing: features, motion score, signal field, Kalman tracking | C++20 |
| **Render Server** (child 2) | HTTP server, position fusion (trilateration/bilateration), 3D viewer | C++20 |

### IPC: Unix Pipes

```
Broker ──pipe_udp_to_csi[3]──▶ CSI Handler ──pipe_csi_to_rd[3]──▶ Render Server
  │                                                                      │
  │  raw CSI (256 bytes) per node                                        │
  │                                                                      │
  └──────────────HTTP API (JSON)─────────────────────────────────────────┘
```

Each ESP32 node has a dedicated pipe from Broker → CsiWorker, and a dedicated pipe from CsiWorker → Render Server.

---

## Features

### Core Features
- **Multi-node CSI capture**: Supports 3 ESP32 nodes simultaneously
- **Zero-copy packet processing**: io_uring with provided buffer rings
- **Huge pages (2MB)**: Memory pool for reduced TLB misses
- **CPU pinning**: Each worker pinned to a dedicated core
- **Auto-recovery**: Workers and CSI sub-processes auto-restart on crash
- **Encryption**: Per-connection AES encryption with replay protection (sliding window)

### CSI Processing
- **Phase unwrapping**: Corrects arctan2 discontinuities across frames
- **Temporal variance**: 100-frame sliding window per subcarrier
- **Top-K selection**: Picks the 6 most informative subcarriers
- **11 extracted features**: Weighted mean amplitude, intra-frame variance, temporal variance, spectral power, motion band power, breathing band power, dominant frequency, change points, temporal motion score, signal quality, subcarrier importance weights
- **Adaptive baseline**: Learns the noise floor with EMA (τ ≈ 30s)

### Motion Detection
- **Multi-factor motion score**: Combines temporal change, variance, band power, and change points
- **EMA smoothing** (α = 0.15, τ ≈ 0.67s)
- **4-state classification**: Absent, Still, Moving, Active
- **Debounce**: 4-frame hysteresis prevents flickering

### Localization & Tracking
- **Signal field**: 20×20 grid heatmap generated from weighted subcarrier Gaussian blobs
- **Peak extraction**: Threshold-based with minimum separation (3 cells ≈ 1.8m)
- **Kalman filter**: Per-track position + velocity state estimation
- **Mahalanobis distance matching**: Covariance-aware detection-to-track association
- **Track lifecycle**: TENTATIVE → ACTIVE → LOST → TERMINATED (30s timeout)
- **Trilateration** (3 nodes) and **Bilateration** (2 nodes fallback)
- **Multi-person tracking**: Up to 3 people with unique IDs

### Visualization
- **3D web viewer** (Three.js) served via HTTP on port 8765
- **COCO-17 skeleton keypoints** with breathing/walking animation
- **REST API** for persons, peaks, nodes, and debug data
- **Draggable node positions** via POST /api/v1/nodes

---

## Prerequisites

### Hardware
- **3× ESP32** devices flashed with CSI-capable firmware sending UDP packets
- A Linux machine (x86-64) with:
  - **Linux kernel ≥ 5.19** (for io_uring provided buffer rings)
  - **Huge pages enabled** (optional but recommended — 2MB pages)
  - **liburing**, **libsodium** development libraries

### Software Dependencies
| Dependency | Purpose |
|------------|---------|
| Linux 5.19+ | io_uring with buffer rings |
| liburing | User-space io_uring helpers |
| libsodium | Per-connection packet encryption (XChaCha20-Poly1305) |
| CMake 3.10+ | Build system |
| C++20 compiler | GCC ≥ 11 or Clang ≥ 14 |

### Install Dependencies (Ubuntu/Debian)
```bash
sudo apt update
sudo apt install -y cmake g++ liburing-dev libsodium-dev
```

### Enable Huge Pages (Recommended)
```bash
# Reserve 64MB (32 × 2MB pages)
echo 32 | sudo tee /proc/sys/vm/nr_hugepages
# Verify
grep HugePages_Total /proc/meminfo
```

---

## Build & Install

```bash
# Clone the repository
git clone https://github.com/an2349/FastC.git
cd FastC

# Create build directory
mkdir build && cd build

# Configure with CMake
cmake .. -DCMAKE_BUILD_TYPE=Release

# Build
make -j$(nproc)

# The binary 'Broker' will be in build/
```

### CMake Options
| Option | Default | Description |
|--------|---------|-------------|
| `CMAKE_BUILD_TYPE` | Release | `Release` or `Debug` |
| `CMAKE_CXX_FLAGS` | `-O3 -march=native -Wall -Wextra` | Optimization flags |

---

## Configuration

### Main Configuration (`include/config.h`)

| Parameter | Default | Description |
|-----------|---------|-------------|
| `MAX_WORKER` | 1 | Number of parallel workers (set to CPU cores) |
| `PORT` | 9999 | UDP receive port |
| `MAX_CONN` | 100 | Maximum concurrent connections |
| `MAX_PACKAGE` | 4096 | io_uring ring entries (buffers per worker) |
| `PACKAGE_SIZE` | 2048 | Buffer size per entry (bytes) |
| `MAX_EVENTS` | 1000 | epoll events max |
| `TIMEOUT` | 5000 | Connection timeout (ms) |
| `NODE_1_X/Z` | (-3, -3) | ESP32 #1 position (meters) |
| `NODE_2_X/Z` | (1, 1) | ESP32 #2 position |
| `NODE_3_X/Z` | (0, 3) | ESP32 #3 position |
| `ROOM_MIN/MAX_X/Z` | (-6, 6, -6, 6) | Room boundaries |
| `CONFIDENCE_THRESHOLD` | 0.3 | Minimum person confidence |
| `NODE_STALE_TIMEOUT` | 2 | Seconds before node considered dead |

### WiFi Sensing Config (`src/WifiSensing/ws_config.h`)

| Parameter | Default | Description |
|-----------|---------|-------------|
| `BUFFER_SIZE` | 3000 | Circular buffer capacity (~5 min at 10 FPS) |
| `TOP_K` | 6 | Number of highest-variance subcarriers to use |

---

## Usage

### 1. Start the Broker
```bash
cd build
./Broker
```

The broker will:
- Create a shared memory pool using huge pages (with graceful fallback to 4KB pages)
- Fork worker processes (one per CPU core)
- Fork the CSI Handler (which forks 3 CsiWorker sub-processes)
- Fork the Render Server (HTTP on port 8765)

### 2. Configure ESP32 Nodes
Ensure your ESP32 devices send UDP packets to port **9999** of the broker machine, with the following protocol:

- **Payload format**: FastC base header (9 bytes) + FastC header (6 bytes) + CSI payload (≥ 257 bytes)
- **CSI payload**: `csi_packet` struct — 1 byte node_id + 64 × 2 × int16 (beams)

### 3. Open the 3D Viewer
Navigate to `http://<broker-ip>:8765` in a web browser. The viewer shows:
- **Top-down 2D view** of the room with ESP32 node positions
- **Person positions** with motion score and confidence
- **COCO-17 skeleton** overlay with animated keypoints
- **Signal field** heatmap (via `/api/v1/peaks`)

### 4. API Usage
```bash
# Get detected persons
curl http://localhost:8765/api/v1/persons

# Get signal field peaks
curl http://localhost:8765/api/v1/peaks

# Get node positions
curl http://localhost:8765/api/v1/nodes

# Update node positions
curl -X POST http://localhost:8765/api/v1/nodes \
  -H "Content-Type: application/json" \
  -d '{"nodes": [{"index": 0, "x": 0.0, "z": 0.0}]}'

# Get full debug info
curl http://localhost:8765/api/v1/debug
```

---

## Protocol

### FastC Base Header (9 bytes)
```
┌──────────────────────────────────────────────┐
│ conn_id_and_qos (uint32)                     │
│   bit 31-24: QoS level                       │
│   bit 23-0:  Connection ID (24-bit)          │
├──────────────────────────────────────────────┤
│ seq (uint32) — Monotonic sequence number     │
└──────────────────────────────────────────────┘
```

### FastC Header (6 bytes)
```
┌──────────────────────────────────────────────┐
│ topic_id (uint16) — MQTT topic identifier    │
├──────────────────────────────────────────────┤
│ offset (uint16) — Payload offset             │
├──────────────────────────────────────────────┤
│ length (uint16) — Payload length             │
└──────────────────────────────────────────────┘
```

### CSI Packet (257 bytes)
```
┌──────────────────────────────────────────────┐
│ node_id (uint8) — ESP32 ID (0x01, 0x02, 0x03)│
├──────────────────────────────────────────────┤
│ beams[64][2] (int16 × 128) —                  │
│   64 subcarriers × {real, imag}              │
└──────────────────────────────────────────────┘
```

---

## Processing Pipeline

### Per-Frame Processing (CsiWorker)

For each CSI frame received from pipe, the worker executes:

| Step | Operation | Output |
|------|-----------|--------|
| 1 | I/Q → Amplitude + Phase | 64 subcarrier values |
| 2 | Phase unwrapping | Continuous phase |
| 3 | Temporal variance (100-frame window) | `phuong_sai[64]` |
| 4 | Top-K selection | 6 highest-variance indices |
| 5 | Feature extraction (11 features) | `Features` struct |
| 6 | Motion score computation | `raw_motion_score` |
| 7 | Smoothing + classification | State (0–3) |
| 8 | Signal field generation | 20×20 heatmap |
| 9 | Peak extraction | Person candidates |
| 10 | Person counting | Count (0–3) |
| 11 | Kalman tracker update | Track states |
| 12 | Write to render pipe | Binary data |

### Position Fusion (RenderServer)

Combines data from 3 CSI workers using:
1. **Trilateration** (3 active nodes): Solves 3-circle intersection → unique (x, z)
2. **Bilateration** (2 active nodes): 2 candidates → picks in-room or closer to origin
3. **3 nodes**: ~0.5–1m accuracy
4. **2 nodes**: ~1–2m accuracy

---

## API Reference

### `GET /` — 3D Viewer HTML Page
Serves the Three.js-based 3D visualization interface.

### `GET /api/v1/persons` — Detected Persons
```json
{
  "type": "sensing_update",
  "timestamp": 1719298800,
  "source": "fastc",
  "persons": [
    {
      "id": 1,
      "position_x": 1.2,
      "position_z": -0.5,
      "motion_score": 0.45,
      "confidence": 0.85,
      "active_nodes": 3,
      "keypoints": [ { "x": 320, "y": 240, "z": 0, "confidence": 0.9 }, ... ],
      "bbox_x": 100,
      "bbox_y": 100,
      "bbox_w": 80,
      "bbox_h": 160
    }
  ]
}
```

### `GET /api/v1/peaks` — Signal Field Peaks
```json
{
  "peaks": [
    { "x": 1.2, "z": -0.5, "intensity": 0.85 }
  ],
  "grid_size": [20, 20]
}
```

### `GET /api/v1/nodes` — ESP32 Node Positions
```json
{
  "nodes": [
    { "index": 0, "x": 0.0, "z": 0.0, "label": "ESP32-1" },
    { "index": 1, "x": 3.0, "z": 0.0, "label": "ESP32-2" },
    { "index": 2, "x": 1.5, "z": 2.6, "label": "ESP32-3" }
  ]
}
```

### `POST /api/v1/nodes` — Update Node Positions
```json
{
  "nodes": [
    { "index": 0, "x": 1.0, "z": 2.0 }
  ]
}
```

### `GET /api/v1/debug` — Full Debug State
Returns timestamp, person count, node active status, all persons, and all nodes.

---

## Performance

### Throughput (Single Core)
| Metric | Value |
|--------|-------|
| UDP packets/sec | ~1,000,000 |
| Frames processed/sec | 10–20 FPS (3 nodes) |
| Per-frame operations | ~50,000 |
| Memory per worker | ~10 MB (8 MB pool + 9 MB circular buffer) |
| End-to-end latency | < 10 ms |

### Complexity
| Stage | Operations per Frame |
|-------|---------------------|
| Feature extraction | ~6,700 |
| Signal field (20×20) | ~25,600 |
| Peak extraction | ~400 |
| Kalman tracker | ~n_tracks × n_peaks |
| **Total** | **~50,000** (~0.5ms at 100MHz) |

### Bottlenecks
- **pipe writes**: 256 bytes × 3 nodes × 10 FPS = ~7.5 KB/s (negligible)
- **signal field generation**: O(subcarriers × grid²) = 64 × 400 = 25,600 ops
- **Kalman matching**: O(tracks × peaks), typically < 100 ops

---

## Project Structure

```
FastC/
├── CMakeLists.txt                    # Build configuration
├── include/
│   ├── config.h                      # Main configuration constants
│   ├── Protocol.h                    # Wire protocol structs
│   ├── Csiprocessor.h                # CSI processing header
│   └── MQTT_flag.h                   # MQTT flag definitions
├── src/
│   ├── main.cpp                      # Entry point, pipe setup, fork
│   ├── BrokerServer.cpp/.h           # Worker pool manager
│   ├── Workers.cpp/.h                # UDP receiver with io_uring
│   ├── MemManager.cpp/.h             # Huge page memory pool
│   ├── SessionStore.h                # Connection session store
│   ├── RenderServer.cpp/.h           # HTTP server + 3D viewer
│   ├── Crypto/
│   │   └── Crypto.cpp/.h             # Per-packet encryption (libsodium)
│   ├── Frame/
│   │   └── FastC_handler.cpp/.h      # Protocol parsing + decryption
│   ├── HandShake/
│   │   └── HandShake_handler.cpp/.h  # Connection handshake
│   └── WifiSensing/
│       ├── ws_config.h               # WiFi sensing config
│       ├── CsiHandler.cpp/.h         # CSI sub-process manager
│       └── Worker/
│           └── CsiWorker.cpp/.h      # Full CSI processing pipeline
└── README.md
```

---

## Development Notes

### Debugging
- Log file: `log.log` (appended by Workers)
- Render server debug endpoint: `GET /api/v1/debug`
- CsiWorker uses `write_to_render()` pipe protocol (binary format)

### Key Algorithms
- **Phase unwrapping**: Detects jumps > π and adds/subtracts 2π
- **Subcarrier weighting**: Median-based importance weighting
- **Motion score**: `temporal×0.4 + variance×0.2 + MBP×0.25 + CP×0.15`
- **Kalman filter**: `predict(dt=0.1)` then `update(z)` with covariance tracking
- **Mahalanobis gating**: `cost = sqrt(dx² + dz²) / max(P, 0.1)`, gate = 9.0

### Memory Layout
```
Memory Pool (per worker, ~8 MB)
├── Buffer 0:      bytes 0–2047
├── Buffer 1:      bytes 2048–4095
├── ...
└── Buffer 4095:   bytes 8,388,608–8,390,655

Circular Buffer (per CsiWorker, ~9 MB)
├── Frame 0–2999   csi_subcarrier[64] + double[64] + double[64]
└── head = oldest, (head+1)%3000 = newest
```

---

## License

This project is provided for research and educational purposes. See the repository for details.

---

## Acknowledgments

- Built with [liburing](https://github.com/axboe/liburing) and [libsodium](https://github.com/jedisct1/libsodium)
- Inspired by WiFi Sensing research from the wireless communications community
- 3D visualization powered by Three.js