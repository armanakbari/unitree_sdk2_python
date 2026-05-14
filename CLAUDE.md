# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

Python SDK for Unitree Robotics robots (GO2, GO2W, B2, B2W, G1, H1, H1_2). Provides robot control through two communication patterns built on CycloneDDS:
- **DDS Pub/Sub**: Streaming sensor data and low-level motor commands
- **RPC Request/Response**: High-level API calls with optional lease-based access control

## Build & Installation

```bash
pip3 install -e .
```

If installation fails with "Could not locate cyclonedds", compile CycloneDDS from source first:
```bash
git clone https://github.com/eclipse-cyclonedds/cyclonedds -b releases/0.10.x
cd cyclonedds && mkdir build install && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=../install
cmake --build . --target install
export CYCLONEDDS_HOME=~/cyclonedds/install
```

Dependencies: Python >= 3.8, cyclonedds == 0.10.2, numpy, opencv-python.

## Testing

No pytest framework configured. Tests are standalone scripts:
```bash
python3 unitree_sdk2py/test/crc/test_crc.py
python3 unitree_sdk2py/test/rpc/test_client_example.py  # requires running server
```

No linting or formatting tools are configured.

## Architecture

### Core Layer (`unitree_sdk2py/core/`)
- `ChannelFactory` (singleton): Manages DDS DomainParticipant and topic creation. Initialized once via `ChannelFactoryInitialize(id, networkInterface)`.
- `ChannelPublisher` / `ChannelSubscriber`: Typed pub/sub wrappers. Subscribers support both callback and polling modes.

### RPC Layer (`unitree_sdk2py/rpc/`)
- `ClientBase` → `Client` → robot-specific clients (e.g., `SportClient`, `LocoClient`)
- `Client` adds API registry (`_RegistApi`) and lease support. Methods call `_Call(api_id, json_params)`.
- `LeaseClient`: Manages exclusive access tokens for competing clients.

### Robot Service Clients (`unitree_sdk2py/{go2,g1,h1,b2}/`)
Each robot model has service clients following a consistent pattern:
- `*_api.py`: Constants (service name, API IDs, version, error codes)
- `*_client.py`: Inherits from `Client`, registers APIs in `Init()`, exposes methods that serialize params to JSON and call `_Call()`

### IDL Messages (`unitree_sdk2py/idl/`)
Auto-generated dataclasses from DDS IDL schemas. Key namespaces:
- `unitree_go.msg.dds_`: GO2 messages (LowCmd_, LowState_, SportModeState_)
- `unitree_hg.msg.dds_`: Humanoid messages (HGLowCmd_, HGLowState_)
- `unitree_api.msg.dds_`: RPC request/response types

### CRC Validation (`unitree_sdk2py/utils/crc.py`)
Required for low-level motor commands. Uses platform-specific compiled libraries (`utils/lib/crc_amd64.so`, `crc_aarch64.so`).

## Running Examples

Examples are in `example/` organized by robot model, then by control level:
```bash
python3 example/go2/high_level/go2_sport_client.py enp2s0
python3 example/g1/high_level/g1_loco_client_example.py enp2s0
```

The network interface argument (e.g., `enp2s0`) specifies which interface connects to the robot.
