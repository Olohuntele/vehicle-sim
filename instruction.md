# Easy Drive Project Mandate: Four-Wheeled Electric Campus Shuttle

## 1. Project Overview
**Easy Drive** is a proposed autonomous four-wheeled electric campus shuttle for universities in Nigeria. The target first site is Aliko Dangote University of Science and Technology (ADUSTECH), Wudil.

## 2. Core Architecture & Constraints
- **Simulation (`vehicle-sim`):** C++20/Raylib/CMake. Keep physical dynamics models (friction limits, aerodynamic drag, TTC) decoupled from rendering.
- **Firmware (`firmware/`):** ESP32 prototype using MCP2515 CAN for motor commands and battery telemetry. Its three-seat-sensor interlock is a legacy design from the earlier tricycle idea, not a shuttle requirement.
- **Backend (`backend/`):** Native Node.js REST API prototype for campus stations, QR booking queues, and vehicle state.
- **Integration:** The booking backend-to-control-core link is planned and not implemented. ESP32 firmware is intended to run on the vehicle.
- **Operational Logic:**
  - The Godot demo models one passenger per trip as a simulation simplification only.
  - Real shuttle capacity is undecided; the shuttle's boarding-detection method is also undecided.
  - Booking, pickup, destination, exit, and return-to-home-station describe the proposed service flow.

## 3. Code Standards
- **Modularity:** Keep physics, IoT firmware, and backend logic strictly separated.
- **Safety First:** Do not treat the prototype seat-sensor interlock as the shuttle's boarding-safety design. Define and validate the shuttle's boarding-detection method before integrating propulsion control.
