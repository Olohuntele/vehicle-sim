# Easy Drive: vehicle-sim

Core engineering repository for **Easy Drive**, a proposed autonomous four-wheeled electric campus shuttle for universities in Nigeria. Target first site: Aliko Dangote University of Science and Technology (ADUSTECH), Wudil.

This repository is the foundation for the real vehicle. It holds the vehicle control core, the booking backend, the web booking page and the ESP32 firmware. Nothing here has run on a physical vehicle yet.

## The Easy Drive repositories

Easy Drive is deliberately split into separate repositories so each part stays small and understandable. They share one design, not one codebase.

| Repository | Role | Status |
| --- | --- | --- |
| **vehicle-sim** (this one) | Main structure for the real vehicle: control core, booking backend, firmware | Simulation and prototypes |
| **easy-drive-godot-demo** | Visual simulation of the full passenger service: booking, pickup, boarding, destination, exit, return to North Gate, obstacle stop and lane change | Implemented in simulation; frozen for now |
| **easy-drive-mini-prototype** | Planned miniature ESP32 robot on a model campus to test the logic on hardware | Planned; nothing built |

The Godot demo and this repository are not linked at run time. The control ideas are explored in the demo and in this repository's C++ simulation first, then moved to hardware.

## The service

A passenger books a pickup and a destination station. The shuttle drives to the pickup, waits for boarding, drives to the destination, lets the passenger exit, then returns to its home station for the next booking. Planned booking is by scanning a station QR code that opens a website. The Godot simulation carries one passenger per trip as a simulation simplification only; real shuttle capacity is undecided.

```mermaid
flowchart LR
    A[Booking page] --> B[Backend]
    B -->|planned link| C[Control core]
    C --> D[Four-wheeled electric shuttle]
    subgraph Vehicle
        D
        E[ESP32 firmware]
    end
```

## What exists today

| Component | Location | Status |
| --- | --- | --- |
| Vehicle dynamics: kinematics, weight transfer, friction limits, drag | `src/`, `include/` | Implemented, simulation |
| Braking on time-to-collision and adaptive cruise control | `include/collision_avoidance.hpp`, `acc_controller.hpp` | Implemented, simulation (obstacles are simulated inputs, not sensor data) |
| Pure-pursuit path steering and actuator adapter | `src/pure_pursuit.cpp`, `include/actuator_commands.hpp` | Implemented, simulation |
| C interface and Godot GDExtension bridge | `src/vehicle_bridge.cpp`, `src/gdextension/` | Implemented; used by the small Godot test scene in `godot_sim/` |
| Raylib visual simulation (`sim.exe`) | `src/main.cpp` | Implemented |
| Unit tests (CTest, `sim_tests`) | `tests/test_main.cpp` | Implemented |
| Booking backend (Node.js REST API) and web booking page | `backend/`, `public/` | Prototype, runs locally. Not connected to any simulation or vehicle |
| ESP32 firmware: CAN motor commands and battery telemetry | `firmware/` | Written, not tested on hardware; includes a legacy seat-sensor interlock |
| Station QR codes, online payment, physical vehicle | none | Planned |

## Known limitations

- Simulation and software prototypes only. No real vehicle, sensors or hardware tests.
- Obstacles and vehicle position in the simulations are known data, not sensed.
- The booking page is a web form. QR codes are not generated yet, and no payment gateway is connected.
- One passenger per trip in the Godot demo is a simulation simplification only; real shuttle capacity is undecided.
- The ESP32 firmware's three-seat-sensor interlock is a legacy design from the earlier tricycle idea. The shuttle's boarding-detection method is undecided.
- The booking backend is not yet connected to the Godot demo or the C++ control core.

## Build and run

Requirements: CMake 3.20+, a C++20 compiler, Node.js 16+.

    cmake -B build
    cmake --build build --config Release
    ./build/Release/sim.exe
    cd build && ctest --output-on-failure

Booking backend:

    cd backend
    node server.js

Open `http://localhost:3000` for the booking page and `http://localhost:3000/marshal.html` for the operator dashboard.

## Repository layout

    backend/    Node.js booking API and tests
    docs/       API, hardware and demo notes
    firmware/   ESP32 firmware (CAN bus, sensors, controller)
    godot_sim/  small Godot test scene using the C++ core
    include/    C++ headers
    public/     booking page and operator dashboard
    src/        C++ simulation, bridge and Godot extension
    tests/      C++ and Node tests

## Roadmap

1. Align the prototype booking flow with the shuttle requirements.
2. Connect booking to the control core and the service simulation.
3. Build the miniature ESP32 robot (separate repository).
4. Safety validation and sensing before any full-size vehicle.

## Licence

Proprietary. All rights reserved.
