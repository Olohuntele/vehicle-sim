# Project State Log: Easy Drive (Four-Wheeled Electric Campus Shuttle)

## Active Baseline & Verified Features
1. **Vehicle concept**:
   - Easy Drive is a proposed four-wheeled electric campus shuttle for ADUSTECH, Wudil.
   - One passenger per trip in the Godot demo is a simulation simplification only; real shuttle capacity is undecided.
2. **Simulation & Core Physics (`vehicle-sim`)**:
   - C++20 vehicle dynamics, steering, collision-avoidance components, Raylib simulation, and CTest target are present.
3. **Booking backend and web pages (`backend/`, `public/`)**:
   - A locally runnable Node.js booking API prototype and passenger/operator pages are present.
   - The booking backend is not connected to the C++ control core or a physical vehicle.
4. **ESP32 firmware (`firmware/`)**:
   - Prototype CAN and battery telemetry code is present.
   - Its three-seat-sensor interlock is a legacy design from the earlier tricycle idea. The shuttle's boarding-detection method is undecided.

## Next Development Phase
- **Shuttle integration and validation**
  - Define the shuttle capacity and boarding-detection method.
  - Plan the booking backend-to-control-core link.
  - Validate sensing and safety requirements before any full-size vehicle is built or tested.
