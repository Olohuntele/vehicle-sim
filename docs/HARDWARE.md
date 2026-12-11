# Easy Drive ESP32 Firmware & Shuttle Integration

Easy Drive is a proposed four-wheeled electric campus shuttle for ADUSTECH, Wudil. The repository contains ESP32 firmware prototype code for CAN motor commands and battery telemetry; it has not been tested on a physical vehicle.

One passenger per trip in the Godot demo is a simulation simplification only; real shuttle capacity is undecided.

## ESP32 Prototype Pinout

The seat-sensor wiring below belongs to a legacy design from the earlier tricycle idea. It is not a shuttle specification. The shuttle's boarding-detection method is undecided.

| Prototype component | ESP32 GPIO Pin | Protocol / Mode | Notes |
| :--- | :--- | :--- | :--- |
| Legacy seat sensor 1 | `GPIO 25` | `INPUT_PULLUP` (Active-Low) | Legacy interlock input |
| Legacy seat sensor 2 | `GPIO 26` | `INPUT_PULLUP` (Active-Low) | Legacy interlock input |
| Legacy seat sensor 3 | `GPIO 27` | `INPUT_PULLUP` (Active-Low) | Legacy interlock input |
| MCP2515 CS | `GPIO 5` | SPI Chip Select | Configured chip-select pin |

## Legacy Seat-Sensor Interlock

The firmware prototype combines cloud dispatch authorization with occupancy from all three active-low seat inputs before sending a motor-enable command. This three-seat-sensor interlock is a legacy design from the earlier tricycle idea; it does not define the shuttle's boarding or propulsion-safety requirements. The shuttle's boarding-detection method is undecided.

The planned system connection is:

```mermaid
flowchart LR
    A[Booking page] --> B[Backend]
    B -->|planned link| C[Control core]
    C --> D[Vehicle]
    subgraph Vehicle
        D
        E[ESP32 firmware]
    end
```

## CAN Bus Communication (MCP2515)

- **Baud rate:** 500 kbps.
- **Configured clock:** 8 MHz.
- **Motor control frame (`CAN ID: 0x101`):**
  - Data byte 0: `0x01` (enable) or `0x00` (disable).
- **BMS telemetry frame (`CAN ID: 0x201`):**
  - Bytes 0-1: state of charge, scaled by 10.
  - Bytes 2-3: pack voltage, scaled by 10.
  - Bytes 4-5: pack temperature, scaled by 10.
  - **Prototype behavior:** the controller sends a motor-lock command if reported state of charge falls below 15.0%.

## Firmware Module Structure

- `firmware/esp32_seat_sensor/SeatSensor.hpp`: Polls the legacy active-low seat-sensor inputs using repeated digital reads.
- `firmware/esp32_can/CanBusManager.hpp`: Handles MCP2515 SPI initialization, CAN message transmission, and BMS telemetry parsing.
- `firmware/esp32_integration/MainController.hpp`: Prototype control loop combining cloud state with the legacy seat-sensor interlock.
