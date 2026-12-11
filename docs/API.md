# Easy Drive Booking Backend API Reference

Base URL: `http://localhost:3000`

Easy Drive is a proposed four-wheeled electric campus shuttle for ADUSTECH, Wudil. The backend is a native Node.js prototype with REST endpoints for passenger booking, station management, marshal overrides, and dispatch polling. It is not connected to the vehicle control core. The ESP32 prototype's legacy seat-sensor interlock is not a shuttle specification. The shuttle's boarding-detection method is undecided. One passenger per trip in the Godot demo is a simulation simplification only; real shuttle capacity is undecided.

The request and response examples below show only fields relevant to booking and dispatch; the prototype can return additional fields that are outside the shuttle specification.
Trip capacity is configurable when creating a `TransitService` instance and defaults to one. The backend rejects bookings while the vehicle is `TRIP_IN_PROGRESS`. A caller may provide a `fare`; if omitted, the ledger records `null`. For example, an operator-configured request may include `"fare": <amount set by the operator>`; the placeholder is not literal JSON.

## Summary of Endpoints

| Method | Endpoint | Description |
| :--- | :--- | :--- |
| `GET` | `/api/stations` | Retrieve the prototype station list. |
| `POST` | `/api/book` | Add a booking to the prototype queue using origin and destination station IDs. |
| `POST` | `/api/marshal/override` | Execute a marshal override (`DISPATCH` / `RECALL`). |
| `GET` | `/api/queue/status` | Get prototype queue and vehicle state. |
| `GET` | `/api/vehicle/dispatch-status` | Poll for a pending prototype trip dispatch. |

## Endpoint Details

### 1. Get Stations

Retrieve the prototype station list. Each entry currently contains an ID and a generated station name.

- **URL:** `/api/stations`
- **Method:** `GET`
- **Response:**
  ```json
  {
    "success": true,
    "stations": [
      { "id": 1, "name": "Campus Station #1" },
      { "id": 2, "name": "Campus Station #2" }
    ]
  }
  ```
- **Example cURL:**
  ```bash
  curl -X GET http://localhost:3000/api/stations
  ```

### 2. Create a Booking

Add a booking from an origin station to a destination station in the backend prototype queue.

- **URL:** `/api/book`
- **Method:** `POST`
- **Headers:** `Content-Type: application/json`
- **Request Body:**
  ```json
  {
    "passengerId": "STUDENT-1042",
    "origin": 1,
    "destination": 15
  }
  ```
- **Response excerpt:**
  ```json
  {
    "success": true,
    "etaMinutes": 2,
    "slotsRemaining": 0,
    "dispatchTriggered": true
  }
  ```
- **Example cURL:**
  ```bash
  curl -X POST http://localhost:3000/api/book \
    -H "Content-Type: application/json" \
    -d '{"passengerId": "STUDENT-1042", "origin": 1, "destination": 15}'
  ```

### 3. Marshal Override

Allows a marshal to request a prototype dispatch or recall action.

- **URL:** `/api/marshal/override`
- **Method:** `POST`
- **Headers:** `Content-Type: application/json`
- **Request Body:**
  ```json
  {
    "action": "DISPATCH",
    "marshalId": "MARSHAL-007"
  }
  ```
- **Response:**
  ```json
  {
    "success": true,
    "vehicleState": "TRIP_IN_PROGRESS"
  }
  ```
- **Example cURL:**
  ```bash
  curl -X POST http://localhost:3000/api/marshal/override \
    -H "Content-Type: application/json" \
    -d '{"action": "DISPATCH"}'
  ```

### 4. Queue Status & Vehicle State

Returns prototype queue counts, vehicle state (`WAITING_AT_STATION` or `TRIP_IN_PROGRESS`), and active trip count.

- **URL:** `/api/queue/status`
- **Method:** `GET`
- **Response:**
  ```json
  {
    "success": true,
    "status": {
      "vehicleState": "WAITING_AT_STATION",
      "passengersInQueue": 0,
      "slotsRemaining": 3,
      "activeTripsCount": 0
    }
  }
  ```
- **Example cURL:**
  ```bash
  curl -X GET http://localhost:3000/api/queue/status
  ```

### 5. Vehicle Dispatch Polling

Used by a client to check for a pending dispatch in the backend prototype.

- **URL:** `/api/vehicle/dispatch-status`
- **Method:** `GET`
- **Response excerpt:**
  ```json
  {
    "success": true,
    "dispatched": true,
    "trip": {
      "tripId": "TRIP-...",
      "passengers": [
        { "passengerId": "STUDENT-1042", "origin": 1, "destination": 15 }
      ],
      "status": "TRIP_IN_PROGRESS"
    }
  }
  ```
- **Example cURL:**
  ```bash
  curl -X GET http://localhost:3000/api/vehicle/dispatch-status
  ```
