/**
 * Easy Drive: prototype transit booking, dispatch state, and neutral fare ledger.
 */

class TransitService {
    constructor({ tripCapacity = 1 } = {}) {
        this.stations = new Map();
        for (let i = 1; i <= 52; i++) {
            this.stations.set(i, {
                id: i,
                name: `Campus Station #${i}`
            });
        }

        this.currentTripQueue = [];
        this.tripCapacity = tripCapacity;
        this.activeTrips = [];
        this.vehicleState = 'WAITING_AT_STATION';

        this.ledger = {
            totalRecordedFares: 0,
            transactions: [],
            marshalFloats: new Map()
        };
    }

    logTransaction(paymentType, passengerId, fare = null, marshalId = null) {
        const recordedFare = fare === undefined ? null : fare;
        const txn = {
            id: `TXN-${Date.now()}-${Math.floor(Math.random() * 1000)}`,
            paymentType,
            passengerId,
            fare: recordedFare,
            marshalId: marshalId || 'SYSTEM_QR',
            timestamp: Date.now()
        };

        if (recordedFare !== null) {
            this.ledger.totalRecordedFares += recordedFare;
        }
        this.ledger.transactions.push(txn);

        if (paymentType === 'CASH_PROXY' && marshalId) {
            const currentFloat = this.ledger.marshalFloats.get(marshalId) || 0;
            this.ledger.marshalFloats.set(marshalId, currentFloat + (recordedFare || 0));
        }

        return txn;
    }

    bookSeat(passengerId, originStationId, destinationStationId, paymentType = 'DIGITAL', marshalId = null, fare = null) {
        if (!this.stations.has(originStationId) || !this.stations.has(destinationStationId)) {
            return { success: false, message: "Invalid station ID (Must be #1 to #52)." };
        }

        if (this.vehicleState === 'TRIP_IN_PROGRESS') {
            return { success: false, message: "Vehicle is currently on a trip. Please wait for it to return before booking." };
        }

        if (this.currentTripQueue.length >= this.tripCapacity) {
            return { success: false, message: "Current trip queue is full. Please wait for the next dispatch." };
        }

        const etaMinutes = Math.max(2, Math.abs(originStationId - 3) * 1);
        const txn = this.logTransaction(paymentType, passengerId, fare, marshalId);

        const booking = {
            passengerId,
            origin: originStationId,
            destination: destinationStationId,
            txnId: txn.id,
            timestamp: Date.now(),
            paid: true
        };

        this.currentTripQueue.push(booking);
        const slotsRemaining = this.tripCapacity - this.currentTripQueue.length;

        let dispatchTriggered = false;
        if (this.currentTripQueue.length === this.tripCapacity && this.vehicleState === 'WAITING_AT_STATION') {
            dispatchTriggered = this.dispatchTrip();
        }

        return {
            success: true,
            message: `Seat booked successfully. Vehicle arriving in approx ${etaMinutes} mins.`,
            etaMinutes,
            slotsRemaining,
            dispatchTriggered
        };
    }

    dispatchTrip() {
        if (this.currentTripQueue.length === 0 && this.vehicleState !== 'WAITING_AT_STATION') {
            return false;
        }

        const trip = {
            tripId: `TRIP-${Date.now()}`,
            passengers: [...this.currentTripQueue],
            status: 'TRIP_IN_PROGRESS',
            startTime: Date.now()
        };

        this.activeTrips.push(trip);
        this.currentTripQueue = [];
        this.vehicleState = 'TRIP_IN_PROGRESS';
        return true;
    }

    marshalOverride(action) {
        if (action === 'DISPATCH') {
            return this.dispatchTrip();
        } else if (action === 'RECALL') {
            this.vehicleState = 'WAITING_AT_STATION';
            this.currentTripQueue = [];
            return true;
        }
        return false;
    }

    getFinancialLedgerSummary() {
        return {
            totalRecordedFares: this.ledger.totalRecordedFares,
            totalTransactions: this.ledger.transactions.length,
            marshalFloats: Object.fromEntries(this.ledger.marshalFloats)
        };
    }

    getQueueStatus() {
        return {
            vehicleState: this.vehicleState,
            passengersInQueue: this.currentTripQueue.length,
            slotsRemaining: this.tripCapacity - this.currentTripQueue.length,
            activeTripsCount: this.activeTrips.length
        };
    }
}

module.exports = TransitService;
