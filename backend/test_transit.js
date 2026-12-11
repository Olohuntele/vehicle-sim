const TransitService = require('./transit_service');
const assert = require('assert');

const forbiddenKeys = new Set([
    'developerShare',
    'developerSharePercent',
    'universityShare',
    'universitySharePercent',
    'financialSplit',
    'developerRetainer',
    'developerRetainerTotal',
    'universityShareTotal'
]);

function assertNoSplitFields(value) {
    if (Array.isArray(value)) {
        value.forEach(assertNoSplitFields);
    } else if (value && typeof value === 'object') {
        Object.entries(value).forEach(([key, child]) => {
            assert(!forbiddenKeys.has(key), `Unexpected field: ${key}`);
            assertNoSplitFields(child);
        });
    }
}

console.log('=== Running Easy Drive Transit Service Tests ===');

const defaultService = new TransitService();
const invalidBooking = defaultService.bookSeat('P_INVALID', 0, 12);
assert.strictEqual(invalidBooking.success, false, 'Invalid station must be rejected');

const firstBooking = defaultService.bookSeat('P_001', 5, 12);
assert.strictEqual(firstBooking.success, true);
assert.strictEqual(firstBooking.dispatchTriggered, true, 'Default capacity dispatches the first booking');
assert.strictEqual(defaultService.vehicleState, 'TRIP_IN_PROGRESS');

const secondBooking = defaultService.bookSeat('P_002', 5, 20);
assert.strictEqual(secondBooking.success, false, 'Bookings during a trip must be rejected');
assert.match(secondBooking.message, /currently on a trip/);

const capacityThreeService = new TransitService({ tripCapacity: 3 });
const capacityFirst = capacityThreeService.bookSeat('P_101', 5, 12);
const capacitySecond = capacityThreeService.bookSeat('P_102', 5, 20);
const capacityThird = capacityThreeService.bookSeat('P_103', 5, 52);
assert.strictEqual(capacityFirst.dispatchTriggered, false);
assert.strictEqual(capacitySecond.dispatchTriggered, false);
assert.strictEqual(capacityThird.dispatchTriggered, true, 'Third booking dispatches at configured capacity');
assert.strictEqual(capacityThreeService.activeTrips[0].passengers.length, 3);

const marshalService = new TransitService({ tripCapacity: 3 });
marshalService.bookSeat('P_MARSHAL', 5, 12);
assert.strictEqual(marshalService.marshalOverride('DISPATCH'), true);
assert.strictEqual(marshalService.vehicleState, 'TRIP_IN_PROGRESS');
assert.strictEqual(marshalService.activeTrips.length, 1);
assert.strictEqual(marshalService.activeTrips[0].passengers.length, 1);
assert.strictEqual(marshalService.marshalOverride('RECALL'), true);
assert.strictEqual(marshalService.vehicleState, 'WAITING_AT_STATION');
assert.strictEqual(marshalService.currentTripQueue.length, 0);

const ledgerService = new TransitService({ tripCapacity: 3 });
ledgerService.bookSeat('P_NO_FARE', 5, 12);
const fareSetByCaller = Date.now();
ledgerService.bookSeat('P_WITH_FARE', 5, 20, 'CASH_PROXY', 'MARSHAL_01', fareSetByCaller);
assert.strictEqual(ledgerService.ledger.transactions[0].fare, null, 'Absent fare is recorded as null');
assert.strictEqual(ledgerService.ledger.transactions[1].fare, fareSetByCaller, 'Caller fare is recorded unchanged');
assert.strictEqual(ledgerService.ledger.totalRecordedFares, fareSetByCaller);
assert.strictEqual(ledgerService.ledger.transactions.length, 2);
assert.strictEqual(ledgerService.ledger.marshalFloats.get('MARSHAL_01'), fareSetByCaller);

[
    invalidBooking,
    firstBooking,
    secondBooking,
    ledgerService.ledger,
    ledgerService.getFinancialLedgerSummary(),
    ledgerService.getQueueStatus(),
    ledgerService.activeTrips
].forEach(assertNoSplitFields);

console.log('PASS invalid station and default-capacity dispatch/rejection');
console.log('PASS configurable capacity and marshal dispatch/recall');
console.log('PASS null and caller-supplied fares in the neutral ledger');
console.log('PASS no revenue-split fields in responses or ledger objects');
console.log('=== All Transit Service Tests Passed Successfully ===');
