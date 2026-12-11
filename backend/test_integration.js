/**
 * Easy Drive: End-to-End System Integration Test
 * Simulates student QR bookings and ESP32 vehicle polling against backend/server.js.
 */

const http = require('http');
const assert = require('assert');
const app = require('./server');

const PORT = 3001; // Test port
const server = http.createServer(app);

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

function makeRequest(method, requestPath, data = null) {
    return new Promise((resolve, reject) => {
        const body = data === null ? '' : JSON.stringify(data);
        const req = http.request({
            hostname: 'localhost',
            port: PORT,
            path: requestPath,
            method,
            headers: {
                'Content-Type': 'application/json',
                'Content-Length': Buffer.byteLength(body)
            }
        }, (res) => {
            let responseBody = '';
            res.on('data', chunk => responseBody += chunk);
            res.on('end', () => {
                try {
                    resolve({ statusCode: res.statusCode, data: JSON.parse(responseBody) });
                } catch (error) {
                    reject(error);
                }
            });
        });
        req.on('error', reject);
        req.setTimeout(5000, () => req.destroy(new Error(`Request timeout for ${method} ${requestPath}`)));
        if (body) req.write(body);
        req.end();
    });
}

async function runIntegrationTests() {
    const stations = await makeRequest('GET', '/api/stations');
    assert.strictEqual(stations.statusCode, 200);
    assert.strictEqual(stations.data.stations.length, 52);

    const missingFields = await makeRequest('POST', '/api/book', { passengerId: 'STUDENT_MISSING' });
    assert.strictEqual(missingFields.statusCode, 400);
    assert.strictEqual(missingFields.data.success, false);

    const invalidStation = await makeRequest('POST', '/api/book', {
        passengerId: 'STUDENT_INVALID',
        origin: 0,
        destination: 12
    });
    assert.strictEqual(invalidStation.data.success, false);

    const firstBooking = await makeRequest('POST', '/api/book', {
        passengerId: 'STUDENT_01',
        origin: 5,
        destination: 12
    });
    assert.strictEqual(firstBooking.data.success, true);
    assert.strictEqual(firstBooking.data.dispatchTriggered, true);

    const secondBooking = await makeRequest('POST', '/api/book', {
        passengerId: 'STUDENT_02',
        origin: 5,
        destination: 20
    });
    assert.strictEqual(secondBooking.data.success, false);
    assert.match(secondBooking.data.message, /currently on a trip/);

    const espPoll = await makeRequest('GET', '/api/vehicle/dispatch-status');
    assert.strictEqual(espPoll.data.dispatched, true);
    assert.strictEqual(espPoll.data.trip.passengers.length, 1);

    const emptyEspPoll = await makeRequest('GET', '/api/vehicle/dispatch-status');
    assert.strictEqual(emptyEspPoll.data.dispatched, false);

    const ledger = await makeRequest('GET', '/api/financial/ledger');
    assert.strictEqual(ledger.data.ledger.totalRecordedFares, 0);
    assert.strictEqual(ledger.data.ledger.totalTransactions, 1);

    [
        firstBooking.data,
        secondBooking.data,
        espPoll.data,
        ledger.data
    ].forEach(assertNoSplitFields);

    console.log('PASS stations and missing-field HTTP validation');
    console.log('PASS invalid station and default-capacity booking dispatch/rejection');
    console.log('PASS ESP32 dispatch polling and fare-less ledger response');
    console.log('PASS no revenue-split fields in API responses');
}

server.listen(PORT, async () => {
    console.log(`[TEST] Integration test server started on port ${PORT}`);
    try {
        await runIntegrationTests();
        console.log('=== ALL END-TO-END INTEGRATION TESTS PASSED SUCCESSFULLY ===');
    } catch (error) {
        console.error('Integration test failed:', error);
        process.exitCode = 1;
    } finally {
        server.close();
    }
});
