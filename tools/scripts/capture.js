#!/usr/bin/env node
/**
 * CAN Traffic Capture Script
 *
 * Captures raw CAN data from STM32 sniffer via USB serial and saves to CSV.
 *
 * Usage:
 *   npm install serialport
 *   node capture.js /dev/tty.usbserial-XXXXXXX
 *
 * On macOS: /dev/tty.usbserial-* (FT232RL adapter @ 921600 baud)
 * On Linux: /dev/ttyUSB0
 * On Windows: COM3, COM4, etc.
 */

const { SerialPort } = require('serialport');
const { ReadlineParser } = require('@serialport/parser-readline');
const fs = require('fs');
const path = require('path');

// Command-line arguments
const PORT = process.argv[2];
const OUTPUT_FILE = process.argv[3] || 'uds_capture.csv';

if (!PORT) {
    console.error('Usage: node capture.js <serial_port> [output_file]');
    console.error('');
    console.error('Examples:');
    console.error('  macOS:   node capture.js /dev/tty.usbserial-A50285BI');
    console.error('  Linux:   node capture.js /dev/ttyUSB0');
    console.error('  Windows: node capture.js COM3');
    console.error('');
    process.exit(1);
}

console.log('#========================================');
console.log('#CAN Traffic Capture');
console.log('#========================================');
console.log(`#Serial port: ${PORT}`);
console.log(`#Output file: ${OUTPUT_FILE}`);
console.log('#');
console.log('#Press Ctrl+C to stop');
console.log('#');

// Open serial port
const port = new SerialPort({
    path: PORT,
    baudRate: 921600,
    autoOpen: false
});

// Create line parser
const parser = port.pipe(new ReadlineParser({ delimiter: '\r\n' }));

// Open file for writing
const writeStream = fs.createWriteStream(OUTPUT_FILE, { flags: 'w' });

let lineCount = 0;
let csvHeaderSeen = false;
let captureStartTime = null;

// Open the port
port.open((err) => {
    if (err) {
        console.error('Error opening serial port:', err.message);
        process.exit(1);
    }
    console.log('Serial port opened successfully');
    console.log('Waiting for data...\n');
});

// Handle incoming data
parser.on('data', (line) => {

    // Detect CSV header
    if (line.includes('Timestamp,ID,IDE,Len')) {
        csvHeaderSeen = true;
        captureStartTime = Date.now();
        writeStream.write(line + '\n');
        console.log('\n--- CSV header detected, capturing data ---\n');
        return;
    }

    // Handle comment lines (status/heartbeat messages)
    if (line.startsWith('#')) {
        console.log(line);  // Show on console
        return;  // Don't write to CSV file
    }

    // Only write CSV data lines (skip startup messages)
//    if (csvHeaderSeen && line.match(/^\d+,0x[0-9A-Fa-f]+,/)) {
        writeStream.write(line + '\n');
        lineCount++;

        // Progress indicator every 100 messages
        if (lineCount % 100 === 0) {
            const elapsed = ((Date.now() - captureStartTime) / 1000).toFixed(1);
            const rate = (lineCount / elapsed).toFixed(1);
            console.log(`Captured ${lineCount} messages (${rate} msg/sec)`);
        }
//    } else if (!csvHeaderSeen) {
        // Echo startup messages from STM32
        console.log(line);
//    }
});

// Handle errors
port.on('error', (err) => {
    console.error('Serial port error:', err.message);
    cleanup();
    process.exit(1);
});

// Handle Ctrl+C
process.on('SIGINT', () => {
    console.log('\n\n========================================');
    console.log('Capture stopped by user');
    console.log('========================================');
    cleanup();
});

function cleanup() {
    const elapsed = captureStartTime ? ((Date.now() - captureStartTime) / 1000).toFixed(1) : 0;
    const rate = elapsed > 0 ? (lineCount / elapsed).toFixed(1) : 0;

    console.log(`Total messages: ${lineCount}`);
    console.log(`Capture time: ${elapsed} seconds`);
    console.log(`Average rate: ${rate} msg/sec`);
    console.log(`Saved to: ${OUTPUT_FILE}`);
    console.log('');
    console.log('Next steps:');
    console.log('  1. Analyze with Python: python3 tools/scripts/analyze_dids.py uds_capture.csv');
    console.log('  2. Correlate with HPTuners log to map DIDs to torque values');
    console.log('');

    writeStream.end();
    port.close();
    process.exit(0);
}
