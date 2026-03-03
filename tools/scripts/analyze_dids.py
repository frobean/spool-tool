#!/usr/bin/env python3
"""
UDS DID Analysis Script

Parses captured CAN traffic to:
1. Extract UDS Service 0x22 (ReadDataByIdentifier) requests
2. Reassemble multi-frame ISO-TP responses
3. Identify DIDs being polled
4. Correlate with HPTuners torque channels

Usage:
    python3 analyze_dids.py uds_capture.csv

Output:
    - Prints discovered DIDs with sample data
    - Generates uds_dids_found.txt summary
"""

import sys
import csv
from collections import defaultdict
from dataclasses import dataclass
from typing import Dict, List, Tuple

@dataclass
class CANMessage:
    timestamp: int
    can_id: int
    data: List[int]

    def __str__(self):
        data_hex = ' '.join(f'{b:02X}' for b in self.data)
        return f"{self.timestamp:8d} ms | 0x{self.can_id:03X} | {data_hex}"

@dataclass
class UDSRequest:
    timestamp: int
    service: int
    did: int

@dataclass
class UDSResponse:
    timestamp: int
    service: int
    did: int
    data: List[int]

class ISOTPReassembler:
    """Reassembles ISO-TP multi-frame messages"""

    def __init__(self):
        self.pending_frames: Dict[int, Dict] = {}  # can_id → {length, data, next_seq}

    def process_message(self, msg: CANMessage) -> List[int] | None:
        """
        Process a CAN message and return complete ISO-TP payload if ready.

        Returns:
            Complete payload (without PCI bytes) or None if incomplete
        """
        if len(msg.data) == 0:
            return None

        pci = msg.data[0]
        frame_type = (pci >> 4) & 0x0F

        # Single Frame (0x0N)
        if frame_type == 0:
            length = pci & 0x0F
            if length == 0 or length > 7:
                return None
            return msg.data[1:1+length]

        # First Frame (0x1N)
        elif frame_type == 1:
            if len(msg.data) < 2:
                return None
            # Length is 12-bit: upper nibble in PCI, lower byte in data[1]
            length = ((pci & 0x0F) << 8) | msg.data[1]
            # First frame contains up to 6 data bytes (data[2:8])
            self.pending_frames[msg.can_id] = {
                'length': length,
                'data': msg.data[2:8],
                'next_seq': 1
            }
            return None  # Incomplete

        # Consecutive Frame (0x2N)
        elif frame_type == 2:
            seq = pci & 0x0F
            if msg.can_id not in self.pending_frames:
                return None  # Orphaned consecutive frame

            pending = self.pending_frames[msg.can_id]

            # Check sequence number
            if seq != pending['next_seq']:
                # Sequence error - discard
                del self.pending_frames[msg.can_id]
                return None

            # Append up to 7 bytes of data
            pending['data'].extend(msg.data[1:8])
            pending['next_seq'] = (seq + 1) & 0x0F  # Wrap at 15

            # Check if complete
            if len(pending['data']) >= pending['length']:
                payload = pending['data'][:pending['length']]
                del self.pending_frames[msg.can_id]
                return payload

            return None  # Still incomplete

        # Flow Control (0x3N) - ignore
        elif frame_type == 3:
            return None

        return None

def parse_uds_request(payload: List[int]) -> UDSRequest | None:
    """Parse UDS request from ISO-TP payload"""
    if len(payload) < 3:
        return None

    service = payload[0]
    if service != 0x22:  # ReadDataByIdentifier
        return None

    did = (payload[1] << 8) | payload[2]
    return UDSRequest(timestamp=0, service=service, did=did)

def parse_uds_response(payload: List[int]) -> UDSResponse | None:
    """Parse UDS response from ISO-TP payload"""
    if len(payload) < 3:
        return None

    service = payload[0]
    if service != 0x62:  # Positive response to 0x22
        return None

    did = (payload[1] << 8) | payload[2]
    data = payload[3:]  # Response data
    return UDSResponse(timestamp=0, service=service, did=did, data=data)

def load_can_messages(csv_file: str) -> List[CANMessage]:
    """Load CAN messages from CSV file"""
    messages = []

    with open(csv_file, 'r') as f:
        reader = csv.reader(f)
        for row in reader:
            # Skip header and empty lines
            if not row or row[0] == 'Timestamp' or row[0].startswith('#'):
                continue

            try:
                # Auto-detect base (supports both decimal and 0x hex formats)
                timestamp = int(row[0], 0)
                can_id = int(row[1], 0)

                # Check if IDE column exists (new format)
                if len(row) > 3 and row[2] in ('0', '1'):
                    # New format: Timestamp,ID,IDE,Len,B0-B7
                    ide = int(row[2])
                    length = int(row[3], 0)
                    data = [int(row[i], 0) for i in range(4, min(12, len(row)))]

                    # Filter out extended frames for OBD2/UDS analysis
                    if ide == 1:
                        continue  # Skip extended frames (OBD2 uses standard IDs)
                else:
                    # Old format: Timestamp,ID,Len,B0-B7
                    length = int(row[2], 0)
                    data = [int(row[i], 0) for i in range(3, min(11, len(row)))]

                # Trim to actual length
                data = data[:length]

                messages.append(CANMessage(timestamp, can_id, data))

            except (ValueError, IndexError):
                continue

    return messages

def analyze_uds_traffic(messages: List[CANMessage]):
    """Analyze CAN messages for UDS traffic"""

    reassembler = ISOTPReassembler()

    # Common Ford UDS CAN IDs
    REQUEST_IDS = [0x7E0, 0x7DF]  # Physical PCM, Functional
    RESPONSE_IDS = [0x7E8]  # PCM response

    requests: List[Tuple[int, UDSRequest]] = []  # (timestamp, request)
    responses: List[Tuple[int, UDSResponse]] = []  # (timestamp, response)

    print("Parsing ISO-TP frames...")
    for msg in messages:
        # Process ISO-TP reassembly
        payload = reassembler.process_message(msg)
        if payload is None:
            continue

        # Parse UDS requests
        if msg.can_id in REQUEST_IDS:
            req = parse_uds_request(payload)
            if req:
                req.timestamp = msg.timestamp
                requests.append((msg.timestamp, req))

        # Parse UDS responses
        elif msg.can_id in RESPONSE_IDS:
            resp = parse_uds_response(payload)
            if resp:
                resp.timestamp = msg.timestamp
                responses.append((msg.timestamp, resp))

    print(f"Found {len(requests)} UDS requests")
    print(f"Found {len(responses)} UDS responses")
    print()

    # Group responses by DID
    did_data: Dict[int, List[List[int]]] = defaultdict(list)
    for timestamp, resp in responses:
        did_data[resp.did].append(resp.data)

    # Print discovered DIDs
    print("=" * 60)
    print("DISCOVERED DIDs")
    print("=" * 60)
    print()

    for did in sorted(did_data.keys()):
        samples = did_data[did]
        print(f"DID 0x{did:04X}:")
        print(f"  Count: {len(samples)} responses")
        print(f"  Data length: {len(samples[0])} bytes")
        print(f"  Sample values:")

        # Show first 5 unique values
        unique_samples = []
        seen = set()
        for sample in samples:
            key = tuple(sample)
            if key not in seen:
                seen.add(key)
                unique_samples.append(sample)
                if len(unique_samples) >= 5:
                    break

        for sample in unique_samples:
            hex_str = ' '.join(f'{b:02X}' for b in sample)

            # Try to decode as 16-bit signed integer (common for torque)
            if len(sample) >= 2:
                value_u16 = (sample[0] << 8) | sample[1]
                value_s16 = value_u16 if value_u16 < 32768 else value_u16 - 65536
                print(f"    {hex_str}  →  {value_s16:6d} (signed) / {value_u16:5d} (unsigned)")
            else:
                print(f"    {hex_str}")
        print()

    # Save summary to file
    with open('uds_dids_found.txt', 'w') as f:
        f.write("UDS DIDs Found in Capture\n")
        f.write("=" * 60 + "\n\n")

        for did in sorted(did_data.keys()):
            samples = did_data[did]
            f.write(f"DID 0x{did:04X}\n")
            f.write(f"  Count: {len(samples)}\n")
            f.write(f"  Data length: {len(samples[0])} bytes\n")
            f.write(f"  Sample: {' '.join(f'{b:02X}' for b in samples[0])}\n")
            f.write("\n")

    print("=" * 60)
    print(f"Summary saved to: uds_dids_found.txt")
    print()
    print("Next steps:")
    print("  1. Correlate DIDs with HPTuners log")
    print("  2. Look for:")
    print("     - Delivered/Desired Torque (likely 16-bit signed, 0-400 lb·ft)")
    print("     - Engine Brake Torque (HPTuners channel 19057)")
    print("     - RPM (for validation)")
    print("  3. Test polling these DIDs at 20-30 Hz")
    print()

if __name__ == '__main__':
    if len(sys.argv) < 2:
        print("Usage: python3 analyze_dids.py <capture_csv_file>")
        sys.exit(1)

    csv_file = sys.argv[1]
    print(f"Loading CAN messages from {csv_file}...")
    messages = load_can_messages(csv_file)
    print(f"Loaded {len(messages)} CAN messages")
    print()

    analyze_uds_traffic(messages)
