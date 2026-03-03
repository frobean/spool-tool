# Ford PCM Torque Data Interface

**Vehicle**: 2016 Mustang GT 5.0L (Coyote), stock PCM strategy
**Discovery Date**: January 2025
**Validation Date**: January 5, 2026
**Method**: CAN bus sniffing + HPTuners VCM Scanner correlation + autonomous firmware validation

**Status**: ✅ Production-ready - Validated at ~100 Hz sustained rate with autonomous STM32 firmware

---

## Revision History

- **2026-01-05**: Validated autonomous operation, documented complete 0x2C sequence with ISO-TP details, added keepalive requirements, confirmed full memory addresses (0xD000B200/0xD000B304)
- **2025-01**: Initial discovery via HPTuners correlation

---

## Summary

The Ford PCM does not broadcast torque data by default. It must be requested via UDS (Unified Diagnostic Services) using a periodic data request. Once activated, the PCM broadcasts torque values at approximately 100 Hz (every 10ms).

**⚠️ IMPORTANT:** These are **Ford-specific memory-mapped torque values**, NOT standardized OBD-II PIDs. The periodic broadcast uses **dynamically-defined data identifiers (DIDs)** pointing to specific ECU RAM addresses. Values are raw internal calculations and may require scaling to match commercial scan tools.

**Key Parameters:**
- **Request CAN ID**: `0x7E0` (standard OBD-II diagnostic request)
- **Response CAN IDs**: `0x7E8` or `0x242` (Ford uses both), then `0x6A0` (RPM + desired torque) and `0x6A1` (engine torque)
- **Data Types**: Torque = IEEE 754 32-bit float (little-endian), RPM = uint16 (big-endian)
- **Units**: 0x6A0/0x6A1 = raw Nm (convert to lb-ft with 0.73756×; median error 0.09 lb-ft vs VCM)
- **Update Rate**: ~100 Hz (10ms period)
- **Memory Addresses**: 0xD000B200 (desired torque), 0xD000B304 (engine torque)
- **Keepalive Required**: UDS Tester Present (0x3E) every 2 seconds or session times out after ~3-5 seconds

---

## Discovery Process

### Tools Used
- **STM32 Blue Pill** CAN sniffer (500 kbps, PB8/PB9 remapped)
- **HPTuners VCM Scanner** for ground truth torque logging
- **FT232RL** USB-to-TTL adapter for UART data capture
- **Custom sniffer firmware** tools/sniffer/src/sniffer.c
- **Serial logger** Any software capable of connecting to a com port and writing to disk

### Methodology
1. Captured CAN traffic with and without HPTuners active
2. Identified that `0x6A0` and `0x6A1` only appear when HPTuners is logging
3. Correlated CAN frame bytes with HPTuners torque log (10,923 samples)
4. Found bytes 3-6 decode as IEEE 754 float matching torque values
5. Traced backwards to find the UDS request triggering the broadcast

### Correlation Results
```
0x6A0 (desired) vs VCM Desired Brake Torque:
  convert can reading from newton meter to ft lb to compare with VCM scanner logs
0x6A1 (raw) vs VCM Engine Brake Torque:
  convert can reading from newton meter to ft lb to compare with VCM scanner logs
```

The CAN values are raw ECU memory reads. VCM applies unit conversions to match its displayed torque units.

---

## UDS Initialization Sequence

The Ford PCM requires **dynamic data identifier (DID) definitions** before it can broadcast torque data. This uses **UDS Service 0x2C** to create composite DIDs that combine RPM and torque values from different sources.

### Prerequisites

**Enter Extended Diagnostic Session (optional but recommended):**
```
ID:   0x7E0
Data: 0x02 0x10 0x03 0x00 0x00 0x00 0x00 0x00

Expected Response (0x7E8 or 0x242):
Data: 0x02 0x50 0x03 ...
      ^^^^ positive response (0x10 + 0x40 = 0x50)
```

Ford ECUs may respond on either `0x7E8` (standard) or `0x242` (Ford-specific).

### Step 1: Clear Existing DIDs

**Service 0x2C Subfunction 0x03 - clearDynamicallyDefinedDataIdentifier:**
```
ID:   0x7E0
Data: 0x02 0x2C 0x03 0x00 0x00 0x00 0x00 0x00

Expected Response (0x7E8 or 0x242):
Data: 0x02 0x6C 0x03 0x00 ...
      ^^^^ positive response (0x2C + 0x40 = 0x6C)

**Note:** Observed responses pad trailing bytes with `0x00`.
```

### Step 2: Define DID 0xF200 - RPM Source

**Service 0x2C Subfunction 0x01 - defineByIdentifier:**

This copies data from an existing DID (0xF40C = RPM) into our custom DID 0xF200.

**ISO-TP Multi-frame Sequence:**
```
First Frame (0x7E0):
0x10 0x08 0x2C 0x01 0xF2 0x00 0xF4 0x0C
^^^^ ^^^^ ISO-TP: total length = 8 bytes
          ^^^^ 0x2C = DynamicallyDefineDataIdentifier
               ^^^^ 0x01 = defineByIdentifier
                    ^^^^^^^ DID to define = 0xF200
                              ^^^^^^^ Source DID = 0xF40C (RPM)

Wait for Flow Control (0x7E8 or 0x242):
0x30 ...
^^^^ ISO-TP: Continue Send

Consecutive Frame (0x7E0):
0x21 0x01 0x02 0x00 0x00 0x00 0x00 0x00
^^^^ ISO-TP: sequence #1
     ^^^^ Copy byte 1 from source
          ^^^^ Copy 2 bytes total

Expected Response (0x7E8 or 0x242):
0x04 0x6C 0x01 0xF2 0x00 ...
```

**Result:** DID 0xF200 now contains 2 bytes copied from DID 0xF40C (RPM as big-endian uint16).

### Step 3: Append Desired Torque to DID 0xF200

**Service 0x2C Subfunction 0x02 - defineByMemoryAddress:**

This **appends** torque data from ECU RAM to the existing DID 0xF200 (which already has RPM).

**ISO-TP Multi-frame Sequence:**
```
First Frame (0x7E0):
0x10 0x0A 0x2C 0x02 0xF2 0x00 0x14 0xD0
^^^^ ^^^^ ISO-TP: total length = 10 bytes
          ^^^^ 0x2C = DynamicallyDefineDataIdentifier
               ^^^^ 0x02 = defineByMemoryAddress (append mode)
                    ^^^^^^^ DID to append to = 0xF200
                              ^^^^ 0x14 = format (1 byte size, 4 byte address)
                                   ^^^^ Address high byte

Consecutive Frame (0x7E0):
0x21 0x00 0xB2 0x00 0x04 0x00 0x00 0x00
^^^^ ISO-TP: sequence #1
     ^^^^^^^^^^^^ Memory address = 0xD000B200
                    ^^^^ Read 4 bytes (float32)

Expected Response (0x7E8 or 0x242):
0x04 0x6C 0x02 0xF2 0x00 ...
```

**Result:** DID 0xF200 now contains: [RPM (2 bytes) + Desired Torque (4 bytes)]

### Step 4: Define DID 0xF201 - Engine Torque

**Service 0x2C Subfunction 0x02 - defineByMemoryAddress:**

```
First Frame (0x7E0):
0x10 0x0A 0x2C 0x02 0xF2 0x01 0x14 0xD0
                    ^^^^^^^ DID = 0xF201

Consecutive Frame (0x7E0):
0x21 0x00 0xB3 0x04 0x04 0x00 0x00 0x00
     ^^^^^^^^^^^^ Memory address = 0xD000B304
                    ^^^^ Read 4 bytes (float32)

Expected Response (0x7E8 or 0x242):
0x04 0x6C 0x02 0xF2 0x01 ...
```

**Result:** DID 0xF201 contains engine torque (4 bytes, float32).

**Memory Addresses:**
- `0xD000B200`: Desired brake torque (4-byte IEEE 754 float, Nm)
- `0xD000B304`: Engine brake torque (4-byte IEEE 754 float, Nm)

---

## Start Periodic Broadcast

After defining DIDs 0xF200 and 0xF201, request periodic transmission.

### UDS Service 0x2A - ReadDataByPeriodicIdentifier

**CAN Frame:**
```
ID:   0x7E0
DLC:  8
Data: 0x04 0x2A 0x03 0x00 0x01 0x00 0x00 0x00
```

**Byte Breakdown:**
| Byte | Value | Description |
|------|-------|-------------|
| 0    | `0x04` | Single-frame payload length = 4 bytes |
| 1    | `0x2A` | UDS Service ID: ReadDataByPeriodicIdentifier |
| 2    | `0x03` | Transmission mode (periodic, slow rate ~100Hz) |
| 3    | `0x00` | Periodic identifier #1 → references DID 0xF200 (RPM + desired torque) |
| 4    | `0x01` | Periodic identifier #2 → references DID 0xF201 (engine torque) |
| 5-7  | `0x00` | Padding for 8-byte CAN frame |

**Transmission Modes:**
- `0x01` = Send once
- `0x02` = Stop sending
- `0x03` = Slow rate (confirmed working, ~100 Hz)
- `0x04` = Medium rate (untested)
- `0x05` = Fast rate (untested)

### Expected Response

**Acknowledgment Frame (0x7E8 or 0x242):**
```
ID:   0x7E8 or 0x242
Data: 0x01 0x6A 0x00 0x00 0x00 0x00 0x00 0x00
```

| Byte | Value | Description |
|------|-------|-------------|
| 0    | `0x01` | Single-frame payload length = 1 byte |
| 1    | `0x6A` | Positive response (0x2A + 0x40 = 0x6A) |

**Negative Response:**
```
0x03 0x7F 0x2A 0xXX
     ^^^^ Negative Response
          ^^^^ Service that failed
               ^^^^ Reason code (see Error Handling section)
```

**Note:** Some Ford ECUs send `0x7F 0x2A 0x78` (Response Pending) before the final positive response. This is normal - continue waiting.

---

## Torque stream Data Format

After the 0x2A acknowledgment, the PCM begins broadcasting torque data on `0x6A0` and `0x6A1`.

**Important:** These are **raw CAN frames**, NOT UDS/ISO-TP messages. They have no PCI byte - all 8 bytes are pure payload data.

### Broadcast Frame Structure (extended logs)

**CAN IDs:** `0x6A0` (desired brake torque) and `0x6A1` (engine brake torque)

```
Byte:  0     1     2     3     4     5     6     7
Data:  0x00  HH    LL    XX    YY    ZZ    WW    0x??   (0x6A0)
       ^^^   ^^^^^^^     ^^^^^^^^^^^^^^^^^^^^^^^^
       DID   RPM (BE)    DESIRED TORQUE (LE float32)

Byte:  0     1     2     3     4     5     6     7
Data:  0x01  XX    YY    ZZ    WW    0x??  0x??  0x??   (0x6A1)
       ^^^   ^^^^^^^^^^^^^^^^^^^^^^^^
       DID   ENGINE TORQUE (LE float32)
```

**Byte Breakdown:**
| Bytes | Description |
|-------|-------------|
| 0     | `0x00` on `0x6A0`, `0x01` on `0x6A1` - DID identifier |
| 1-2   | `0x6A0` only: RPM (big-endian, `raw * 0.25`) |
| **0x6A0 bytes 3-6** | **Desired brake torque: IEEE 754 float32, little-endian, raw Nm** |
| **0x6A1 bytes 1-4** | **Engine brake torque: IEEE 754 float32, little-endian, raw Nm** |
| 5-7   | Unknown (0x6A1 only) |
| 7     | Unknown (0x6A0 only) |

**Units:** Both torque values are in **Newton-meters (Nm)** as stored in ECU RAM. To compare with HPTuners VCM Scanner or other scan tools displaying lb-ft, apply the standard conversion:

```
torque_lbft = torque_nm × 0.73756
```

**Validation:** Tested against 2,941 synchronized samples - median error 0.09 lb-ft after unit conversion (comparing to HPTuners VCM logs), confirming these are direct Nm readings from Ford's internal torque calculations.

### Decoding RPM Value

As configured above, the periodic stream carries RPM on `0x6A0`.

**Mapping (best correlation):**
- **CAN ID:** `0x6A0`
- **Bytes:** 1-2 (big-endian)
- **Scaling:** `RPM ≈ raw * 0.25` (raw is `uint16_t`)

```c
uint16_t rpm_raw = (uint16_t)((rxData[1] << 8) | rxData[2]);
float rpm = rpm_raw * 0.25f;
```

### Decoding Torque Value

**0x6A0 (Desired Brake Torque) — extract bytes 3-6 in little-endian order:**

```c
uint8_t rxData[8];  // Received CAN frame data

float desired_brake_nm;
memcpy(&desired_brake_nm, &rxData[3], sizeof(float));
float desired_brake_lbft = desired_brake_nm * 0.73756f;
```

**0x6A1 (Engine Brake Torque) — extract bytes 1-4 in little-endian order:**

```c
float engine_raw_nm;
memcpy(&engine_raw_nm, &rxData[1], sizeof(float));

// Convert Nm to lb-ft to match scan tool values
float engine_brake_lbft = engine_raw_nm * 0.73756f;

// OR use raw value if calibrating independently
// float engine_torque_raw = engine_raw;
```

**Example Decoding (0x6A0 desired):**

| Bytes 3-6 (hex) | Binary | Float Value | Torque (lb-ft) |
|-----------------|--------|-------------|----------------|
| `18 46 9C 40` | 0x409C4618 | 4.8828125 | 4.88 |
| `C0 0E A0 40` | 0x40A00EC0 | 5.001953125 | 5.00 |
| `F8 6F AF 40` | 0x40AF6FF8 | 5.48046875 | 5.48 |

---

## Implementation Example (Pseudocode)

### Step 1: Initialize UDS Session (Optional but Recommended)

```c
void init_uds_session(void) {
    // Enter extended diagnostic session
    uint8_t session[8] = {0x02, 0x10, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00};
    can_transmit(0x7E0, session, 8);

    // Wait for response on 0x7E8 or 0x242
    // Expected: [0x02, 0x50, 0x03, ...]
}
```

### Step 2: Define Dynamic DIDs

**Note:** This example shows the conceptual UDS commands. Actual implementation requires ISO-TP multi-frame handling with flow control. See firmware in `tools/sniffer/src/uds.c` for complete implementation.

```c
void define_torque_dids(void) {
    // Clear existing DIDs
    uint8_t clear[8] = {0x02, 0x2C, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00};
    can_transmit(0x7E0, clear, 8);
    // Wait for 0x6C response

    // Define DID 0xF200 = RPM from DID 0xF40C
    // Multi-frame: 0x2C 0x01 0xF200 0xF40C 0x01 0x02
    send_multiframe_uds(...);

    // Append desired torque to DID 0xF200 from RAM 0xD000B200
    // Multi-frame: 0x2C 0x02 0xF200 0x14 0xD000B200 0x04
    send_multiframe_uds(...);

    // Define DID 0xF201 = engine torque from RAM 0xD000B304
    // Multi-frame: 0x2C 0x02 0xF201 0x14 0xD000B304 0x04
    send_multiframe_uds(...);
}
```

### Step 3: Start Periodic Broadcast

```c
void request_torque_broadcast(void) {
    // Request both desired (ID 0x00 → DID 0xF200) and engine (ID 0x01 → DID 0xF201) torque
    uint8_t request[8] = {0x04, 0x2A, 0x03, 0x00, 0x01, 0x00, 0x00, 0x00};
    can_transmit(0x7E0, request, 8);

    // Wait for acknowledgment on 0x7E8 or 0x242
    // Expected: [0x01, 0x6A, ...]
}
```

### Step 4: Receive Torque Data

```c
void process_can_frame(uint32_t can_id, uint8_t *data, uint8_t dlc) {
    if (can_id == 0x6A0 && dlc == 8) {
        // Extract RPM from bytes 1-2 (big-endian uint16)
        uint16_t rpm_raw = (data[1] << 8) | data[2];
        float rpm = rpm_raw * 0.25f;

        // Extract DESIRED brake torque from bytes 3-6 (little-endian float, Nm)
        float desired_nm;
        memcpy(&desired_nm, &data[3], sizeof(float));
        float desired_lbft = desired_nm * 0.73756f;

        printf("RPM: %.2f, Desired torque: %.2f lb-ft\n", rpm, desired_lbft);
    }

    if (can_id == 0x6A1 && dlc == 8) {
        // Extract ENGINE brake torque from bytes 1-4 (little-endian float, Nm)
        float engine_nm;
        memcpy(&engine_nm, &data[1], sizeof(float));
        float engine_lbft = engine_nm * 0.73756f;

        printf("Engine torque: %.2f lb-ft\n", engine_lbft);
    }
}
```

### Step 5: Maintain Session with Keepalive

```c
void send_keepalive(void) {
    // Send tester present every 2 seconds
    uint8_t tester_present[8] = {0x01, 0x3E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    can_transmit(0x7E0, tester_present, 8);
}
```

### Step 6: Stop Broadcast (Optional)

```c
void stop_torque_broadcast(void) {
    // Stop both periodic identifiers
    uint8_t stop_request[8] = {0x04, 0x2A, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00};
    //                                      ^^^
    //                                      0x02 = Stop transmission
    can_transmit(0x7E0, stop_request, 8);
}
```

---

## Error Handling

### Request Rejected (0x7E8 response)

If you receive a negative response:
```
0x7E8: 0x03 0x7F 0x2A 0xXX
              ^^^  ^^^  ^^^
              NR   Svc  Reason
```

**Common rejection codes:**
- `0x11` = Service not supported
- `0x12` = Sub-function not supported
- `0x13` = Incorrect message length
- `0x22` = Conditions not correct (e.g., transmission mode invalid)
- `0x31` = Request out of range

### No Broadcast After Request

If `0x6A0`/`0x6A1` do not appear after a positive response:
1. Verify CAN filters are configured to receive 0x6A0/0x6A1
2. Check if transmission mode `0x03` is supported (try `0x04` or `0x05`)
3. Ensure ECU is in extended diagnostic session (may require `0x10 0x03` first)

---

## Integration Notes

### For Boost Controllers

**Use Case:** Torque-based boost control
**Initialization:** Send full 0x2C sequence on startup, then 0x2A to start periodic broadcast
**Keepalive:** Send UDS Tester Present (0x3E) every 2 seconds to prevent session timeout
**Latency:** ~10ms update rate is sufficient for boost control
**Failsafe:** If no torque data received for >100ms, revert to RPM-based boost map

**Keepalive Example:**
```c
// Send every 2 seconds
uint8_t tester_present[8] = {0x01, 0x3E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
can_transmit(0x7E0, tester_present, 8);
```

Without keepalive, Ford ECUs will stop broadcasting after ~3-5 seconds.

### For Data Logging

**Bandwidth:** ~100 frames/sec = low CAN bus utilization
**Storage:** 4 bytes/sample @ 100Hz = 400 bytes/sec
**Accuracy:** Median error 0.09 lb-ft with Nm→lb-ft conversion - excellent for logging applications
**Compatibility:** Works alongside other UDS requests (0x22, etc.)

---

## Appendix: CAN Sniffer Hardware

**STM32 Blue Pill Configuration:**
- MCU: STM32F103C8T6 (72 MHz, 20KB RAM)
- CAN: 500 kbps, remapped to PB8/PB9 (PA11/PA12 reserved for USB)
- Transceiver: SN65HVD230 (3.3V logic)
- UART: PA9 (TX) @ 921600 baud via FT232RL to laptop
- Power: 5V from FT232RL or vehicle OBD port

**OBD-II Pinout:**
- Pin 6: CAN High (CANH)
- Pin 14: CAN Low (CANL)
- Pin 16: +12V (optional, with voltage regulator)
- Pin 4/5: Ground

---

## References

- ISO 14229-1: Unified Diagnostic Services (UDS)
  - Service 0x2A: ReadDataByPeriodicIdentifier
  - Service 0x2C: DynamicallyDefineDataIdentifier
- SAE J1979: OBD-II diagnostic services

---

## Disclaimer

This information was reverse-engineered from CAN bus observation and is provided for educational and research purposes only.

**IMPORTANT:**
- These are **Ford-specific, undocumented, memory-mapped parameters** - NOT standardized OBD-II
- Memory addresses and scaling factors may vary between Ford ECU models, calibrations, and model years
- The 0.73756× Nm→lb-ft conversion was validated on one specific vehicle/ECU combination
- Always verify compatibility and calibrate against known references for your specific vehicle
- Improper CAN bus communication can trigger DTCs or interfere with vehicle operation
- Reading arbitrary ECU memory addresses may violate vehicle warranties or regulations in some jurisdictions

**Use at your own risk.**
