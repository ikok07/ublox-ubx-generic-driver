# UBX — u-blox UBX Protocol Driver

A generic, portable **C driver** that handles UBX binary protocol framing, checksum verification, message dispatch, and a pooled payload memory system. It is the transport layer used by higher-level GNSS drivers such as [`m10`](https://github.com/ikok07/ublox-m10-generic-driver/tree/main).

---

## Features

- UBX frame construction and checksum (Fletcher CK_A / CK_B) calculation
- Message parsing with checksum verification
- Fixed-size **payload pool** — zero dynamic allocation at runtime
- **Config mode** — suppresses non-ACK messages during configuration sequences
- `CFG-VALSET` config send with optional ACK/NACK wait
- Polled request/response (`UBX_Poll`)
- Filtered `WaitForMessage` with timeout — waits for one of N class/ID pairs
- Raw message send (for pre-built byte arrays, e.g. MGA data)
- Platform-agnostic: all hardware I/O injected via callbacks

---

## Architecture

```
┌─────────────────────────────┐
│      Your Application       │
├─────────────────────────────┤
│     M10 / GNSS driver       │  (uses ubx as transport)
├─────────────────────────────┤
│        UBX driver           │  ← this component
├──────────────┬──────────────┤
│  UART config │  Callbacks   │  UartInit / UartSend / WaitForMsg / …
│  (platform)  │  (platform)  │
└──────────────┴──────────────┘
```

The driver never calls any platform API directly. Everything goes through function pointers stored in `UBX_HandleTypeDef`.

---

## Integration

### 1. Implement the required callbacks

| Callback | Signature | Description |
|----------|-----------|-------------|
| `UartInit` | `uint8_t(uint32_t BaudRate)` | Initialize UART peripheral at given baud rate. Returns 0 on success. |
| `UartSend` | `uint8_t(uint8_t *Payload, uint32_t Size)` | Transmit `Size` bytes. Returns 0 on success. |
| `UartSetBaudRate` | `uint8_t(uint32_t BaudRate)` | Change UART baud rate at runtime. Returns 0 on success. |
| `UartFlush` | `uint8_t()` | Flush the UART RX hardware buffer. |
| `UBXFlush` | `uint8_t()` | Flush the pending UBX message queue (software side). |
| `WaitForMsg` | `uint8_t(UBX_MessageTypeDef *Message, uint32_t TimeoutMs)` | Block until a UBX message arrives or timeout. Returns 0 = message received, 1 = timed out. Must call `UBX_ParseMessage()` internally and write result into `*Message`. |
| `SignalNewMsg` | `uint8_t(UBX_MessageTypeDef *Message, uint32_t TimeoutMs)` | Called by the driver to push a received message to the application queue. Returns 0 = queued, >0 = queue full. |

### 2. Implement the weak platform callbacks

These are declared `__attribute__((weak))` — provide your own definitions:

```c
// Return current tick in milliseconds
uint32_t UBX_GetTickMsCB(void) {
    return your_platform_get_tick_ms();
}

// Optional: platform delay (used in some retry loops)
void UBX_WaitForMsCB(uint32_t Ms) {
    your_platform_delay_ms(Ms);
}
```

### 3. Populate and init the handle

```c
UBX_HandleTypeDef hubx = {
    .UartConfig = {
        .BaudRate       = UBX_BR_115200,
        .UartInit       = my_uart_init,
        .UartSend       = my_uart_send,
        .UartSetBaudRate= my_uart_set_baud,
        .UartFlush      = my_uart_flush,
        .UBXFlush       = my_queue_flush,
    },
    .WaitForMsg   = my_wait_for_msg,
    .SignalNewMsg  = my_signal_new_msg,
};

UBX_UartInit(&hubx);
```

### 4. Feed incoming bytes to the driver

From your UART receive task/ISR, parse the raw frame and notify the driver:

```c
uint8_t raw[8 + UBX_MAX_MSG_PAYLOAD_SIZE];
// ... fill raw from UART ...

UBX_MessageTypeDef msg = {0};
if (UBX_ParseMessage(&hubx, raw, &msg) == UBX_ERROR_OK) {
    UBX_HandleNewMessage(&hubx, &msg);
}
```

---

## Public API

### Initialization

```c
UBX_ErrorTypeDef UBX_UartInit(UBX_HandleTypeDef *hubx);
```

Validates all required callbacks and calls `UartInit()`. Must be called once before any other function.

---

### Sending Messages

```c
// Build and send a UBX frame (fire-and-forget)
UBX_ErrorTypeDef UBX_SendMsg(UBX_HandleTypeDef *hubx, UBX_MessageTypeDef *Message);

// Send a pre-built raw byte array (e.g. exported MGA data)
UBX_ErrorTypeDef UBX_SendMsgRaw(UBX_HandleTypeDef *hubx, uint8_t *MessageRaw);

// Send a configuration message and wait for ACK/NACK
UBX_ErrorTypeDef UBX_SendMsgConfig(UBX_HandleTypeDef *hubx, UBX_MessageTypeDef *Message, uint8_t SkipAck);

// Send a poll request and wait for the matching response
UBX_ErrorTypeDef UBX_Poll(UBX_HandleTypeDef *hubx, UBX_MessageTypeDef *Message, UBX_MessageTypeDef *Output);
```

> **`Output` from `UBX_Poll` must be released with `UBX_ReleaseMessage()` when done.**

---

### Receiving Messages

```c
// Parse a raw UART byte buffer into a UBX message struct
UBX_ErrorTypeDef UBX_ParseMessage(UBX_HandleTypeDef *hubx, uint8_t *MessageRaw, UBX_MessageTypeDef *Message);

// Dispatch a received message (routes to queue or discards based on config mode)
void UBX_HandleNewMessage(UBX_HandleTypeDef *hubx, UBX_MessageTypeDef *Message);

// Block until a message matching one of the provided class/ID filters arrives
UBX_ErrorTypeDef UBX_WaitForMessage(
    UBX_HandleTypeDef    *hubx,
    UBX_MsgFilterTypeDef *Filters,
    uint8_t               FiltersLen,
    uint32_t              TimeoutMs,
    UBX_MessageTypeDef   *Message);
```

---

### Payload Pool

```c
// Allocate a pool slot and attach it to a manually created message
UBX_ErrorTypeDef UBX_AssignMessagePayloadPoolItem(UBX_HandleTypeDef *hubx, UBX_MessageTypeDef *Message);

// Free the pool slot used by a message
UBX_ErrorTypeDef UBX_ReleaseMessage(UBX_HandleTypeDef *hubx, UBX_MessageTypeDef *Message);
```

Pool size and max payload size are compile-time constants in `ubx.h`:

| Constant | Default | Description |
|----------|---------|-------------|
| `UBX_MAX_MSG_PAYLOAD_SIZE` | 1024 | Maximum payload bytes per message |
| `UBX_MSG_PAYLOAD_POOL_SIZE` | 10 | Number of concurrent payload slots |
| `UBX_DEFAULT_TIMEOUT` | 3000 | Default ACK/poll timeout in ms |

---

### Config Mode

```c
void UBX_ToggleConfigMode(UBX_HandleTypeDef *hubx, uint8_t Enabled);
```

When enabled, `UBX_HandleNewMessage()` discards all incoming messages **except** ACK/NACK. This prevents unsolicited periodic messages from interfering with configuration sequences. The `m10` driver enables this automatically around every `CFG-VALSET` call.

---

## Data Structures

### `UBX_HandleTypeDef`
| Field | Type | Description |
|-------|------|-------------|
| `UartConfig` | `UBX_UartConfigTypeDef` | UART callback table + initial baud rate |
| `PayloadPool` | `UBX_PayloadPoolItem[10]` | Static payload memory pool |
| `TxBuffer` | `uint8_t[]` | Scratch buffer for outgoing frames |
| `AllowNonAckMessages` | `uint8_t` | 0 = config mode (ACK/NACK only) |
| `WaitForMsg` | function pointer | Platform blocking receive |
| `SignalNewMsg` | function pointer | Platform message queue push |

### `UBX_MessageTypeDef`
| Field | Type | Description |
|-------|------|-------------|
| `Class` | `uint8_t` | UBX message class |
| `MessageId` | `uint8_t` | UBX message ID |
| `Length` | `uint16_t` | Payload length in bytes |
| `PayloadPoolItem` | pointer | Pointer to allocated pool slot |
| `PayloadPoolItemIdx` | `uint8_t` | Index in the pool (used by release) |
| `Checksum` | `UBX_MsgChecksumTypeDef` | CK_A / CK_B values |

---

## Error Codes (`UBX_ErrorTypeDef`)

| Value | Meaning |
|-------|---------|
| `UBX_ERROR_OK` | Success |
| `UBX_ERROR_TIMEOUT` | Wait/poll timed out |
| `UBX_ERROR_MSG_NULL` | NULL message pointer |
| `UBX_ERROR_PAYLOAD_NULL` | Message has no payload pool item |
| `UBX_ERROR_TX` | UART send failed |
| `UBX_ERROR_PAYLOAD_OVERFLOW` | Payload exceeds `UBX_MAX_MSG_PAYLOAD_SIZE` |
| `UBX_ERROR_CFG_NOACK` | No ACK received for config message |
| `UBX_ERROR_POOL_FULL` | All payload pool slots are in use |
| `UBX_ERROR_POOL_INVALID_IDX` | Pool release with out-of-range index |
| `UBX_ERROR_INVALID_CHECKSUM` | Parsed frame has bad checksum |
| `UBX_ERROR_UART_CB_MISSING` | One or more required UART callbacks are NULL |
| `UBX_ERROR_UART_CONFIG` | `UartInit()` callback returned non-zero |
| `UBX_ERROR_UART_USED` | UART peripheral already in use |
| `UBX_ERROR_UART_PIN` | Invalid UART pin configuration |
| `UBX_ERROR_UART_DRIVER_INSTALL` | UART driver install failed |
| `UBX_ERROR_UART_BAUD_RATE` | Unsupported baud rate |

---

## UBX Frame Format

```
┌────────┬────────┬───────┬────────┬──────────────────┬─────┬─────┐
│  0xB5  │  0x62  │ Class │  ID    │  Length (2 bytes) │  Payload  │ CK_A │ CK_B │
└────────┴────────┴───────┴────────┴──────────────────┴─────┴─────┘
  sync1    sync2                     little-endian
```

Checksum covers bytes from `Class` through the last payload byte (Fletcher algorithm).

---
