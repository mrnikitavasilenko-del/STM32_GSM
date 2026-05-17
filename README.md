# STM32 IoT Acoustic Noise Monitor

An embedded IoT system for real-time acoustic noise level monitoring. An **STM32F107** microcontroller samples an electret microphone at 48 kHz, applies an A-weighting filter, computes dBa values, and transmits them via a **SIM800L GSM/GPRS** modem to a cloud backend using **MQTT**. A **Raspberry Pi** backend runs Mosquitto, PostgreSQL, and Grafana in Docker.

---

## System Architecture

```
┌─────────────────────────────────────┐
│  Device (STM32F107 + SIM800L)       │
│                                     │
│  Microphone → ADC (48 kHz, DMA)    │
│           → A-Weighting IIR Filter  │
│           → RMS → dBa               │
│           → MQTT publish (5 s)      │
│                                     │
│  SIM800L ──GPRS──► VPS:1883         │
└─────────────────────────────────────┘
                         │ WireGuard VPN
                         ▼
         ┌───────────────────────────┐
         │  Raspberry Pi (Docker)    │
         │                           │
         │  Mosquitto (broker)       │
         │  Python subscriber        │
         │  PostgreSQL 15            │
         │  Grafana 10               │
         └───────────────────────────┘
```

---

## Features

- **48 kHz audio sampling** via 12-bit ADC + DMA (non-blocking)
- **IEC 61672 A-weighting** — 3-section cascaded biquad IIR filter
- **MQTT 3.1.1** client over raw TCP (Paho Embedded C, no heap allocation)
- **SIM800L GSM/GPRS** modem control via AT commands
- **Self-healing FSM** — automatic reconnection on network or MQTT failure
- **Threshold alerts** — Telegram + email when 1-min average exceeds 80 dBa (GOST 12.1.003-2014)
- **Grafana dashboard** with time-series visualization
- **WireGuard VPN** tunnel between VPS and Raspberry Pi

---

## Hardware

| Component | Part | Notes |
|-----------|------|-------|
| MCU | STM32F107VCTx | ARM Cortex-M3, 72 MHz, 256 KB Flash, 64 KB RAM |
| Modem | SIM800L | Quad-band GSM/GPRS (850/900/1800/1900 MHz) |
| Microphone | Electret condenser | Connected to PA1 (ADC1_IN1), biased via PC12 |
| Power | Li-Ion 3.7 V | Powering SIM800L |

### Pin Assignment

| Signal | MCU Pin | Peripheral |
|--------|---------|------------|
| Mic ADC input | PA1 | ADC1_IN1 |
| Mic VCC enable | PC12 | GPIO output |
| Modem TX | PC10 | UART4 TX |
| Modem RX | PC11 | UART4 RX |

### Clock Tree

External 25 MHz crystal → PLL2 → PLL1 → 72 MHz system clock (dual-PLL cascade, specific to STM32F107 Connectivity Line).

---

## Firmware

### Audio Processing Pipeline

```
ADC samples (48 kHz, DMA) ──► DC offset removal (2048)
    ──► A-Weighting IIR (3 biquad sections)
    ──► RMS over 50 ms window (2400 samples)
    ──► dBa = 20·log₁₀(RMS) + 42.0
    ──► MQTT publish every 5 seconds
```

### A-Weighting Filter

Pre-computed biquad coefficients for 48 kHz sample rate (IEC 61672-1:2013 Class 2 compliant, ±0.5 dB).

### MQTT Configuration

| Parameter | Value |
|-----------|-------|
| Broker | `83.219.249.84:1883` |
| Client ID | `STM32_SIM800L_1` |
| Topic | `sound` |
| QoS | 0 |
| Publish interval | 5 s |
| Keep-alive ping | 30 s |

### Reconnection FSM

```
GPRS Connect → TCP Connect → MQTT Connect → Working
      ▲                                        │
      └────────────── error / timeout ─────────┘
```

---

## Backend (Raspberry Pi)

### Docker Compose Services

| Service | Image | Port | Role |
|---------|-------|------|------|
| mosquitto | eclipse-mosquitto:2 | 1883 | MQTT broker |
| subscriber | Python 3 (custom) | — | MQTT → PostgreSQL bridge |
| postgres | postgres:15-alpine | 5432 | Time-series storage |
| grafana | grafana/grafana:10.x | 3000 | Visualization & alerting |

### Database Schema

```sql
CREATE TABLE measurements (
    id         SERIAL PRIMARY KEY,
    timestamp  TIMESTAMPTZ DEFAULT NOW(),
    level_db   NUMERIC(6,2)
);
CREATE INDEX idx_measurements_timestamp ON measurements (timestamp DESC);
```

### Alerting

- **Trigger:** 1-minute rolling average > 80 dBa
- **Standard:** GOST 12.1.003-2014 (Russian occupational noise limit)
- **Channels:** Telegram Bot API, SMTP email

---

## Build & Flash

### Requirements

- STM32CubeIDE 1.14+
- ARM GCC 12.x (bundled with IDE)

### Build

1. Open `small_stm.ioc` in STM32CubeIDE
2. **Project → Build All** (`Ctrl+B`)
3. Output: `Debug/small_stm.elf`

### Flash

Connect ST-Link and use **Run → Debug** in STM32CubeIDE, or via command line:

```bash
st-flash write Debug/small_stm.bin 0x08000000
```

### APN Configuration

In `main.c`, update the APN for your SIM card operator:

```c
#define APN "internet.mts.ru"   // MTS Russia — change as needed
```

---

## Project Structure

```
small_stm/
├── Core/
│   ├── Inc/
│   │   ├── main.h              # GPIO defines
│   │   └── MQTT*.h             # Paho MQTT headers
│   └── Src/
│       ├── main.c              # Firmware core (~1500 lines)
│       ├── MQTT*.c             # Paho MQTT serialization
│       └── system_stm32f1xx.c # System init
├── Drivers/
│   ├── STM32F1xx_HAL_Driver/  # STM32 HAL
│   └── CMSIS/                 # ARM CMSIS
├── STM32F107VCTX_FLASH.ld     # Linker script
└── small_stm.ioc              # STM32CubeMX config
```

---

## Accuracy

Validated against a certified sound level meter (OCTAVA-110A):

| Level | Error |
|-------|-------|
| 50 dBa | ±1.3 dBa |
| 80 dBa | ±0.2 dBa |
| RMS error | ±0.9 dBa |

---

## Standards

- **GOST 12.1.003-2014** — Russian occupational noise safety (80 dBa limit)
- **IEC 61672-1:2013** — International sound level meter specification
- **MQTT 3.1.1 (OASIS)** — Message protocol

---

## License

MIT
