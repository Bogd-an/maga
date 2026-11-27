# nRF24L01+ receiver and direction finder

This folder is a self-contained copy of the working PlutoSDR receiver, its
RP2040-Zero test transmitter, and the required Poetry project files. The
experimental `pluto/` and `dual_rx/` implementations are intentionally omitted.

## Radio configuration

| Setting | Default |
|---|---:|
| nRF24 channel | 46 |
| RF frequency | 2446 MHz |
| Air data rate | 250 kbit/s |
| Five-byte address | `e1 f0 f0 f0 f0` |
| Static payload | 22 bytes |
| nRF24 CRC | 16-bit |
| Pluto sample rate | 1.2 MSPS |
| RX antenna spacing | 23 mm |

The receiver gets two synchronized complex IQ streams from PlutoSDR RX1 and
RX2. A valid payload is reported only after the preamble, address, and CRC have
all passed validation.

## End-to-end data flow

```mermaid
flowchart LR
    subgraph Transmitter["RP2040-Zero transmitter"]
        IMU["Synthetic GY-87 sample"]
        PACK["Pack 22-byte payload"]
        NRF_TX["nRF24L01+<br/>channel 46, 250 kbit/s"]
        IMU --> PACK --> NRF_TX
    end

    AIR(("2446 MHz RF"))

    subgraph Receiver["Mac / Python receiver"]
        Pluto["PlutoSDR<br/>RX1 + RX2"]
        IIO["PyADI-IIO / libiio<br/>synchronized IQ"]
        Decode["Streaming nRF24 decoder"]
        CRC{"Preamble, address,<br/>and CRC valid?"}
        Measure["Payload, power,<br/>and bearing"]
        UI["Terminal and local dashboard"]
        Pluto --> IIO --> Decode --> CRC
        CRC -->|yes| Measure --> UI
    end

    NRF_TX --> AIR --> Pluto
```

## Packet processing

Each receiver read returns an aligned RX1/RX2 IQ pair. The streaming decoder
keeps a small overlap between consecutive windows so a packet crossing a
buffer boundary is still considered. The default receive buffer contains 8192
samples per channel and the decode window is 10 ms.

```mermaid
flowchart TD
    IQ["Complex IQ samples"] --> DIFF["Differential product<br/>s[n+1] × conj(s[n])"]
    DIFF --> FREQ["Convert product angle<br/>to instantaneous frequency"]
    FREQ --> ALIGN["Try bit/sample alignments"]
    ALIGN --> AVG["Integrate samples near each bit center"]
    AVG --> THRESH["Estimate threshold from 10th/90th percentiles"]
    THRESH --> POL["Try both bit polarities"]
    POL --> PRE["Find alternating 8-bit preamble"]
    PRE --> ADDR["Match 40-bit address and bit order"]
    ADDR --> PAYLOAD["Read fixed-size payload"]
    PAYLOAD --> CRC{"CRC-16 matches?"}
    CRC -->|yes| DEDUP["Keep packet; remove duplicate detections"]
    CRC -->|no| DROP["Discard candidate"]
```

The decoder computes adjacent-sample products
`s[n+1] * conj(s[n])`; their phase represents the FSK frequency shift. It
integrates several products around each candidate bit center, estimates a
threshold from the 10th and 90th percentiles, and checks both bit polarities.
The frame consists of an 8-bit alternating preamble, a 40-bit address, the
configured static payload, and a 16-bit CRC. The CRC check uses the nRF24
address byte order and payload. Candidates with invalid address or CRC are
discarded.

## Direction estimate

The bearing is derived from the phase difference between the synchronized
channels around the detected packet. A small integer sample skew is searched
and compensated before phase is measured.

```mermaid
flowchart LR
    Pair["Synchronized RX1/RX2 IQ"] --> Skew["Compensate small sample skew"]
    Skew --> Phase["Measure RX phase difference"]
    Phase --> Cal["Subtract broadside calibration offset"]
    Cal --> Angle["Convert phase to broadside-relative bearing"]
    Angle --> Median["Median of recent 5 packet bearings"]
    Median --> Smooth["Dashboard UI smoothing (1.5 s)"]
    Smooth --> Display["3D beam and drone"]
```

For wavelength `λ = c / f` and antenna spacing `d`, the estimator uses:

```text
phase_limit = 2πd / λ
corrected_phase = wrap(phase_difference - calibration_phase)
bearing = asin(-corrected_phase / phase_limit)
```

The baseline must not exceed half a wavelength. At 2446 MHz, half a wavelength
is about 61.3 mm, so a 60 mm baseline is close to the limit. Broadside means
the transmitter is perpendicular to the RX1–RX2 line; positive bearing points
toward RX2. Two antennas cannot tell which of the two opposite sides contains
the transmitter, leaving a 180° ambiguity. Indoor reflections can also skew
the estimate.

The dashboard retains the last valid bearing during packet gaps, fades the
beam instead of hiding it, and eases movement toward new estimates. The
displayed distance is only an RSSI/IQ-level estimate based on manually recorded
calibration points; it is not measured by the phase estimator. GY-87 values
come from the payload. Drone tilt and magnetic heading are approximate; there
is no altitude measurement or calibrated absolute compass heading.

## Source layout

| Path | Purpose |
|---|---|
| `nrf24_receiver.py` | Pluto configuration, packet processing, calibration, CLI, terminal output |
| `nrf24_decoder.py` | IQ demodulation, direction and phase estimates |
| `nrf24_stream.py` | Streaming windows, overlap, and duplicate suppression |
| `nrf24_protocol.py` | Packet format, address matching, and CRC validation |
| `nrf24_dashboard.py` | Local HTTP API, spectrum/packet history, calibration persistence |
| `nrf24_dashboard.html` | Dashboard layout, visualizations, and browser-side smoothing |
| `nrf24_dashboard.webmanifest` | Standalone Safari Web App metadata |
| `run_receiver.sh` | Launches the receiver with the selected Python interpreter |
| `pluto_auto_eth_3.3.py` | Sets Pluto Ethernet to `192.168.3.3` through its serial console |
| `PLUTO+.txt` | Pluto+ hardware, firmware, network, and IIO notes |
| `rp2040/main.py` | MicroPython test transmitter and sample GY-87 payload |
| `rp2040/nrf24l01.py` | MicroPython nRF24L01+ SPI driver |
| `tests/` | Decoder, direction, receiver, dashboard API, and manifest tests |
| `pyproject.toml`, `poetry.lock` | Python constraints and locked dependencies |

The Pluto notes omit the board MAC address, hardware serial number, and
password. Keep device credentials outside Git.

## Install and test with Poetry

Use Python 3.12–3.15 and install the locked dependencies:

```bash
poetry install
poetry run python -m unittest discover -s tests -v
```

The host receiver uses NumPy, PyADI-IIO, and libiio. The separate
`pluto_auto_eth_3.3.py` helper uses pyserial, already included in the Poetry
dependencies. The MicroPython modules `machine`, `micropython`, `utime`, and
`neopixel` are provided by the RP2040 firmware and are not host dependencies.

## Configure Pluto+ Ethernet

Connect the Pluto serial console at 115200 baud. Run the helper and enter the
serial port when prompted:

```bash
poetry run python pluto_auto_eth_3.3.py
```

Alternatively, select a port in the environment:

```bash
PLUTO_SERIAL_PORT=/dev/cu.usbserial-XXXX poetry run python pluto_auto_eth_3.3.py
```

The helper prompts securely for the Pluto root password, then configures
`eth0` as `192.168.3.3/24`. The USB network interface is commonly
`192.168.2.1`; the receiver accepts either address as an IIO URI. See
`PLUTO+.txt` for the board and firmware details. Pluto firmware must expose
both RX channels through libiio.

## Run the receiver

Default USB-network configuration:

```bash
poetry run ./run_receiver.sh
```

For Ethernet, enable broadside calibration, and use a 60 mm antenna baseline:

```bash
poetry run ./run_receiver.sh \
  --gui \
  --uri ip:192.168.3.3 \
  --calibrate-broadside \
  --antenna-spacing-mm 60
```

Keep the transmitter stationary, approximately one metre in front of the
antenna midpoint and broadside to the pair. The receiver first balances RX1
and RX2 gain, then collects phase samples for calibration. Wait for
`Broadside phase calibration` before moving the transmitter. Calibration is
for the current receiver run; the terminal prints gains that can be supplied
on the next run with `--gain-rx1` and `--gain-rx2`.

The GUI is served locally at `http://127.0.0.1:8765/`. In Safari, use
**File → Add to Dock** once to install it as a standalone Web App without
Safari tabs and toolbars. Subsequent launches from the Dock open its
standalone window. Range-calibration points entered in the dashboard are saved
to `nrf24_range_calibration.json`; that runtime-specific file is intentionally
ignored by Git.

Useful receiver options:

| Option | Meaning |
|---|---|
| `--uri` | Pluto IIO URI, e.g. `ip:192.168.3.3` or `ip:192.168.2.1` |
| `--frequency` | Center frequency in Hz; default 2446000000 |
| `--sample-rate` | IQ sample rate; default 1.2 MSPS |
| `--bit-rate` | nRF24 bit rate; default 250 kbit/s |
| `--rx-buffer-size` | Samples per IIO read |
| `--decode-window-ms` | Streaming decode window |
| `--gain`, `--gain-rx1`, `--gain-rx2` | Fixed receiver gain |
| `--payload-format` | `auto`, `raw`, `rp2040`, or `gy87` |
| `--antenna-spacing-mm` | RX1/RX2 center spacing |
| `--calibrate-broadside` | Balance gain and calibrate phase |
| `--phase-calibration-deg` | Apply a known phase offset |
| `--gui`, `--gui-port` | Enable dashboard and select its localhost port |

Stop with `Ctrl+C`.

## RP2040-Zero test transmitter

Copy `rp2040/main.py` and `rp2040/nrf24l01.py` to the RP2040-Zero as
`main.py` and `nrf24l01.py`. The transmitter uses SPI1:

| nRF24L01+ | RP2040-Zero |
|---|---:|
| SCK | GPIO 10 |
| MOSI | GPIO 11 |
| MISO | GPIO 12 |
| CSN | GPIO 13 |
| CE | GPIO 8 |

Power the radio from 3.3 V, not 5 V, and connect ground. The transmitter sends
channel 46, 250 kbit/s, address `e1 f0 f0 f0 f0`, a 16-bit radio CRC, and a
22-byte payload every 10 ms. Auto-ACK is disabled.

The payload is encoded with MicroPython's little-endian struct format
`<hhhhhhhhhHH`: nine signed 16-bit values for acceleration, gyro, and
magnetometer, followed by unsigned 16-bit temperature and pressure. The
receiver's `gy87` formatter scales these integers into human-readable units.
