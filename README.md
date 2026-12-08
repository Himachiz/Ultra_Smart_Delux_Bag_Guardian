# Ultra Smart Delux Bag Guardian (BAGGUARD)

An ESP32-based smart bag monitoring and voice-verification prototype developed for **Embedded Systems (CEDT), 2026**. BAGGUARD combines distributed sensor acquisition, reliable UART communication, cloud telemetry, GPS geofencing, and server-side speaker and spoken-phrase verification. A browser dashboard provides device monitoring, voice-profile configuration, verification history, and alert-sound selection.

## 1. System architecture

![System architecture](<docs/Smart Bag.drawio.png>)

The sensor node handles time-sensitive acquisition independently of the gateway. The gateway aggregates measurements, manages local outputs, and bridges the embedded system to the cloud and AI backend. NETPIE carries telemetry and commands; audio is sent directly to FastAPI, not through NETPIE or Supabase.

## 2. Repository structure

```text
.
├── README.md
├── sensor_node/
│   └── sensor_node.ino
├── gateway/
│   ├── gateway.ino
│   ├── smartbag_ca.h
│   └── .gitignore
├── backend/
│   ├── main.py          # FastAPI routes, authentication, WebSocket and audio workflow
│   ├── config.py        # Environment variables and application settings
│   ├── schemas.py       # Pydantic request/result models
│   ├── audio_utils.py   # Audio decoding, resampling, WAV conversion and default chime
│   ├── ml_models.py     # Speaker embeddings, speech recognition and phrase matching
│   ├── store.py         # Persistent state, profiles, sound files and audio logs
│   ├── requirements.txt
│   └── .gitignore
├── frontend/
│   └── BAGGUARD_frontend_connected.html
├── docs/
│   └── Smart Bag.drawio.png
└── test/
    ├── 00_README.md
    ├── 01_test_plan_and_results.md
    ├── 02_report_section.md
    ├── 03_metrics.csv
    ├── 04_rubric_and_handoff.md
    ├── 05_evidence_index.md
    └── evidence_*.txt
```

The architecture drawing is available in [docs/Smart Bag.drawio.png](<docs/Smart Bag.drawio.png>). The test directory contains documented procedures, results and serial evidence rather than an automated test suite.

## 3. Hardware and wiring

### Sensor node — ESP32 #1

| Component | Signal | ESP32 GPIO |
|---|---|---:|
| GPS (NEO-6M-compatible module) | GPS TX → ESP32 RX | 27 |
| GPS | GPS RX ← ESP32 TX | 26 |
| MPU-6050 | SDA | 17 |
| MPU-6050 | SCL | 16 |
| HC-SR04 | TRIG | 32 |
| HC-SR04 | ECHO through voltage divider | 33 |
| KY-002 vibration switch | Digital input | 23 |
| Gateway UART | TX | 19 |
| Gateway UART | RX (ACK) | 21 |

### Gateway — ESP32 #2

| Component | Signal | ESP32 GPIO |
|---|---|---:|
| Sensor-node UART | RX | 19 |
| Sensor-node UART | TX (ACK) | 21 |
| INMP441 microphone | SCK | 26 |
| INMP441 microphone | WS | 25 |
| INMP441 microphone | SD | 27 |
| MAX98357A amplifier | BCLK | 16 |
| MAX98357A amplifier | LRC | 17 |
| MAX98357A amplifier | DIN | 4 |
| KY-018 light sensor | Analog input | 34 |
| Vibration motor driver | Active-high control | 13 |

Connect sensor GPIO19 to gateway GPIO19, gateway GPIO21 to sensor GPIO21, and share ground between both boards. The link is bidirectional, **115200 baud, 8N1**. GPS uses a separate UART at 9600 baud; MPU-6050 uses I2C at address `0x68`.

**Electrical precautions:**

- ESP32 GPIO is 3.3 V logic. Use a voltage divider on the 5 V HC-SR04 ECHO output (e.g. 1 kΩ upper and 2 kΩ lower resistor).
- Power MPU-6050, INMP441, KY-002 and KY-018 from 3.3 V. Connect INMP441 L/R to ground for the left channel. Use the appropriate rated supply for the GPS breakout and amplifier.
- Drive the vibration motor through a suitable transistor/MOSFET circuit with a flyback diode; do not power it directly from GPIO13. Verify the transistor pinout and motor current rating.
- Connect the speaker across the amplifier's two speaker outputs, not between an output and ground.
- Use a stable power supply and disconnect power before rewiring. The current source specifies motor GPIO13; some historical logs report GPIO12. Verify the flashed firmware and actual wiring before testing.

## 4. Embedded firmware

### Sensor acquisition

| Sensor | Acquisition | Reported measurements |
|---|---|---|
| GPS | Continuous NMEA parsing | Connection, fix, latitude, longitude, altitude, speed, satellites used/in view |
| MPU-6050 | Every 20 ms (50 Hz) | Mean acceleration and angular velocity, peak acceleration and angular velocity |
| HC-SR04 | Every 100 ms (10 Hz) | Minimum and average distance, valid echo count |
| KY-002 | Interrupt-driven | Vibration event count |
| KY-018 (gateway) | Approximately every second | ADC value and relative light percentage |
| INMP441 (gateway) | I2S, 16 kHz | Microphone level and on-demand recording |

The sensor node checks NMEA checksums, calibrates the IMU gyroscope, retries failed IMU initialization, captures ultrasonic echo timing through interrupts, and aggregates readings into one batch per second. Invalid sensor data is represented through validity flags or missing-reading indicators rather than assuming every measurement is available.

### UART reliability and concurrency

The version 3 protocol uses ASCII packets containing a node identifier, sequence number, grouped sensor measurements and an XOR checksum:

```text
B,<node_id>,<seq>,G,<GPS fields>,I,<IMU fields>,U,<ultrasonic fields>,V,<count>*<checksum>
A,<node_id>,<seq>*<checksum>
```

The sensor firmware separates acquisition, UART transmission and diagnostics into FreeRTOS tasks with priorities 2, 3 and 1. A 120-entry transmission queue decouples acquisition from transmission. The link task waits up to 500 ms for a matching ACK and retries after a 250 ms delay until acknowledged. The gateway validates packets, acknowledges accepted sequences and tracks duplicates and per-node status. The bounded queue means prolonged disconnection can still cause loss of newly generated batches.

The gateway supports physical node identifiers 1–8 and simulated identifiers 9–10. The supplied bench setup uses one physical sensor node; simulated nodes exercise gateway processing without demonstrating a collision-free physical multi-node UART bus. Do not connect multiple push-pull UART transmitters directly together.

### Gateway telemetry and offline operation

The gateway normally publishes NETPIE shadow snapshots every five seconds, with earlier updates possible for state changes. Audio operations can defer publication. Sensor batches are aggregated into reporting windows; the gateway also publishes light, microphone, device and geofence status.

When publication is unavailable, snapshots can be buffered in LittleFS under `/shadowq`, with a limit of 120 records and free-space checks. After reconnection, queued snapshots are replayed in order at approximately one per second when audio is idle. MQTT uses QoS 0, so a successful publish call does not establish cloud receipt. Pending recordings are stored separately under `/rec`, and local playback sounds under `/snd`.

### Geofence and outputs

The gateway locks its home position to the first valid GPS fix and uses a configured 5 m geofence radius. A breach activates the vibration output and triggers a speaker alarm, repeated at five-second intervals when applicable. Returning inside the boundary or resetting/disabling the geofence clears the breach. The alarm uses a locally available WAV file or a generated test tone. Manual vibration commands are automatically limited to approximately two seconds outside a geofence breach.

The vibration motor is a supplementary output, distinct from the KY-002 vibration sensor. AI verification failure triggers **speaker playback**, not the vibration motor. The 5 m GPS threshold is a prototype setting, not a validated positioning guarantee.

### Embedded engineering features

| Area | Implementation |
|---|---|
| E1 — RTOS | Separate sensor, UART and diagnostics tasks; gateway microphone, recording, playback and transfer tasks |
| E2 — Interrupts | Ultrasonic echo and vibration-switch ISRs with deferred processing |
| E3 — Power management | Dedicated boot-time 10-second light-sleep experiment; monitoring paused and external modules remain powered |
| E4 — Reliability | Checksummed UART, ACK/retry, bounded queues, duplicate tracking, persistent cloud spool and replay |
| E5 — Security | HTTPS certificate validation and API-key authentication; configurable MQTT TLS, disabled by default |

## 5. AI voice verification

The AI pipeline runs on the FastAPI server rather than the ESP32.

1. The gateway records up to five seconds of 16 kHz, 16-bit mono PCM WAV audio using the INMP441 microphone. Audio is saved to LittleFS and uploaded to the backend using HTTPS.
2. In enrollment mode (`train=1`), SpeechBrain ECAPA-TDNN extracts a 192-dimensional speaker embedding per clip. The backend averages and L2-normalizes the enrolled embeddings and saves the master vector as a NumPy `.npy` file. The default enrollment target is three clips; the design recommends three to five.
3. In verification mode (`train=0`), ECAPA-TDNN calculates speaker similarity against the selected profile while Faster-Whisper transcribes the audio. Thai and English are supported by the multilingual model and text-matching logic.
4. Speaker verification passes if cosine similarity is at least the configured threshold (default `0.45`). Phrase verification uses normalized text matching, optionally requiring an exact match. An empty target phrase disables the phrase requirement.
5. The final decision is `speaker_match AND word_match`. A successful verification returns JSON and does not trigger an alert WAV. A failed verification normally returns an alert WAV for the gateway to play. Browser tests request JSON instead and receive HTTP 403 for failed verification. An optional Discord webhook sends an unauthorized-verification notification.

The models are loaded lazily and use CUDA when available, otherwise CPU. Default models are `speechbrain/spkrec-ecapa-voxceleb` and multilingual Faster-Whisper `base`. The backend converts audio to 16 kHz mono and converts uploaded alert sounds to ESP32-compatible PCM WAV. This is a prototype biometric workflow; speaker accuracy, spoof resistance and false acceptance/rejection rates have not been validated.

## 6. Setup and installation

### 6.1 Arduino IDE

- Install **esp32 by Espressif Systems**, version 3.x, through Boards Manager.
- Install **PubSubClient** through Library Manager.
- Select **ESP32 Dev Module** for both boards and set Serial Monitor to **115200 baud**.
- For the gateway, select **No OTA (2MB APP/2MB SPIFFS)** as the partition scheme to provide sufficient storage for LittleFS.
- Upload `sensor_node/sensor_node.ino` to the sensor ESP32. Upload `gateway/gateway.ino` to the gateway ESP32 after creating its local configuration file below.

### 6.2 Backend

Use Python 3.10 or newer in a virtual environment. From the repository root:

```bash
cd backend
python -m venv .venv
```

Activate the environment:

```bash
# Linux / macOS
source .venv/bin/activate
# Windows PowerShell (instead)
# .\.venv\Scripts\Activate.ps1

python -m pip install -r requirements.txt
```

Create `backend/.env` locally:

```dotenv
API_KEY=replace-with-a-long-random-secret
ALLOWED_ORIGINS=http://localhost:8080
ENABLE_DOCS=true
SIMILARITY_THRESHOLD=0.45
ECAPA_MODEL_SOURCE=speechbrain/spkrec-ecapa-voxceleb
WHISPER_MODEL_SIZE=base
DISCORD_WEBHOOK_URL=
```

Start the server from `backend/`:

```bash
python -m uvicorn main:app --host 127.0.0.1 --port 8000
```

Test the local API:

```bash
curl -H 'x-api-key: replace-with-a-long-random-secret' http://127.0.0.1:8000/health
```

The first model inference may require downloading pretrained weights. The application automatically creates its runtime directories under `backend/data/` and `backend/pretrained_models/`. For gateway access, deploy the backend behind a reachable HTTPS endpoint with a valid certificate and route `/api/audio` to FastAPI. The local HTTP development endpoint above is for browser/backend testing only; the gateway explicitly rejects non-HTTPS backend URLs. No deployment configuration or live service availability is supplied or verified in this archive.

### 6.3 NETPIE and gateway configuration

Create a NETPIE project and device, obtain its MQTT host, port, client ID and device credentials, and configure the device shadow for the fields emitted by `publishShadow()` in `gateway.ino`. No separate NETPIE schema file is included in this repository.

Create the missing, git-ignored file `gateway/config.h` alongside `gateway.ino`. This template uses the identifiers referenced by the firmware:

```cpp
#pragma once
const char *ssid = "YOUR_2_4_GHZ_WIFI";
const char *password = "YOUR_WIFI_PASSWORD";
const char *mqtt_server = "YOUR_NETPIE_MQTT_HOST";
const int mqtt_port = 1883;
const char *mqtt_Client = "YOUR_NETPIE_CLIENT_ID";
const char *mqtt_username = "YOUR_NETPIE_TOKEN";
const char *mqtt_password = "YOUR_NETPIE_SECRET";
const char *backend_url = "https://YOUR_BACKEND_HOST/api/audio";
const char *backend_pass = "YOUR_BACKEND_API_KEY";

// Enable only with a verified TLS-capable broker and its matching port/CA.
// #define SMARTBAG_MQTT_TLS 1
```

The backend key must match `API_KEY` in `backend/.env`. The included `smartbag_ca.h` supplies a root CA bundle; configure `BACKEND_ROOT_CA` or `NETPIE_ROOT_CA` if a different trusted CA is required. The gateway synchronizes time before HTTPS/TLS operations. MQTT defaults to plaintext TCP (port 1883 in the original configuration); enabling verified TLS requires the correct broker endpoint and port. Do not reuse the gateway's MQTT credentials in a simultaneous MQTT connection.

### 6.4 Browser dashboard

Edit `CONFIG.BASE_URL` in `frontend/BAGGUARD_frontend_connected.html` to point to the intended backend origin (without `/api/audio`). For a local backend, use `http://127.0.0.1:8000`.

From the repository root:

```bash
python -m http.server 8080 --directory frontend
```

Open `http://localhost:8080/BAGGUARD_frontend_connected.html` in a browser. Enter the backend API key and NETPIE Client ID/Token when prompted. Use HTTPS or localhost for browser microphone permissions, and configure backend CORS for the dashboard origin.

The Thai-language dashboard includes:

- **Status:** sensor summary, enrollment/verification mode, voice profile, target phrase and browser microphone verification test.
- **Alerts:** backend enrollment and verification logs with result details.
- **Map:** latest GPS position obtained from NETPIE.
- **Sensors:** recent telemetry and charts using locally accumulated shadow history.
- **Sounds:** WAV upload (frontend limit 5 MB) and selected alert sound configuration.

The dashboard polls active monitoring pages every three seconds and caches NETPIE reads for four seconds. Credentials are kept in browser session storage; telemetry history is kept in local storage (up to 10,000 entries). The browser microphone test is a backend verification test, not a remote ESP32 recording command. The frontend reads NETPIE shadow data directly; the backend does not proxy sensor telemetry.

## 7. Operating the prototype

Use the gateway Serial Monitor at 115200 baud for initial hardware testing. The following commands are also supported in text or corresponding JSON form over MQTT on `@msg/bag/gateway01/cmd` (the gateway also processes supported shadow commands).

| Serial command | Operation |
|---|---|
| `h` | Show help |
| `s` or `status` | Request status |
| `t` | Play test tone |
| `r` / `record start` / `record stop` | Control recording |
| `sound play verified.wav` | Play an existing local WAV |
| `sound stop` / `sound delete verified.wav` | Stop playback / delete local sound |
| `volume 60` | Set playback volume (capped at 80) |
| `v` / `vibration on` / `vibration off` | Test vibration output |
| `g` / `geofence reset` | Set or reset home position |
| `geofence on` / `geofence off` | Enable or disable geofence |
| `l` | List local files |
| `sim on` / `sim off` | Enable or disable simulated nodes 9 and 10 (serial only) |
| `nodes` | Inspect per-node counters (serial only) |

**Suggested integration demonstration:**

1. Boot the sensor node and gateway; verify batches and ACKs appear on both monitors. Confirm distance, IMU, light and GPS status readings.
2. Connect to Wi-Fi and NETPIE; verify shadow updates and dashboard readings.
3. Select enrollment mode in the dashboard. Issue `record start` on the gateway and speak for each of the required clips. Wait for each backend upload before the next recording. Finalize the profile if needed.
4. Select the saved voice profile, target phrase and alert sound. Switch to verification mode.
5. Record a matching speaker and phrase; inspect the verification result. Repeat with a nonmatching phrase or speaker; inspect the returned WAV, playback log and optional Discord notification.
6. Test the speaker and motor independently, then inspect node counters with `sim on` and `nodes`. Disable simulated nodes after the test.

For the isolated sensor-node power experiment, send `s` during the first ten seconds after reset. It enters repeated ten-second light-sleep cycles, separated by a three-second delay. Reset to return to normal monitoring.

## 8. Backend API reference

HTTP application routes require the `x-api-key` header. Most routes have both unprefixed and `/api` aliases; the dashboard uses the latter. `/health` is unprefixed.

| Method | Endpoint | Purpose |
|---|---|---|
| GET | `/health` | Backend health |
| GET | `/api/state` | Current mode and configuration |
| POST/PATCH | `/api/state` | Update enrollment or verification settings |
| GET | `/api/profiles` | List stored voice profiles |
| DELETE | `/api/profiles/{profile_id}` | Remove a profile |
| POST | `/api/enroll/finalize` | Finalize pending enrollment vectors |
| POST | `/api/enroll/reset` | Clear pending enrollment |
| POST | `/api/audio` | Process raw WAV or multipart file upload |
| GET/POST | `/api/sounds` | List or upload alert sounds |
| GET/DELETE | `/api/sounds/{sound_id}` | Retrieve or delete an alert sound |
| GET/DELETE | `/api/logs` | Retrieve or clear audio logs |
| WebSocket | `/api/ws` or `/ws` | Initial state and real-time backend events |

Example enrollment configuration (replace the key and endpoint as needed):

```bash
curl -X PATCH http://127.0.0.1:8000/api/state \
  -H 'x-api-key: YOUR_API_KEY' \
  -H 'Content-Type: application/json' \
  -d '{"train":1,"enroll_profile_id":"owner","enroll_profile_name":"Owner","target_clips":3}'
```

Example audio verification after enrollment:

```bash
curl -X POST 'http://127.0.0.1:8000/api/audio?train=0&profile_id=owner&target_word=hello&response_format=json' \
  -H 'x-api-key: YOUR_API_KEY' \
  -F 'file=@sample.wav'
```

For ESP32-compatible behavior, omit `response_format=json`. Failed verification then returns HTTP 200 with `audio/wav`; successful verification returns JSON. Verification responses include headers such as `X-Verified`, `X-Similarity`, `X-Speaker-Match` and `X-Word-Match`. Invalid authentication returns HTTP 401; an unset server API key causes HTTP 500. WebSocket authentication accepts the header or `api_key` query parameter; the included dashboard currently uses REST polling rather than WebSocket streaming.

## 9. Bench testing and results

The following results come from the supplied [test metric register](test/03_metrics.csv) and [test plan](test/01_test_plan_and_results.md). They represent limited bench observations, including historical runs, rather than newly reproduced tests of this exact repository revision.

| Metric | Observed result | Scope / qualification |
|---|---:|---|
| UART packet delivery ratio | 100% (4/4) | Four matched sequences |
| Eventual ACK success | 100% (61/61) | Observed nonoverlapping packet excerpts |
| First-attempt ACK success | 98.36% (60/61) | Eight retries on one packet |
| UART serial timestamp delay | Mean 15 ms | Three usable observations; proxy, not hardware latency |
| Cloud publish interval | Mean 5.0065 s | Two intervals |
| Gateway uptime | At least 2,485 s | 41 min 25 s uptime counter |
| Node processing | 3 nodes; 7,341 unique packets | One physical node and two simulated nodes |
| Offline buffering | Pending queue 2 → 12 in 50 s | Reconnection and replay observed; final drain not verified |
| Light-sleep duration | Mean 10.000137 s | Four historical wake cycles; current not measured |
| Audio recording | 160,044 bytes | Historical five-second WAV recording |
| Audio playback | 92,972 bytes; 2.9 s | Historical software playback; audibility not established |

Historical ultrasonic and IMU availability were 264/266 and 250/266 batches respectively; these are availability figures, not sensor accuracy. An earlier UART run experienced substantial failures (145 dropped batches out of 266), demonstrating that reliability depends on the operating conditions and firmware revision.

See [test evidence index](test/05_evidence_index.md), [report section](test/02_report_section.md), and [rubric and handoff](test/04_rubric_and_handoff.md) for procedures, limitations and evidence locations.

## 10. Security, limitations and troubleshooting

- **Missing local configuration:** `gateway/config.h` and `backend/.env` are intentionally excluded from this archive. Create them locally; never commit real credentials, webhook URLs, voice vectors or recordings.
- **Transport security:** HTTPS audio upload uses CA validation and an API key. MQTT encryption is optional and is off by default. This is not a fully secured deployment; use verified MQTT TLS and restrict CORS for deployment.
- **Biometric and location privacy:** Obtain consent before recording or enrolling speakers. Protect saved voice embeddings, transcripts, GPS history and keys. The shared API key is not a full multi-user authorization system.
- **UART failures:** Check both data directions, common ground, baud rate and firmware protocol versions. One-way wiring cannot support ACKs. Inspect retry and queue counters.
- **GPS unavailable:** Indoor loss of fix is expected. Verify geofencing outdoors and account for positioning error before relying on a 5 m boundary.
- **Backend errors:** Check HTTPS endpoint, certificate chain, synchronized device time, API key, profile selection and model availability. Historical logs include HTTP 502 errors; successful operation depends on the backend being reachable.
- **No audio or motor movement:** Verify power, amplifier and speaker wiring, GPIO13 motor driver, microphone channel selection and volume. Software output logs alone do not prove physical output.
- **Storage and delivery:** LittleFS and RAM queues are bounded; data can be dropped during prolonged outages or storage exhaustion. QoS 0 replay is not an end-to-end delivery guarantee.
- **Validation scope:** AI accuracy, calibrated sensor accuracy, measured battery current/life, true end-to-end dashboard latency, controlled restart recovery, negative authentication tests and full physical multi-node operation are not established by the supplied evidence. No production-grade anti-theft or biometric-security guarantee is claimed.