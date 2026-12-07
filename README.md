# Smart Bag v2: setup guide

```
v2/
├── sensor_node/sensor_node.ino     upload to ESP32 #1 (sensor node)
├── gateway_node/gateway_node.ino   upload to ESP32 #2 (gateway), fill in SETTINGS first
├── control_panel/index.html        test app (open in Chrome/Edge), stands in for the mobile app
├── README.md                       this file: wiring, cloud setup, first tests
└── HANDOFF.md                      for the mobile app developer
```

The old sketches in `../gateway`, `../sensor`, `../gps_component` and `../vibrator_component` are untouched.

---

## 1. How it fits together

```
 SENSOR NODE (ESP32 #1)                  GATEWAY (ESP32 #2)                       CLOUD
 GPS, MPU-6050, HC-SR04, KY-002          INMP441 mic, KY-018 light,
                                         vibrator, MAX98357A + speaker
        │  1 grouped batch / second            │
        └──── wire: GPIO19 ──► GPIO19 ─────────┤
                                               │  Wi-Fi
                                               ├── NETPIE ── sensor data every 5 s (shadow)
                                               │           ◄─ commands (record / sound / volume)
                                               └── Supabase Storage
                                                     recordings/  ◄─ gateway uploads WAV
                                                     sounds/      ─► gateway downloads WAV
```

* **NETPIE** carries small live messages: sensor values and commands.
* **Supabase** stores files: recordings and sound clips. NETPIE can't store files.
* The vibrator buzzes for 1 second when the sensor node stops sending (wire unplugged, board off).

---

## 2. Wiring

All GPIO numbers below are the **GPIO numbers** printed on the board (D23 = GPIO23, RX2 = GPIO16, TX2 = GPIO17).

**Golden rules**
1. **No GPIO pin may ever get 5 V.** The HC-SR04 echo goes through a voltage divider. The KY-002 and KY-018 are powered from **3V3**, not 5 V.
2. All GNDs are connected together, **including a GND wire between the two ESP32s**.
3. "VIN" on the ESP32 = the 5 V coming from USB. "3V3" = the board's 3.3 V output.

### 2.1 Sensor node (ESP32 #1)

Fill in the **Wire color** column with the jumper colors you actually used, so you can check a wire at a glance later.

| Part | Part pin | → ESP32 #1 | Wire color | Notes |
|---|---|---|---|---|
| **GY-GPS6MV2** (NEO-6M) | VCC | VIN (5 V) | | module has its own 3.3 V regulator |
| | GND | GND | | |
| | TX | **GPIO27** (D27) | | GPS talks → ESP32 listens |
| | RX | **GPIO26** (D26) | | |
| **MPU-6050** (GY-521) | VCC | 3V3 | | |
| | GND | GND | | |
| | SCL | **GPIO16** (RX2) | | |
| | SDA | **GPIO17** (TX2) | | |
| | XDA, XCL, AD0, INT | not connected | — | |
| **HC-SR04** | VCC | VIN (5 V) | | needs 5 V |
| | GND | GND | | |
| | TRIG | **GPIO32** (D32) | | 3.3 V trigger is fine |
| | ECHO | **through divider** → **GPIO33** (D33) | | ECHO outputs 5 V, see below |
| **KY-002** (shake switch) | S | **GPIO23** (D23) | | |
| | middle pin (+) | **3V3** | | NOT 5 V |
| | − | GND | | |
| **Link to gateway** | GPIO19 (D19) | → gateway **GPIO19** | | data wire |
| | GND | → gateway **GND** | | required |

On this board the RX2/TX2 pins are free for the MPU-6050 because the link to the gateway uses GPIO19 instead of the default Serial2 pins.

**HC-SR04 echo voltage divider** (three 220 Ω resistors, red-red-brown-gold):

```
 HC-SR04 ECHO ──[220Ω]──┬──► ESP32 GPIO33
                        │
                     [220Ω]
                        │
                     [220Ω]
                        │
                       GND
```
5 V × (440 / 660) ≈ **3.3 V**. Any three resistors of the *same* value (220 Ω to 10 kΩ) work.

### 2.2 Gateway (ESP32 #2)

| Part | Part pin | → ESP32 #2 | Wire color | Notes |
|---|---|---|---|---|
| **INMP441** mic | VDD | 3V3 | | |
| | GND | GND | | |
| | SCK | **GPIO26** (D26) | | |
| | WS | **GPIO25** (D25) | | |
| | SD | **GPIO27** (D27) | | |
| | L/R | **GND** | | selects left channel (required, don't leave floating) |
| **MAX98357A** amp | VIN | VIN (5 V) | | |
| | GND | GND | | |
| | BCLK | **GPIO16** (RX2) | | |
| | LRC | **GPIO17** (TX2) | | |
| | DIN | **GPIO4** (D4) | | |
| | GAIN | not connected | — | 9 dB default |
| | SD | not connected | — | has internal pull-up = on |
| | + / − (speaker side) | speaker's 2 wires | | **never** connect a speaker wire to GND |
| **KY-018** light | S | **GPIO34** (D34) | | analog input |
| | middle pin (+) | **3V3** | | NOT 5 V |
| | − | GND | | |
| **Vibrator** (2N7000 gate) | via 220 Ω | **GPIO13** (D13) | | full circuit below |
| | 2N7000 source | GND | | |
| | motor + / diode stripe | 3V3 | | |
| **Link from sensor node** | GPIO19 (D19) | ← sensor **GPIO19** | | |
| | GND | ← sensor **GND** | | |

GPIO21 on the gateway is reserved by the code as the link's unused "send" pin. Leave it empty.

**Vibration motor driver.** Your transistor is a **2N7000** (N-channel MOSFET). Hold it with the **flat side facing you, legs down**. The legs are, left to right: **S**ource, **G**ate, **D**rain.

```
   3V3 ──────────┬──────────────┐
                 │              │
           motor red wire    1N4007 diode
              (motor)        stripe ↑ toward 3V3
           motor other wire     │
                 │              │
                 ├──────────────┘
                 │
           2N7000 DRAIN  (right leg)
           2N7000 GATE   (middle leg) ──[220Ω]── GPIO13
           2N7000 SOURCE (left leg)  ── GND
```
* Diode: black body with a grey stripe (1N4007). The **stripe end goes to 3V3**, the other end to the motor/drain junction. It absorbs the voltage kick when the motor switches off.
* The coin motor runs on 3 V, so 3V3 is correct. Don't use VIN (5 V).
* Optional: a 10 kΩ resistor from GATE to GND keeps the motor 100% off while the ESP32 boots. Add one if you ever see a twitch at power-on.

### 2.3 Power
* Plug each ESP32 into the laptop's USB. That's all.
* If the **gateway resets when a sound plays**, the laptop USB port can't supply enough current. Lower the volume, lower `MAX_VOLUME` in the settings, or power the gateway from a phone charger (2 A).
* Keep the **mic wires short and away from the motor and the amplifier**, or the recordings will pick up buzz.

### 2.4 Pins deliberately NOT used
GPIO 0, 2, 5, 12 and 15 can stop the board from booting or flashing if something pulls them the wrong way. GPIO 6–11 belong to the flash chip. None of them are used.

---

## 3. Arduino IDE setup (once)

1. **Boards Manager**: install **esp32 by Espressif Systems**, version 3.x (you have 3.3.11).
2. **Library Manager**: install **PubSubClient** by Nick O'Leary (already installed).
3. For **both** boards: Tools › Board › **ESP32 Dev Module**. Serial Monitor at **115200** baud.
4. For the **gateway only**: Tools › Partition Scheme › **No OTA (2MB APP/2MB SPIFFS)**.
   Without it, device storage drops from about 1.9 MB to 1.4 MB, and the Serial Monitor prints a warning.
5. If an upload is stuck at `Connecting.....`, hold the **BOOT** button on the board until it starts.

---

## 4. NETPIE setup

1. Log in at **https://portal.netpie.io**.
2. **Create a Project** (e.g. `bag`).
3. **Create a device** for the gateway. Copy its **Client ID, Token, Secret** into the gateway's SETTINGS block.
4. **Schema:** under the gateway device, open **Schema** and paste `netpie_schema.json`. It lists every field the gateway sends (anything not listed is dropped) and keeps 7 days of history for the main readings.
5. Optional: open **Shadow** to watch the data arrive every 5 seconds.

The control panel uses the **same gateway Client ID + Token** (leave "Gateway alias" empty). That's safe because the panel only makes short REST requests.
> ⚠ NETPIE allows **one MQTT connection per login**. Never open an MQTT connection with the gateway's login anywhere else, or the gateway gets kicked off.

---

## 5. Supabase setup

1. Sign up at **https://supabase.com** and click **New project**.
   * Name: `bag`. Region: closest to you (e.g. Singapore). Choose a database password and keep it somewhere safe; the code doesn't need it.
2. Left menu › **Storage** › **New bucket**, twice:
   * `recordings`, **Private** (leave "Public bucket" off)
   * `sounds`, **Private**
3. Left menu › **SQL Editor** › New query. Paste this and press **Run**:

```sql
-- Prototype access rules: the gateway and the control panel use the public
-- (publishable/anon) key. The app developer should tighten these later (HANDOFF.md).
create policy "bag read"   on storage.objects for select to anon using      (bucket_id in ('recordings','sounds'));
create policy "bag upload" on storage.objects for insert to anon with check (bucket_id in ('recordings','sounds'));
create policy "bag update" on storage.objects for update to anon using      (bucket_id in ('recordings','sounds'));
create policy "bag delete" on storage.objects for delete to anon using      (bucket_id in ('recordings','sounds'));
```
4. **Project Settings › API Keys**. Copy:
   * **Project URL** (`https://xxxx.supabase.co`) → `SUPABASE_URL`
   * **Publishable key** (`sb_publishable_...`), or on older projects the **anon public** key (`eyJ...`) → `SUPABASE_KEY`
   * ⛔ Never use the **secret** or **service_role** key on the device or in the app.

---

## 6. Filling in the gateway settings

The top of `gateway_node.ino`:

```cpp
const char *WIFI_SSID     = "...";   // your Wi-Fi name (2.4 GHz only - ESP32 can't do 5 GHz)
const char *WIFI_PASSWORD = "...";
const char *NETPIE_CLIENT_ID = "..."; // gateway device (step 4.4)
const char *NETPIE_TOKEN     = "...";
const char *NETPIE_SECRET    = "...";
const char *SUPABASE_URL = "...";     // step 5.4
const char *SUPABASE_KEY = "...";
```
Anything left as `"..."` is simply skipped. The board still runs offline, which is handy for the first tests below.
**Before sharing the code with anyone, change these back to `"..."`.**

You type these in yourself. Don't paste passwords or keys into chats.

---

## 7. First power-up: test one step at a time

| # | Do | Expect (Serial Monitor, 115200) |
|---|---|---|
| 1 | Upload `sensor_node`. Keep it still for 1 s. | Every second: `--- batch #N ---` with GPS / IMU / Ultrasonic / Vibration lines. Wave a hand over the HC-SR04 and tap the KY-002. |
| 2 | Upload `gateway_node` with all settings still `"..."`. | `Microphone: ready`, `Storage: ~1900 KB`, help text. |
| 3 | Gateway Serial Monitor: type **`t`** | 1 s beep from the speaker |
| 4 | Type **`v`** | motor buzzes 1 s |
| 5 | Type **`r`**, talk, type **`r`** again, then **`l`** | a `/rec/gateway01_....wav` file is listed (waiting for upload) |
| 6 | Connect the link wire + GND | summary shows `Sensor node: ok` |
| 7 | Unplug the sensor node | after 5 s the motor buzzes once and `sensor_node disconnected` appears |
| 8 | Fill in Wi-Fi + NETPIE, upload again | `NETPIE connected`. The NETPIE portal › gateway › Shadow fills in. |
| 9 | Fill in Supabase, upload again | the recording from step 5 uploads by itself and shows up in Supabase › Storage › recordings |
| 10 | Open `control_panel/index.html` in Chrome/Edge, fill in Settings (or copy `config.example.js` to `config.js`) | live tiles update every 5 s. Record / upload sound / play all work. |

GPS note: the first fix needs **open sky** and can take 1–5 minutes from a cold start. Indoors it usually stays at "searching", which is normal. The LED on the GPS module blinks once it has a fix.

---

## 8. Troubleshooting

| Symptom | Fix |
|---|---|
| Gateway says `Sensor node: NOT connected` | Check sensor GPIO19 → gateway GPIO19 **and GND ↔ GND**. Both boards use 115200. |
| `GPS: no data` | GPS TX → GPIO27 (not RX). Power on VIN. Try swapping the GPIO26/27 wires. |
| `IMU: not found` | SDA → GPIO17 (TX2), SCL → GPIO16 (RX2), VCC on 3V3. Check for a loose jumper. |
| Ultrasonic always `no echo` | Check the divider, and that VCC is on VIN (5 V). The object must be 2–400 cm away. |
| Shake count never changes | KY-002 on 3V3, S → GPIO23. Tap it firmly. |
| Light % goes the wrong way | Set `LIGHT_INVERTED = false`. |
| No beep on `t` | BCLK/LRC/DIN = 16/17/4, amp VIN on 5 V, speaker on the amp's +/− outputs. |
| Gateway resets when sound plays | Power problem. Lower volume / `MAX_VOLUME`, or use a phone charger. |
| Recordings very quiet / distorted | Raise / lower `MIC_GAIN`. |
| `NETPIE connect failed (state 5)` | Wrong Client ID / Token / Secret, or the same device is already connected elsewhere. |
| `upload_failed_http_400/403` | The bucket name isn't exactly `recordings`, the policies (step 5.3) didn't run, or the key is wrong. |
| `bad_wav_format` | Sounds must be WAV 16-bit PCM. Upload through the control panel, which converts automatically. |
| `storage_full` | Delete sounds (`sound delete name`) or let pending recordings upload. |
| Control panel: "shadow read failed 401/403" | Wrong Client ID / Token. Use the gateway's, and leave "Gateway alias" empty. |
| Control panel tiles stay "-" | The panel is reading a different device's shadow: use the gateway's Client ID + Token, alias empty. |
| Control panel says "Failed to fetch" | Open it in Chrome/Edge (not a preview pane), or serve it with `python -m http.server`. |
| Control panel: requests blocked (CORS) in the browser | Serve the folder instead of double-clicking: run `python -m http.server` inside `control_panel/`, then open http://localhost:8000 |

---

## 9. Limits and security notes
* Recording: max **30 s** each (`MAX_RECORD_SECONDS`), 16 kHz mono. Recordings are saved to flash first, then uploaded, and deleted from the device once the upload succeeds. If Wi-Fi is down, they wait and retry.
* Sounds: about **1.9 MB** total device storage, shared with recordings waiting to upload. At 16 kHz mono that's about 25–30 s of clips.
* The gateway uses HTTPS but doesn't check Supabase's certificate (`setInsecure`). That's fine for a prototype; a production device should pin the certificate.
* The Supabase rules above let anyone who has the publishable key read and delete files in those two buckets. Fine while it's only you. Before real users, follow the security section in `HANDOFF.md`.