# SmartBag — Test Plan, Procedure & Results
**Test Lead | 7 December 2026 | Bench testing only**

Scope: sensor node (GPS, IMU, ultrasonic, KY-002), gateway (light, microphone, vibration motor, speaker), UART, cloud, backend, E1–E5 and scalability. AI accuracy, reference accuracy and field testing excluded from further execution; functional evidence retained. Normal, edge and failure cases documented. No unexecuted test is marked PASS.

Setup: ESP32 boards; UART 115200, sensor TX19→gateway RX19, sensor RX21←gateway TX21, common ground. USB serial 115200; NETPIE and Wi-Fi; backend HTTPS. Latest supplied source SmartBag_Latest(1).zip has motor GPIO13; runtime excerpts show Pin12, so exact flashed revision is not established. Sensor GPIO23 is KY-002 input, not motor. No rewiring under power unless hardware permits; HC-SR04 echo requires level divider.

| ID | Type / procedure | Acceptance | Observed result / disposition |
|---|---|---|---|
| N01 | Boot sensor; monitor GPS, IMU, ultrasound, KY-002 at 1 Hz | Values or explicit invalid status | PASS functional; GPS outdoor fix 4 satellites; indoor no fix; IMU 250/266 and ultrasound 264/266 historical availability |
| N02 | Observe gateway light and mic | ADC and RMS values | PASS software readings; no calibrated reference |
| N03 | Record 5 s, send WAV, inspect response | WAV saved and HTTP response | Historical HTTP 200, 160044 B recording; later HTTP 502; intermittent backend |
| N04 | Play downloaded WAV | playback completes, audible sound | Software playback 92972 B, 2.9 s; audibility not established |
| N05 | Command vibration motor ON/OFF | physical vibration | GPIO commands logged historically; physical movement unverified; source pin13/runtime pin12 mismatch |
| N06 | Compare same UART sequence on both monitors | received and ACK | PASS 4/4 matching packets; separately 57/57 ACK |
| N07 | Enable simulation, run nodes command | IDs 1,9,10 online | PASS gateway; dashboard identification unverified |
| N08 | Observe NETPIE shadow | cloud receipt | Separate isolated test 5/5 updates; integrated QoS0 sends only |
| E01 | Observe three RTOS tasks and queue | tasks continue during retry | Source and logs support; priorities 2/3/1, queue |
| E02 | Inspect echo/vibration ISR and deferred processing | input captured without busy polling | Source + sensor readings support |
| E03 | Dedicated sleep boot, four cycles | wake after ~10 s; measure current | Four wake cycles passed; current unmeasured, battery model only |
| E04 | Observe lost ACK and queue retry | recovery and queue empty | PASS observed initial packet nine attempts, seven ACKs drained queue; earlier severe failure 145 drops |
| E05 | Inspect duplicate counters | distinguish duplicate from unique | PASS counter evidence: one duplicate, excluded from unique count |
| F01 | Observe missing GPS/IMU/echo data | invalid readings handled; other functions continue | Observed invalid readings and IMU reinitialization; no controlled unplug timing |
| F02 | Switch hotspot off and on | receive UART while offline; buffer and replay | PASS local operation: 50 s observed offline, pending 2→12, reconnect and six replay events; final drain/cloud receipt not verified |
| F03 | Reset gateway offline; compare saved records | pending data survives restart | Historical persistence observed; current controlled verification not performed |
| F04 | Hold sensor EN 10 s; poll nodes; release | node1 offline then online; sims unaffected | Not executed; expected timeout 5 s, recovery planning estimate 15 s |
| F05 | Hold gateway EN 5 s; release; monitor ACK/NETPIE | recover and drain sensor queue | Not executed; planning estimate 30 s after release, network dependent |
| F06 | Remove target from ultrasound; restore | no echo then valid reading | Historical missing echo observed; controlled recovery not performed; nominal estimate 1 s |
| S01 | Inspect HTTPS CA/key and successful historical request | validated TLS and authentication | Partial: CA/key configured in source; HTTP 200 historical; negative test not performed |
| S02 | Send same valid request with invalid key | HTTP 401/403 | Not executed; expected only |
| S03 | Inspect MQTT transport | encrypted authenticated connection | FAIL encryption: log explicitly says original TCP not encrypted |
| S04 | Audit git tracked files and history for secrets | none exposed | Not verified; repository unavailable |
| L01 | Match sensor batch and gateway ACCEPT timestamps | measure observed serial delay | 3 usable readings 44/0/1 ms; one corrupted negative sample excluded |
| L02 | Compare sensor event and dashboard update | measured end-to-end delay | Not measured; model ~2.82 s only |
| U01 | Monitor gateway uptime | continuous operation | 2485 s counter; no reset in shown excerpt |

## Evidence categories
Measured = directly observed log/counter; historical = prior firmware/session; proxy = indirect serial timing; estimated = explicit model; scenario = expected unverified behavior. PASS applies only to the observed acceptance component. Do not substitute scenarios for observations.
