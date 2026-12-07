# Rubric alignment and handoff

Official rubric: Embedded System (CEDT) – Final Project 2026, sections 4 and 5. Test Lead manages timeline, plans tests and collects metrics. Report maximum 10 pages for the whole team; insert 02_report_section.md into the test/discussion sections, not the whole evidence pack.

| Rubric | Evidence-based estimate |
|---|---|
| E1 | 2/2 if demonstrated and explained |
| E2 | 2/2 if demonstrated and explained |
| E3 | 1/2; no measured current |
| E4 | 2/2 plausible; ACK/retry and local buffer/replay demonstrated |
| E5 | 1/2 at most; encrypted HTTPS path, MQTT plain, secret audit unverified |
| Scalability | 1/3 established code; 2/3 target if dashboard identifies all three nodes |
| IV Test plan | 3/3 plausible: normal, edge and network failure documented |
| IV Quantitative | 2/4 direct categories (PDR and uptime); +1 variation discretionary; dashboard model not a measured third metric |
| IV Analysis | 2/3 plausible, 3/3 not assured: external architecture comparison plus measured internal targets, no external benchmark |

Indicative section IV: 7–8/10 (assuming 3 plan, 2–3 metrics, 2 analysis); grading not guaranteed. No total project score inferred without other roles' evidence. Estimated latency, battery and recovery are not substitutes for rubric real-data measurements.

## Handoff / GitHub issue log
- TL-01 Test plan and serial evidence — documented.
- TL-02 PDR and timing analysis — documented, small matched sample.
- TL-03 Scalability and offline replay — gateway evidence documented; cloud readback unverified.
- TL-04 Sensor/output functional testing — documented with physical output limitations.
- TL-05 Security — partial; TLS MQTT, negative auth, secrets audit deferred.
- TL-06 Controlled fault and restart — procedures and planning estimates documented; execution deferred.
- TL-07 Report/discussion — ready to integrate; references included.
- TL-08 Final team submission — owner must verify repo URL, member contributions, AI declaration, notification, enclosure/safety, dashboard and actual milestone status.

Timeline: project release 17 Oct; registration 24 Oct; proposal 30 Oct; checkpoint 20 Nov; final presentation and submissions 8 Dec 2026 23:59; grace ends 9 Dec 06:00 (official rubric). Actual milestone completion not independently verified.

Q&A: PDR denominator 4 matched generated sequences; ACK rate 61 observed; repeated measures distinguish serial buffering from hardware latency; QoS0 only confirms sender-side publish; three nodes include two simulated, not physical; battery model uses assumed current; no claims of calibrated sensor or AI accuracy. AI tool declaration draft: ChatGPT assisted firmware review, test design, log analysis and report drafting; team members must verify and explain their own work, add actual names and other tools.
