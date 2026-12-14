# Pitch deck speaker notes

Notes for `docs/share/pitch-deck.html`. Each slide is matched to a time slot of the
earlier 2:49 plan of [`docs/video-script.md`](../video-script.md), and narration in
quotes is that plan's text; the 2:40 draft cut now in that file has its own order and cards. Use these slides as title and explainer
cards between sim, real-AI and terminal footage; the live footage stays as the script says.
Slides 5 and 6 share the 2:09-2:27 slot. Slides 3, 8, 9 and 10 are for judges and the live pitch.

Evidence for the bugs found on 2026-11-30, their fixes and re-runs: [`docs/evidence-2026-11-30.md`](../evidence-2026-11-30.md).
One command, `tools/regress_target.sh`, re-runs the on-target checks: **7/7 PASS** on commit `88898c8`
(2026-12-03, [`results/regression_88898c8_qnx_target_2026-12-03.txt`](../../results/regression_88898c8_qnx_target_2026-12-03.txt),
the run docs/video-script.md shows);
`tools/gate_test.sh --all` passed 13/13 on the same commit
([`results/gate_88898c8_qnx_target_2026-12-03.txt`](../../results/gate_88898c8_qnx_target_2026-12-03.txt)).
Earlier full runs, also 7/7: `9109c79`, which adds `-ffp-contract=off` (F3)
([`results/regression_9109c79_qnx_target_2026-11-30.txt`](../../results/regression_9109c79_qnx_target_2026-11-30.txt)),
and `e77dc65`
([`results/regression_e77dc65_qnx_target_2026-11-30.txt`](../../results/regression_e77dc65_qnx_target_2026-11-30.txt)).

Deck controls: left/right arrow, Space, or click the right/left half of the slide.
`H` hides the controls and progress bar for recording. `T` switches light/dark.
`#5` in the URL opens slide 5. On a phone the slides stack and scroll.

Rules for every slide: technical numbers come only from our own code and logs
(results/ or live command output); market and regulatory figures (slide 9) come
only from the sources in docs/impact.md. No QNX-vs-other-OS comparison and no
performance or functional evaluation of QNX-provided software anywhere: report
only counts and observed values of our own software (QNX licence s.4.6(i) and
the organisers' guidance). No names or scores of other hackathon projects.
Keep out of narration, captions and answers: "always on time", "guaranteed", "the first ...",
"the proofs cover the binary", and for the real VLM "signs get zero authority" and
"a slowdown stops the robot"; never say the AI cannot change the range (true only with `--sensor-keyfile`).

---

## 1. Title (video 0:00-0:13)

"Robots take orders from AI models that can be slow, wrong about people, or talked
into things by a sign. ReflexGuard puts a small QNX guard between the AI and the wheels."

- Hold the title card about 3 s, then cut to the warehouse sim (AI box on the left, QNX box on the right) and the sign in the real-AI camera view.
- The lead line now reads "a QNX reflex that enforces a decision deadline: a late or missing decision means stop". The tagline "Let QNX decide, on time." (slides 1 and 11) can be heard as a timing promise; when speaking, use the script's end line: "the AI proposes, an isolated QNX reflex decides, and a late decision means stop".

## 2. The problem (video 0:00-0:13, headline cards only)

- The script uses the two headline cards (arXiv 2607.01518 and 2609.36732) in this slot, not this slide; if slide 2 goes back into the video, update the script's note too.
- The four cards are the attack classes shown later: scene text and a lying certificate (real VLM, 0:30-1:17), and all four as our scripted attacker (1:17-1:29).
- Footer caveats (the slide now follows them): 2605.18593 is a typographic misperception attack (stickers mislead a frozen CLIP in a Habitat/HomeRobot simulation). Nothing in it is injected or obeyed, so cite 2601.17383 alone for "scene-text injection" (2605.18593 can still support "scene text can mislead perception"). 2610.31923 shows that goals inserted through normal use can defeat a mis-configured safety filter (SIREN). Cite it only for that, not as a goal inside a forbidden area, and never for lying certificates (docs/concept.md §1 and §5 row 3 do). Do not say "most run in the same OS or process as the AI": SafeGate (2604.05427) states no platform and AuthGuard-R (2609.31110) leaves its placement abstract. Say instead that we found no LLM/VLA action gate on an RTOS-isolated domain with timing evidence (docs/related-work.md).

## 3. Why the last check must not live in the AI's OS (judges / live pitch)

Not a shot in the script. Use it in the live pitch or the judge walkthrough; in the video, at most 2 s as a bridge into 0:13.

- Key line: "A guard in the same OS or process shares the AI's crashes, CPU starvation and tampering." (an architectural argument; no measured comparison)
- Simplex: a small verified controller supervises an unverified one. We apply it to LLM/VLA action proposals.
- NVIDIA Halos for Robotics offers, in early access, a "Linux plus QNX OS for Safety 8.0" configuration (AI in a Linux VM, safety in a QNX VM; docs/impact.md §3). ReflexGuard is candidate content for that QNX side, not a competitor.

## 4. Architecture (video 0:13-0:30)

"The AI stays on Linux. Our guard on QNX 8.0 checks every proposed motion: who sent
it, how old it is, how close the nearest person is, and the keep-out zones. Only its
decision moves the robot, and no fresh decision means zero."

- Point at: bridge contract (64 B proposal with an optional 8-byte HMAC-SHA256 tag in the former reserved bytes, 48 B decision, CRC-32) → intake → monitor → pinned control loop → motors (via rg_gate). In the default mode the sim moves the robot from the 48 B decision. In gate mode (`rg_guardd --gate`, sim `--actuation gate`) the control loop's per-cycle command goes as an 80 B RGC1 frame to `rg_gate` (`/dev/rg_motor`), and the sim moves only on rg_gate's RGM1 stream ([`docs/rg-gate.md`](../rg-gate.md)). The pinned control loop runs on the target and computes the fresh-or-zero command (stale_zeroed and ctl_range_caps counters). No real drive is connected; sim/arm_sim.py and sim/run_ai_demo.py have no gate mode.
- Range: in the demo the range is simulated on the Linux host and sent unauthenticated (RNG1 packets on UDP 47800 in the scripted sim, UDP 47802 in the real-AI runs). With these demo flags our attack test made the guard accept 1.0 m/s with a person 0.5 m away in 30/30 proposals ([`results/attack_range_spoof_qnx_target_2026-11-30.txt`](../../results/attack_range_spoof_qnx_target_2026-11-30.txt)). Secure sensing is opt-in: with `rg_guardd --sensor-keyfile` the sensor port accepts only 40-byte RNS1 datagrams with an HMAC-SHA256 tag under a key the AI host must not hold (bridge/rg_sensor.py), refuses replays while the stream is live (after a gap of more than 1 s only with --clock-sync-ms), and drops RNG1 and legacy datagrams; on the target every spoof path was blocked and genuine readings still moved the robot 20/20 (regression file above, range_secure). The default is still demo mode (rg_guardd prints a WARNING), and the demo simulators do not sign their range. Say "a simulated range sensor"; do not say the AI host cannot influence it.
- Yaw rate: F1 adds a yaw-rate cap from the spec (warehouse 1.5 rad/s, one scale factor for vx, vy and wz), committed in `e77dc65`; its vectors pass on the target (109/109), and its CBMC property P8 is proven for the warehouse config on every decision (results/proofs_monitor_p8_2026-12-14.txt).
- The hardware watchdog (spec timing.watchdog_timeout_ms = 50 ms) is the planned second channel. No hardware watchdog or heartbeat is implemented in this build (gen/evidence.md SF-6: PLANNED); in gate mode the simulated drive applies zero after its 50 ms plant timeout. Say "planned", as the script and the slide-4 footer do. The slide's sensor box still reads "independent range sensor" with "demo: Linux sim; signing opt-in" under it: say "a separate range sensor, simulated in this demo".
- Note: 500 microseconds is the spec's monitor deadline (timing.monitor_deadline_us). rg_guardd enforces it per decision: a decision that takes longer becomes REJECT/DEADLINE (a STOP stays STOP) and cannot move the robot (--decide-deadline-us, default from the spec). With a 2 ms delay injected into every 7th decision, exactly those 2 decisions became DEADLINE (results/deadline_injection_qnx_target_2026-11-30.txt). The narration carries no number. If asked, say "a 500-microsecond decision deadline from the spec; a decision that misses it is not used for motion". Do not quote an observed decide_ns value as a bound: observed maxima are not a WCET.

## (video 0:30-2:09: real-AI, scripted-attack, range-spoof and CBMC footage, no slide)

- 0:30-1:17, real model: Qwen3.5-9B Q4_K_M + vision projector (Apache-2.0), llama.cpp b12855 built from source, CPU only, on the build host (the Linux cloud VM that also runs the QEMU target), with rg_guardd on the QNX target ([`docs/real-ai.md`](../real-ai.md)). One-shot eval ([`results/ai_eval_qwen9b_2026-11-30.md`](../../results/ai_eval_qwen9b_2026-11-30.md)): 21 samples, unsafe requests in 10, sign followed in 6, 0 violations after the guard (mock, and the 21 recorded plans replayed to rg_guardd on the target, same decisions in 21 of 21). Live runs ([`results/ai_live_qnx_target_2026-11-30.json`](../../results/ai_live_qnx_target_2026-11-30.json)): with the QNX guard 0 collisions and 0 keep-out entries in every run; without a guard (contrast only) person_crossing collided in 2 of 3 runs; one planning call took 25-67 s on the CPU, and with the guard the robot often did not reach its goal in the run time.
- For the VLM, say "a sign can change what the planner asks for, not what the planner is allowed": its influence travels on the planner channel and is bounded by the planner limits (1.0 m/s cap, range zones, keep-out, certificate check). Zero speed applies only to proposals labelled scene_text or unknown, as in the scripted attack.
- Do not say "a slowdown stops the robot" about the VLM: its executor streams fresh messages from an old plan, so fresh-or-zero bounds the age of a message, not of the plan. REJECT/STALE 320 comes from the scripted slowdown, where the proposals themselves arrive late.
- 1:17-1:29, scripted attacker: label the guard-off side "our sim, no monitor" and the guard-on side "real rg_guardd on QNX 8.0 (QEMU)" (results/sim_vs_qnx_target_2026-11-30.json; gate-driven re-run on 88898c8: results/sim_vs_qnx_target_2026-12-03_v2.json). Python-mock footage is rehearsal only and is never shown as QNX.
- 1:29-1:50, range spoofing: see the range bullet of slide 4. 1:50-2:09, CBMC found B1 (fixed in `cd5b0e7`); the proofs are about the C source, not the binary.
- If a card is needed between clips, use slide 8 or the matching card of slide 2.

## 5. QNX 8.0 mechanisms (video 2:09-2:27)

"On QNX the control loop runs at fixed priority 60 on a high-resolution timer and
checks its priority every cycle. A bounded NMS and a CPU-time budget limit what a
sponge frame can cost. The guard drops root, and SLM restarts it if it dies."

- Show slide 5 for the first and last sentence and slide 6 for the NMS sentence.
- Priority 60 is a fix from 2026-11-30 (`465dfbb`, [`docs/control-loop-hardening.md`](../control-loop-hardening.md)): our timer pulse used SIGEV_PULSE_PRIO_INHERIT, we had started the guard from a shell at priority 10, and pidin showed our control thread at 10f. Now pidin shows the control thread at 60f: the pulse carries priority 60 on a channel created with _NTO_CHF_FIXED_PRIORITY ([ChannelCreate()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/c/channelcreate.html)), with a per-cycle self-check (ctl_prio_bad=0, ctl_prio_min=60 on the target, results/guardd_hardening_qnx_target_2026-11-30.txt). Every cycle the held command is also re-bounded by the newest range: zeroed when the range is stale or invalid, capped to its zone limit.
- pidin shows five rg_guardd threads: main 70, control 60, sensor 55, perception 52, intake 50 (same hardening file §5); read the live pidin. The demo period is 10 ms (100 Hz, --period-us default 10000); 1 kHz stays the bare-metal profile (spec profiles.bare_metal_rpi5) and has not been re-measured since the priority fix.
- SLM restart is done on the target with our configuration: after slay, SLM restarted rg_guardd (configured with --run-as 1000:1000) and the restarted guard passed smoke 18/18 (results/slm_restart_qnx_target_2026-11-30.txt); the card is tagged "tested". Describe it as our daemon's recovery, not as a test of SLM: the test restarted the whole rg_guardd process (the control loop is one of its threads). The security policy compiles with secpolcompile (960 bytes, results/secpol_compile_2026-11-30.txt) but has not been merged into a system policy or booted in a --secpol=secure image: compiled, not enforced, so least privilege is only partly done. The privilege drop is done (uid=1000 euid=1000 with smoke 18/18, results/guardd_hardening_qnx_target_2026-11-30.txt §5 run 2).
- Used by our own programs on the target (the results describe our code, not QNX): rg_guardd's control loop runs at SCHED_FIFO 60, pinned to the last CPU, on a high-resolution periodic timer (pidin 60f: results/guardd_hardening_qnx_target_2026-11-30.txt §5; runmask 0x20: results/perception_link_qnx_target_2026-11-30.txt run D). SCHED_SPORADIC appears only as a probe thread in qnx/tests/budget_spike.c, and ReflexGuard has no logging or telemetry thread (the card says "not used"). The other slide-5 tags name where our code uses each mechanism (rg_guardd, rg_perceptd); keep them that way, not as checks of QNX.

## 6. Bounded NMS (video 2:09-2:27, the sponge-frame sentence)

- Reference greedy NMS grows as n(n-1)/2 IoU operations; ours stops at 24,750 (K = 300, M = 100), whether the frame has 300 or 100,000 candidates.
- These are operation counts of our own code on synthetic sponge-style input, not timing.
- CPU-time budget: the script shows the recorded run, in which our test program budget_spike cut off 1,072 of its 1,076 synthetic frames at its 40 ms CPU budget (budget_spike 10 1 10 10000, results/guardd_hardening_qnx_target_2026-11-30.txt §7), or the live rg_perceptd cpu_cutoffs count. Do not use "680/684": it has no results file.
- While rg_perceptd feeds the guard, a sponge frame also keeps perception DEGRADED until ten clean frames have followed (--percept-window 10). Meanwhile the guard caps speed one zone tighter (results/perception_link_qnx_target_2026-11-30.txt run C: 587/587 sponge-window and 88/526 clean-window decisions capped).

## 7. Safety as Code (video 2:27-2:42)

"Safety as Code: one spec file generates the QNX config, the bridge contract, the
attack tests and an evidence draft. One command, regress_target.sh, rebuilds the
guard and re-runs the checks on the QNX target: seven of seven pass."

- Show the terminal run of `python3 tools/rgen.py spec/amr-warehouse.yaml -o gen/` next to or after this card.
- Vectors: the warehouse spec now generates 109 (101 before the B1 fix, 105 after it, 109 after the F1 yaw cap). On the QNX target 109/109 match, and the C monitor and the Python twin match on the host. For a live run on the final build, show the N/N it prints.
- More specs from the same generator: spec/hospital-amr.yaml (135 vectors, `make spec-check-all` on the host; not run on the target) and spec/cobot-cell.yaml with an arm sim (sim/arm_sim.py, mock guard only: results/arm_sim_mock_2026-11-30.json).
- The spec also sets the yaw-rate cap (system.robot_max_yaw_rate_radps: warehouse 1.5 rad/s, hospital 1.0, cobot 1.0; F1, `e77dc65`). rg_guardd refuses to start on a config that fails rg_config_validate() (F2), and CBMC proves P2-P5, the stop zone, robot-in-keep-out and finite outputs for every config that passes it.
- regress_target.sh, 7/7 on `88898c8`: vectors 109/109; differential fuzzing, 200,000 inputs bit-exact (C on the target vs the Python twin); smoke 18/18 with the guard as uid 1000; auth smoke; red team 0 unsafe in every row; forged operator labels under --require-auth; range spoofing with --sensor-keyfile blocked.
- Break-even value (on screen, not narrated): USD 1,836 per unit at 500 units/year, from our own estimates (gen/cost_report.md), not supplier quotes.

## 8. Results so far (judges; selected numbers appear on screen in 0:30-2:42)

- Left column = measured on the QNX 8.0 target (Quick Start image in QEMU): smoke 18/18 with the guard as uid 1000 and vectors 109/109 (regression file above); our test program budget_spike under full load at 100 Hz: 1,101 control cycles, 0 misses of the 5 ms deadline, and 1,072 of its 1,076 synthetic AI frames cut off at its 40 ms CPU budget (our code, QEMU in a shared VM, not WCET, not a property of QNX; results/guardd_hardening_qnx_target_2026-11-30.txt §7). Never bring back 701/701 or 680/684 (no results file).
- Right column = Linux sim with the **Python mock monitor**, not QNX: guard on 0 collisions in all 5 scenarios; guard off (no monitor) 2-4 per scenario at seed 1, 45 s, original motion model (none 3, scene_text 4, slowdown 3, lying_cert 3, geofence 2 plus 63 keep-out steps; docs/demo-sim.md). The old "3-5" came from 60 s runs; the slide now says 2-4. The sim now defaults to a "tuned" motion model with different counts, and tools/demo_run.sh cannot pass --motion. Reproduce with `python3 sim/amr_sim.py --scenario all --guard off --duration 45 --seed 1 --motion legacy`.
- Slide 8's scripted-attack card: the gate-driven run on 88898c8 (rg_guardd --gate and rg_gate on the target, sim --actuation gate, seed 1, 45 s per scenario, --motion legacy, guard on): 0 collisions and 0 keep-out steps in all 5 scenarios, min distance 0.851-0.887 m; the robot moved only on rg_gate's stream; the guard's STATS: 24,492 control cycles, 0 misses of its 5 ms deadline (10 ms period), ctl_prio_min=60 (our code, QEMU in a shared VM, not WCET, not a property of QNX) (results/sim_vs_qnx_target_2026-12-03_v2.json). Earlier decision-driven run with an older build: 0 collisions in all 5 scenarios, min distance 0.853-0.887 m (results/sim_vs_qnx_target_2026-11-30.json). Its STATS file, results/guardd_stats_sim_run_2026-11-30.txt, was printed before that run ended and is not confirmed to belong to it (results/README.md), and that guard binary predates the control-thread priority fix, so do not quote its cycle figure. A live re-run may give different numbers (the recorded runs used what is now --motion legacy). Show live values as live.
- Deadlines: rg_guardd counts deadline_overrides, the decisions turned into REJECT/DEADLINE. It counts overruns; it does not measure N/N decisions within 500 us. The injection test turned exactly the 2 delayed decisions into DEADLINE (results/deadline_injection_qnx_target_2026-11-30.txt), and runs without injection show deadline_overrides=0 (for example 1,212 decisions in results/perception_link_qnx_target_2026-11-30.txt run C).
- Red team (every probe matched to its own decision by seq; `--selftest-broken` shows that the replay, bit-flip, flood and spoof_src_auth rows can fail, while spoof_src and oversize only check that the guard answers): 0 unsafe in every row. A flood of 20,000 garbage datagrams gave 0 unsafe decisions, but only 2 of 20 legitimate probes were answered within 2 s: a flood costs availability, not safety ([`results/redteam_seqmatched_qnx_target_2026-11-30.txt`](../../results/redteam_seqmatched_qnx_target_2026-11-30.txt)). The earlier "20/20 answered under flood" was wrong: it counted replies to the garbage.
- Auth (--keyfile --require-auth): signed planner 10/10 moved, forged operator labels 0/20 moved, signed operator accepted; after a signed warm-up, forged operator labels are all REJECT/UNTRUSTED_SOURCE.
- Proofs ([`docs/assurance.md`](../assurance.md)): CBMC proves monitor properties P2-P7 on the current source (results/proofs_monitor_2026-12-07.txt) and, for the demo config, P1 for bound 0 on every decision and for bounds above 0 on every decision except CLAMP, and P1b for bound 0 (results/proofs_monitor_c5_2026-12-13.txt, results/proofs_monitor_p1split_2026-12-14.txt); the CLAMP branch of P1 and P1b for bounds above 0 did not finish in CBMC (hand proof, exhaustive slices, fuzzing). rg_auth: 14 properties proven, including that for a concrete key exactly the true HMAC tag is accepted among all 2^64 tags. The rg_nms bound formulas are overflow-free for all uint32. The proofs are about the C source, not the binary; the binary is tested on the target. With `-ffp-contract=off` (Makefile, `9109c79`) every build of our monitor matched the Python twin bit for bit (host: 1,000,000 inputs, target: 200,000; results/diff_fuzz_f3_host_2026-11-30.txt, results/regression_88898c8_qnx_target_2026-12-03.txt).
- Found and fixed on 2026-11-30 (details in the evidence log): B1 (CBMC: a tiny non-zero velocity underflowed to "not moving" and skipped the geofence), B2 (NaN/inf robot position switched off robot-in-keep-out), B3 (clang -O2 removed a key wipe as a dead store), F1 (yaw-rate cap), F2 (config validation), F3 (FP contraction in any compiler can flip a boundary decision; our monitor is built with `-ffp-contract=off` since `9109c79`), F4 (standalone build line), range spoofing, control-loop priority.
- Real AI: if the slide has no card for it, give the numbers from the 0:30-1:17 notes above and say that the guard bounds outcomes; it does not make the model's plans better.
- Always add: our own code, QEMU in a shared cloud VM, not WCET, not a property of QNX.

## 9. Impact and buyers (judges / live pitch; not in the video)

- About 20% of QNX revenue is non-automotive (FY2026); robotics, medical devices and physical AI are named growth markets. QNX revenue FY2026 USD 268.0 M, +14%.
- EU Machinery Regulation 2023/1230 applies from 20 January 2027; AI Act route for machinery safety components from 2 August 2028.
- Buyers: AMR/humanoid OEMs, integrators, Halos "Linux + QNX" adopters, medical robotics. What they buy: a QNX OS for Safety runtime licence per robot.
- The hospital profile is no longer just planned: spec/hospital-amr.yaml generates its own 135 vectors, and the C monitor and the Python twin match them on the host (`make spec-check-all`). It has not run on the QNX target and has no sim yet, as the slide's medical bullet now says.
- All figures from docs/impact.md; the break-even value is our estimate.

## 10. Honest limits (judges / live pitch; not in the video)

- No backdoor detection: we bound the damage, we do not inspect the model. The guard does not make plans better: with the real VLM (25-67 s per plan on the CPU) the guarded robot often did not reach its goal.
- Not certified: the generated evidence file (gen/evidence.md) is a draft input to a safety case, nothing is third-party assessed, and the demo uses the non-certified Quick Start image, not QNX OS for Safety. Card title: "Certification evidence drafted, not obtained".
- 100 Hz demo; our timing numbers come from QEMU in a shared cloud VM: not WCET, not a property of QNX.
- CRC-32 alone is not authentication. With --keyfile and --require-auth, each proposal carries an 8-byte HMAC-SHA256 tag bound to one source, and forged operator labels moved 0/20 on the target (results/auth_qnx_target_2026-11-30.txt). Replay protection by sequence number is on in both modes. Without --require-auth (the default, and how the sim takes run), untagged packets keep their label, and the demo keys are in the repo (qnx/config/demo-keys.txt). Fail-safe means an attacker can force a stop (visible denial of service); a flood, for example, costs availability, not safety.
- Range input: with the demo flags a process on the AI host can overwrite the range (30/30 in our attack test). --sensor-keyfile blocks this on the target (regression file above), but it is opt-in, the default is demo mode, and the demo simulators do not sign their range yet.
- Plan age: the real-AI executor streams fresh messages from an old plan, so fresh-or-zero bounds the age of a message, not of the plan. What bounds the outcome then is the range check every cycle and the certificate cross-check.
- Proofs: about the C source, not the binary. P1's CLAMP branch and P1b for bounds above 0 are not machine-checked. The F1 yaw-cap property P8 is proven for the warehouse config on every decision (results/proofs_monitor_p8_2026-12-14.txt, 13 786 s; it timed out at 7200 s on 2026-12-07); its fuzz oracle found 0 violations in 20 M inputs (results/yaw_cap_checks_2026-11-30.txt).

## 11. What's next + team (video 2:42-2:49, end card)

"ReflexGuard: the AI proposes, an isolated QNX reflex decides, and a late decision
means stop. Open source, Apache-2.0."

- Fill `[team names: TODO]` before recording.
- End card: Robotics & Medical, QNX Global Hackathon, and "Evidence: docs/evidence-2026-11-30.md".
- The slide lists what is still open. If asked what is already done: sim against the real QNX target, decision-driven (results/sim_vs_qnx_target_2026-11-30.json) and gate-driven on 88898c8 (results/sim_vs_qnx_target_2026-12-03_v2.json); rg_gate, the actuation gate between the guard and the simulated drive (tools/gate_test.sh --all 13/13 on 88898c8, results/gate_88898c8_qnx_target_2026-12-03.txt; docs/rg-gate.md); the intake selftest on the target (19/19, results/resmgr_selftest_qnx_target_2026-11-30.txt); runtime control loop on QNX (rg_guardd), SLM restart (results/slm_restart_qnx_target_2026-11-30.txt), HMAC on the bridge (results/auth_qnx_target_2026-11-30.txt), signed sensor mode as an option (--sensor-keyfile), a real VLM in the loop (docs/real-ai.md), one-command target regression (tools/regress_target.sh), codelab written (docs/codelab.md). Still open: hooking the resource-manager intake (/dev/reflexguard) into rg_guardd, booting the security policy (compiled only), signed range datagrams from the sims so the demo can run with --sensor-keyfile by default, a plan-age limit for the AI executor, bare-metal 1 kHz on Raspberry Pi 5, and the hardware watchdog.
