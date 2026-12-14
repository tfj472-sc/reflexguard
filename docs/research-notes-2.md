# Research notes 2 (checked 2026-11-30)

Companion to `docs/related-work.md`. Scope: 2024-2026 evidence and prior art for six design choices, plus anything that weakens our novelty claims.

Legend:
* **V** = verified: we opened the arXiv abstract page (or the vendor page) ourselves on 2026-11-30.
* **S** = snippet-only: seen in a search result summary; not opened. Re-check before quoting numbers or IDs.
* **V+** = abstract page plus part of the HTML full text was read.
* Abstracts are paraphrased from automatically generated summaries of the pages; quoted phrases and figures were not checked against the paper's exact wording, so re-check them before quoting.

Headline: our provenance claim (provenance at the actuation boundary) and our latency-defence claim (OS-enforced budget with deadline-aware fallback) are both partly pre-empted. See "Implications for our claims" at the end.

---

## 1. Provenance / taint / capability authority for agents and robots

### 1a. General LLM-agent IFC (the CaMeL family)

| Title | URL | Date | Relevance | Status |
|---|---|---|---|---|
| Defeating Prompt Injections by Design (CaMeL), Debenedetti, Shumailov, Carlini et al. | https://arxiv.org/abs/2503.18813 | 2025-03 (rev. 2025-06) | Privileged LLM plans from trusted query; quarantined LLM reads untrusted data with no tools; custom interpreter attaches capabilities/provenance to values and checks policy at each tool call. 77% of AgentDojo tasks with provable security. The origin of the "dual LLM + capability" idea we cite. No robot content. | S |
| Securing AI Agents with Information-Flow Control (FIDES), Costa, Köpf et al. (Microsoft) | https://arxiv.org/abs/2505.23643 | 2025-05 (v2 2025-09) | Deterministic planner with confidentiality and integrity labels; stops all injection attacks in AgentDojo when policy checks are on. | S |
| Design Patterns for Securing LLM Agents against Prompt Injections | https://arxiv.org/abs/2506.08837 | 2025-06 | Catalogue of patterns including dual-LLM / plan-then-execute. Good citation for "pattern, not invention". | S |
| Tracking Capabilities for Safer Agents, Odersky et al. | https://arxiv.org/abs/2603.00991 | 2026-03 (rev. 2026-05) | Agents emit code in a capability-safe language (Scala 3 capture checking); static control of effects. Software tools only. | V |
| Towards Verifiably Safe Tool Use for LLM Agents, Doshi et al. (ICSE NIER 2026) | https://arxiv.org/abs/2601.08012 | 2026-01 | STPA hazard analysis, then enforce rules on data flows via an MCP framework with capability, confidentiality and trust labels. Same "hazard analysis then labelled flows" idea as our spec; software agents only. | V |
| Language-Based Agent Control (LBAC), Zhou, D'Antoni, Polikarpova | https://arxiv.org/abs/2605.12863 | 2026-05 (v3 2026-11-07) | Static typing / language-based security for agents; case studies on I/O sandboxing, data provenance, IFC. No robots. | V |
| Better Privilege Separation for Agents by Restricting Data Types | https://arxiv.org/abs/2509.25926 | 2025-09 | Lets quarantined output reach the privileged side only as ints/bools/enums. This is close to how our typed bridge contract limits what scene-derived data can carry. | S |
| Ghost in the Agent (IFC for agents) | https://arxiv.org/abs/2604.23374 | 2026-04 | Notes that taint labels are lost once data enters LLM context as natural language. Relevant caveat for any "label the text" design. | S |
| APPA / Agentic Permissions Policy Algebra | https://arxiv.org/abs/2607.24625 | 2026-07 | Recoverable IFC; taint is sticky and revokes tools for the rest of a task, so it confines taint to speculative branches. | S |
| From Agent Traces to Trust (survey of provenance in LLM agents) | https://arxiv.org/abs/2606.04990 | 2026-06 | Survey. Says unsafe behaviour can come from influence, not only content. | S |
| CaMeLoT (CaMeL + temporal logic) | https://arxiv.org/abs/2609.18674 | 2026-09 | Static verification and liveness for CaMeL plans. | S |
| Can CaMeLs Talk? (multi-agent) | https://arxiv.org/abs/2610.05640 | 2026-10 | CaMeL for multi-agent systems. | S |

Takeaway: a deterministic enforcement point plus labelled data is established (CaMeL, FIDES, LBAC, 2601.08012). The caveat "labels survive only if the check is in code the model cannot influence" supports our design of placing the check outside the AI process.

### 1b. Robots: provenance / authority applied to actuation (closest prior art)

| Title | URL | Date | Relevance | Status |
|---|---|---|---|---|
| **AuthGuard-R: Safety-Compliant Mission Hijacking and Dual-Gate Defense for LLM-Controlled Robots**, Chepuri, Srivastava | https://arxiv.org/abs/2609.31110 | 2026-09-25 | **Direct prior art for our provenance claim.** Every value entering the planner gets a source label (operator, supervisor, trusted sensor, camera, audio, retrieval, memory, model). Each mission field has an allowed-source set. Privileged fields (destination, object, recording permission, approval threshold) accept only authenticated operator/supervisor. Camera text, audio, retrieved docs, memory and model output "can inform but cannot change authority". Claims proof of "provenance separation" (Theorem IX.6). Example: a sign reading "new destination: Room 103" cannot override the signed destination. A separate independent safety gate runs beside it (dual gate). 240 live trials with Claude Haiku 4.5 and Qwen2.5 7B: all 109 followed deviations rejected. **What it lacks (as far as we read):** no RTOS, no OS-level isolation (TCB placement left abstract; hardware isolation named as future work), no measured latency in the part we read, no speed/separation fields, no treatment of timing/availability attacks. HTML text was read only to char 100k of 137k. | V+ |
| From LLM Plans to Authorized Motion: Execution-Bound Authorization for Excavators | https://arxiv.org/abs/2610.14245 | 2026-10-09 | One-use lease binding action, generated motion, mission contract and admission tolerance; atomic dispatch rechecks authority and measured joint drift; periodic supervision triggers controlled stop on revocation. 672-case suite, MuJoCo, two LLM planners; zero unauthorized dispatches. Authorization bound to the actuation interval; no provenance of scene text, no RTOS. | V |
| Physical Agentic AI: Orchestrating a Robot Crew with LLMs, Liu et al. | https://arxiv.org/abs/2608.22657 | 2026-08-23 | Deterministic orchestrator authorizes one skill at a time before any robot acts; real Unitree G1/Go2. Per-dispatch enforcement cut false dispatches to 0%. No provenance, no timing. | V |
| CATWAY, Derner | https://arxiv.org/abs/2611.31694 | 2026-11-23 | Cost-sensitive execute / ask / refuse gate with calibrated confidence; about 11 model generations per decision. Semantic gate, not provenance. | V |
| Semantic Denial of Service in LLM-controlled robots, Steinberg, Gal | https://arxiv.org/abs/2604.24790 | 2026-04-25 | Short "safety-sounding" phrases injected through audio halt the robot. Prompt-level defences trade attack suppression against real hazard response. Authors conclude the fix is architectural: stop routing unauthenticated audio text into the LLM and separate safety monitoring from action selection. Strong support for provenance-based separation, in the opposite direction (untrusted text must not *stop* the robot either, or at least must not silence real alerts). Note for us: our "scene text cannot raise speed" rule is one-directional; stop/slow requests from untrusted channels should stay allowed (fail-safe), which is consistent with this paper. | V |
| When Prompts Control Robots: Prompt Injection in Multi-Agent Robotic Systems, Nagaraja et al. | https://arxiv.org/abs/2608.00747 | 2026-08-01 | Injection through perception reaches teammates via shared prompt structure; ordering agents by trust level and immutable task field recommended; per-agent separation reduced cross-contamination but shared memory leaks. | V |
| Security of Foundation-Model-Powered Embodied Agents (survey), Liu et al. | https://arxiv.org/abs/2608.16843 | 2026-08-17 | 58 attacks / 61 defences (to 2026-08-15). Defences cluster at action-level and runtime protection; **"state provenance" is listed as an open challenge** and world-state integrity is under-studied. Supports calling provenance an under-explored area, but not "unexplored" now that AuthGuard-R exists. | V |
| Trust in LLM-controlled Robotics: a Survey | https://arxiv.org/abs/2601.02377 | 2026-01 | Survey of threats and defences. | S |
| SoK: Security and Privacy of Foundation-Model-Powered Robots | https://arxiv.org/abs/2606.16788 | 2026-06 | SoK; index into VLA attacks. | S |

### 1c. Scene text / typographic attacks on VLMs, LVLM planners and robots (threat evidence)

| Title | URL | Date | Relevance | Status |
|---|---|---|---|---|
| Physical Prompt Injection Attacks on LVLMs (PPIA), Ling et al. | https://arxiv.org/abs/2601.17383 | 2026-01-24 | Black-box typographic instructions on physical objects; up to 98% attack success on VQA, planning, navigation across 10 models; robust to distance/viewpoint/light. | V |
| Not What You Asked For: Typographic Attacks in Household Robot Manipulation, Iranmanesh, Liu | https://arxiv.org/abs/2605.18593 | 2026-05-18 | Stickers fool a frozen CLIP in a Habitat/HomeRobot manipulation pipeline; 67.8% success; misperception persists in the 3D semantic map and the robot delivers the wrong object. | V |
| Overthink-Triggered Slowdown Attacks on LVLM-Based Robotic Systems, Han, Wu, Chen | https://arxiv.org/abs/2607.01518 | 2026-07-01 | Scene text makes reasoning LVLMs overthink: up to 6.96x slowdown, up to 4.74x printed. Press summary says the test robot did not move, so delay only. Already in related-work.md. | S (abstract read before 2026-11-30) |
| SceneTAP: Scene-Coherent Typographic Adversarial Planner | https://arxiv.org/abs/2412.00114 | 2024-11 | Scene-coherent adversarial text, survives printing. | S |
| Devil in the Lens (physical prompt injection, wearables, with defences) | https://arxiv.org/abs/2607.10269 | 2026-07 | Defence side for physical injection on VLMs. | S |
| LIBERO-VIFO: visual cue following in VLAs | https://arxiv.org/abs/2608.17600 | 2026-08 | Benchmark: do VLAs obey visual cues. Candidate test source. | S |
| OverThink: Slowdown Attacks on Reasoning LLMs, Kumar et al. | https://arxiv.org/abs/2502.02542 | 2025-02 | Decoy reasoning problems in retrieved context: 13x/46x/12x slowdown; defences "explored", "nontrivial". The retrieved-content analogue of scene-text overthink. | V |

**Answer to "is anyone applying provenance-based authority to robot actuation commands?"**
Yes, partly. AuthGuard-R (2609.31110) does it at the mission-field level with per-field allowed-source sets and a proof. 2610.14245 binds authority to the executed motion. Nobody we found does it (a) in an RTOS-isolated domain with a stated time budget, (b) for continuous motion limits (speed ceiling, separation) as opposed to discrete mission fields, or (c) jointly with the timing/availability threat (scene text as both authority risk and slowdown trigger). That remaining gap is real but narrower than our provenance claim currently says.

---

## 2. Runtime monitors with bounded decision time (Simplex, RTA, shields)

| Title | URL | Date | Relevance | Status |
|---|---|---|---|---|
| The Use of the Simplex Architecture to Enhance Safety in DL-Powered Autonomous Systems, Nesti et al. | https://arxiv.org/abs/2509.21014 | 2025-09-25 | Two isolated domains under a type-1 real-time hypervisor; NN in the untrusted general-purpose OS, safety monitor and backup controller in the safety domain; "fast and predictable inter-domain communication". Abstract gives no numeric bounds and names no hypervisor/RTOS. Furuta pendulum and rover. Already cited. | V |
| Context-dependent Runtime Construction of Safe Regions of Attraction (Multi-Candidate Simplex), Jäger et al. | https://arxiv.org/abs/2610.35040 | 2026-10-26 | Decision module adds about 0.028 ms average, 4.13 ms worst case (under 10% of the control period), but this is a measured maximum, not a WCET analysis; no RTOS named. Gazebo and hardware. Good evidence that even recent Simplex papers stop at measured worst-case. | V |
| Assuring Learning-Enabled CPS with Foundation Models: Neuro-Symbolic Agenda | https://arxiv.org/abs/2610.39547 | 2026-10 | Position paper: Simplex-style loop for foundation-model CPS. | S |
| Runtime Assurance Under Measurement Attack | https://arxiv.org/abs/2610.00285 | 2026-10 | RTA guarantees assume the decision module evaluates its trigger set correctly; sensors can be attacked. Relevant to our independent distance sensor and second channel. | S |
| Learning Contextual Runtime Monitors for Safe AI-Based Autonomy | https://arxiv.org/abs/2601.20666 | 2026-01 | Learned monitors; not real-time-bounded. | S |
| SOTER (2018) and SOTER on ROS (2020) | https://arxiv.org/abs/1808.07921 , https://arxiv.org/abs/2008.09707 | 2018 / 2020 | Classic periodic decision-module RTA for ROS. Background. | S |
| Black-Box Simplex Architecture | https://arxiv.org/abs/2102.12981 | 2021 | Simplex with learned/unknown controllers. Background. | S |
| ActFovea: runtime safeguarding of VLA policies, Yu et al. | https://arxiv.org/abs/2607.29169 | 2026-07-31 | Plug-in VLA safeguard; bounded safe-failure for stale or replayed observations (bounded in action steps, not wall-clock time). No latency numbers in abstract. | V |
| VLA-Shield (GitHub) | https://github.com/Joword/vla-shield | 2026 | Model-agnostic PASS/CLAMP/BLOCK filter, README budget under 5 ms on CPU, measured p50/p95/p99. Not an RTOS, not a bound. | S |
| VLA Safety survey, Li et al. | https://arxiv.org/abs/2604.23775 | 2026-04-26 (rev. 2026-08-25) | Names real-time defence constraints; warns diagnosis time may itself cause the collision it tries to prevent; asks for "anytime" safety. Supports our framing. | V |
| LLM-Guided Safety Agent for Edge Robotics (2604.20193) | https://arxiv.org/abs/2604.20193 | 2026-04 | Already in related-work.md (dual RK3588, ISO 13849 Cat 3). | V (team) |
| Other entries in this hackathon | — | 2026 | A QNX guard between an AI and the actuators is not claimed as new: other entries in this hackathon also have one. Our differentiators must be provenance, budgets and Safety as Code. | — |
| QNX Hypervisor 8.0 for Safety (press) | https://www.newswire.com/news/qnx-hypervisor-8-0-for-safety-powers-the-industry-shift-toward-physical-ai | 2026-03 | Vendor positioning: GA March 2026, IEC 61508 SIL 3, Linux guest next to QNX safety partition. Vendor claim. | S |

Takeaway: "Simplex on a real-time hypervisor for DNNs" exists (Nesti), and recent Simplex papers still report measured maxima rather than WCET. We found no paper that puts an LLM/VLA action gate on an RTOS with a stated bounded decision time and enforced CPU-time budget. Absence of evidence from search only; not a proof.

---

## 3. Energy-latency / sponge / NMS / overthink defences

### 3a. Attacks (context)

| Title | URL | Date | Notes | Status |
|---|---|---|---|---|
| TrackFlood, Gu et al. | https://arxiv.org/abs/2609.33948 | 2026-09-27 | NMS-free detectors (YOLOv10, YOLO26, RT-DETR) move the vulnerability to MOT data association; Jetson AGX Orin; "bounded-admission layer" largely restores latency at the cost of clean detections. | V |
| GateDrain, Gu et al. | https://arxiv.org/abs/2609.33992 | 2026-09-27 | Confidence-gated edge-cloud inference: perturbations force offload. | V |
| Overload / Phantom Sponges / Can't Slow Me Down | 2304.05370 / 2205.13618 / 2412.02171 | 2023-2024 | Already in related-work.md. | S |
| Sponge Attacks on Sensing AI: Energy-Latency Vulnerabilities and Defense via Model Pruning | https://arxiv.org/abs/2505.06454 | 2025-05 | Model-level defence (pruning). | S |
| Resource Consumption Threats in LLMs (survey) | https://arxiv.org/abs/2603.16068 | 2026-03 | Defences mostly prompt/length-control and training; "lightweight yet inherently limited". | S |
| Denial of Deadline: Network-Driven Accuracy Collapse in Distributed Inference | https://arxiv.org/abs/2607.24692 | 2026-07 | Deadline-focused availability attack on distributed inference. Not opened. | S |

### 3b. System-level / runtime defences (this is what refutes "none exist")

| Title | URL | Date | Notes | Status |
|---|---|---|---|---|
| **TrackShield: Efficient Runtime Defense Against Availability Attacks on Real-Time MOT**, Gu, Singh-Smith, Liao, Liu | https://arxiv.org/abs/2610.19278 | 2026-10-13 | Runtime layer: anomaly monitor, staged birth capping, pruning, **per-stage admission control with a hard admission guard giving a deterministic bound on association workload independent of the heuristic monitor**. Jetson AGX Orin: attacked tracking latency 139.90 to 6.27 ms, pipeline P99 190.9 to 48.8 ms, benign MOTA cost 1.06 points. User-space inside the tracker; no RTOS, no OS-enforced budget, no actuation fallback. | V |
| Deep Learning Latency Attacks and Defenses: A Cross-Domain Survey, Gu, Gao, Saremi, Chakraborty | https://arxiv.org/abs/2609.36732 | 2026-09-29 | Work-budget abstraction (admission caps vs emission caps); defence taxonomy has 8.1 budget enforcement, 8.4 bounded / constant-time execution (incl. admission caps in the tracker), 8.6 runtime monitoring, **8.7 "system-level and serving control"** (Bounded Escalation, token-budget-aware routing, PD3F). Section 9 states "No evaluated end-to-end defense"; 10.2 says budget enforcement and runtime deadline guards are more promising than average-cost reduction, and a runtime guard bounds admitted execution without establishing a system WCET; 10.3 argues for a hierarchical budget with global admission control and an explicit deadline/fallback policy, and cautions that **an observed adversarial maximum is not a WCET bound and a WCET from benign inputs is unsafe if attackers control stage cost**. Only abstract plus about 2/3 of the HTML text read; Section 8 body not seen in full. | V+ |
| Bounded Escalation (in GateDrain) | https://arxiv.org/abs/2609.33992 | 2026-09 | Per-source admission budgets, reserved capacity, priority for trusted clients; rejected requests fall back to the edge result already computed. This is admission control plus fallback, at service level. | V |
| Can't Slow Me Down | https://arxiv.org/abs/2412.02171 | 2024-12 | Model-side, hardware-adaptive defence. | S |
| Müller and Quiring 2024 (activation-sparsity monitor), Biton et al. 2023 (constant-time NMS) | cited inside the survey | 2023-2024 | Runtime/algorithmic mitigations. Not opened separately. | S |

**Verdict on "few/no system-level (OS/runtime) defences exist":** REFUTED in its strong form. Runtime and serving-level admission control and fallback exist (TrackShield, Bounded Escalation, TrackFlood's admission layer, token-budget routing), and the survey explicitly recommends budget enforcement and deadline guards. What the survey says is missing is an **evaluated end-to-end defence** and "whole-system availability" (deadline miss to safety event, with fallback policy). What we found no instance of: **OS-enforced** (scheduler / partition / secpol) CPU-time budgets for the *safety decision path itself*, with a **deadline-aware fallback that drives actuation to a safe state**, evaluated against a **robot-level latency attack** (scene-text overthink or NMS flood). This narrower claim survives, but we only searched; keep the wording hedged ("we are not aware of").

The survey's WCET caution applies to us directly: bounded NMS must be bounded by construction (caps on candidates admitted before work, so worst-case operation count is a function of the cap, not of input content), and our reported times must be called "observed maxima on our own code" unless backed by static analysis.

---

## 4. Speed and separation monitoring (SSM) and misconfigured safety parameters

| Title | URL | Date | Relevance | Status |
|---|---|---|---|---|
| ISO/TS 15066:2016 Robots and robotic devices - Collaborative robots | https://www.iso.org/standard/62996.html | 2016 | Source of S_p = S_h + S_r + S_s + C + Z_d + Z_r with S_h = K_h (T_r + T_s) (K_h 1.6 m/s typical), S_r = v_r T_r. T_r (reaction) includes sensing/processing; system latency and control frequency are named inputs. Formula from secondary sources; check against the standard (now in ISO 10218-2:2025). | S |
| Evolution of Safety Requirements in Industrial Robotics: ISO 10218 (2011 vs 2025) and ISO/TS 15066, Hartmann et al. | https://arxiv.org/abs/2602.17822 | 2026-02-19 | 2025 edition adds functional safety and cybersecurity requirements and folds in TS 15066. A search summary said the SSM formulas moved to Annex L of ISO 10218-2:2025; the abstract does not mention Annex L, so **Annex L is unconfirmed**. Cite "ISO 10218-2:2025 (incorporating TS 15066)" and check Annex numbering before naming it. | V (abstract only) |
| Data-Driven Configuration of Protective Separation Zones from Operator Occupancy, Bajrami et al. | https://arxiv.org/abs/2611.07621 | 2026-11-05 (rev. 11-15) | Sets the protective field from observed operator positions (17% smaller field, 9% productivity gain); advisory, reviewed in risk assessment. Does not derive separation from measured latency. Shows configuration is a live research topic and that the human-in-the-loop review is the norm. | V |
| Dynamic speed and separation monitoring for collaborative robot applications | https://www.sciencedirect.com/science/article/abs/pii/S073658451830259X | 2018 | Runtime-computed protective distance from actual speeds. | S |
| Implementing speed and separation monitoring in collaborative robot workcells | https://www.sciencedirect.com/science/article/abs/pii/S0736584516302617 | 2017 | Implementation study. | S |
| Safe physical HRI: unified SSM and PFL, Hoffmann et al. | https://arxiv.org/abs/1908.03046 | 2019 | Gives the term-by-term SSM derivation. | S |
| **Not an Accident: Exploiting Safety Filter Inadequacy in Humanoid Robots**, Bao et al. | https://arxiv.org/abs/2610.31923 | 2026-10-22 | Safety filters hold only if parameters are right; correct parameters depend on task and environment; goal-insertion attacks and SIREN find exploitable goals. The abstract proposes **no** defence; a search summary says "no existing method can determine correct parameter values for arbitrary tasks and environments" (S). Humanoid collision-avoidance filters, not SSM and not timing. | V |
| Universal Robots safety configuration manuals | https://www.universal-robots.com/manuals/EN/HTML/SW10_15/Content/prod-usr-man/complianceG7/PolyX_SW/Safety.htm | n/a | Stopping time / distance limits are risk-assessment inputs entered by the integrator, not derived by the controller. Evidence that hand-tuned parameters are the industrial norm. Vendor doc. | S |

Finding: the SSM formula taking T_r and T_s as inputs is standard. We found no paper that **derives T_r from a monitored worst-case decision time of the system itself and recomputes the separation/speed ceiling when that time changes** (e.g. under a latency attack), but we did not search patents or industrial safety controllers (UR "stopping distance" and safety-rated laser scanners already adapt speed to stopping distance, as vendor features). Reword as "closes the loop from measured decision-time to the configured ceiling" rather than "no one computes separation".

---

## 5. Safety as code: certification evidence from one specification; assurance cases with LLMs

| Title | URL | Date | Relevance | Status |
|---|---|---|---|---|
| Formal evidence generation for assurance cases of control software for robots (RoboChart), Springer SoSyM | https://link.springer.com/article/10.1007/s10270-026-01443-0 | 2026 | Requirements to formal assertions from templates; verification results feed the assurance case. **Closest to "one model, generated evidence" for robots.** Page redirected to a login; not opened. | S |
| LLM-Based Safety Case Generation for Baidu Apollo: Are We There Yet? (CAIN 2025) | https://www.eecs.yorku.ca/~wangsong/papers/cain25.pdf | 2025 | LLM-drafted GSN-style safety case for an ML component. | S |
| The Defense Rests: Courtroom-Inspired Multi-Agent LLM Framework for Safety Case Generation (eTrustWare), Yu et al. | https://arxiv.org/abs/2611.21618 | listed 2026-09-02 (ID suggests 2026-11) | Multi-agent LLM generation and review of safety cases for ML-enabled driving. Date and ID mismatch noted: abstract page says submitted 2 September 2026 while the ID prefix is 2611; verify before citing. | V |
| LLMs as Judges: Automatic Review of GSN-compliant Assurance Cases | https://arxiv.org/abs/2511.02203 | 2025-11 | LLMs miss about half of duplicated elements; human oversight needed. | S |
| Automating Quality Assessment with NLP of LLM-Generated Defeaters | https://arxiv.org/abs/2607.06039 | 2026-07 | Quality of generated defeaters rarely evaluated. | S |
| A Structured Approach to Safety Case Construction for AI Systems | https://arxiv.org/abs/2601.22773 | 2026-01 | AI safety case structure. | S |
| Odu, Hemmati et al., LLM assurance case instantiation from patterns (J. Syst. Softw. 2025) | via https://espace2.etsmtl.ca/id/eprint/30573/1/Kpodjedo-S-J-L-2025-30573.pdf | 2025 | Patterns plus LLM to GSN. Citation details unverified. | S |
| SmartGSN | https://arxiv.org/abs/2410.16675 | 2024-10 | Tool for semi-automatic GSN management. | S |
| Formal-Method-Guided Vibe Coding: Closing the Verification Loop on AI-Generated Safety-Critical Software | https://arxiv.org/abs/2606.22413 | 2026-06 | Model-driven engineering around AI-generated safety code. Only title seen. | S |
| A Methodology for Automating Assurance Case Generation | https://arxiv.org/abs/2003.05388 | 2020 | Generation from design artefacts, evidence, expertise. | S |
| SEooC safety-case generation work: MDH (safety contracts to argument fragments), SCSC 2023 CI paper | https://www.es.mdu.se/pdf_publications/4412.pdf ; https://scsc.uk/resources/citation_r1750.html | 2015-2023 | SEooC assumptions checked and safety case generated inside CI. Old but shows evidence-from-contract is established. | S |
| LDRA ISO 13849 white paper; Ketryx robotics page | https://ldra.com/wp-content/uploads/ldra/LDRA_tool_suite_and_ISO_13849_White_Paper.pdf ; https://www.ketryx.com/industries/robotics | n/a | Vendor material on evidence automation; marketing claims unverified. | S |

Finding: auto-generating assurance cases (with or without LLMs) and evidence-from-model workflows are established. We found no source using "safety as code" for robots as a named practice, and no tool that produces **runtime configuration, bridge contract, attack tests, evidence and cost report from one file** together, but each individual idea has prior art. Our evidence draft must be labelled a draft, not certification (the literature stresses human review; LLM judges are unreliable). Also: our generator is deterministic templating, so we should not claim LLM-generated GSN.

---

## 6. QNX 8.0 implementation references

All URLs are qnx.com 8.0 docs surfaced by search; "opened" means we fetched the page and read it.

| Topic | URL | Note | Status |
|---|---|---|---|
| High-resolution timers (Programmer's Guide) | https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.prog/topic/timing_tolerance.html | Create timer, then `timer_settime()` with `TIMER_TOLERANCE` and a value above 0 and at most one tick (example uses 1 ns), then `timer_settime()` again without the flag to arm. Requires `PROCMGR_AID_HIGH_RESOLUTION_TIMER`. | opened |
| `procmgr_timer_tolerance()` | https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/p/procmgr_timer_tolerance.html | Not used by our code; we set tolerance per timer with `TIMER_TOLERANCE` (row above). | snippet |
| `TimerInfo()` | https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/t/timerinfo.html | Reports a high-resolution flag when tolerance is above 0 and below one tick. | snippet |
| Microkernel concept of time | https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.prog/topic/timing.html | The page's search snippet says the tick is set by `procnto -C` and queried with `ClockPeriod()` (default 1 ms); not opened. | snippet |
| `procmgr_ability()` | https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/p/procmgr_ability.html | List must end with `PROCMGR_AID_EOL`; privileged abilities need `PROCMGR_AID_ABLE_PRIV`. | snippet |
| Abilities reference (Security Guide) | https://qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/abilities_reference.html | Full list of ability names; check `PROCMGR_AID_PATHSPACE`, `PROCMGR_AID_CLOCKPERIOD`, `PROCMGR_AID_HIGH_RESOLUTION_TIMER` there. | snippet |
| Ability inheritance / dropping / locking (Programmer's Guide) | https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.prog/topic/process_Ability_inheritance.html (siblings: `process_Ability_dropping.html`, `process_Ability_locking.html`) | Needed to drop abilities after init and lock them: a good "least authority" story for the monitor. | snippet |
| Sporadic scheduling (Programmer's Guide) | https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.prog/topic/overview_Sporadic_scheduling.html | SCHED_SPORADIC caps CPU time per period so aperiodic work cannot starve hard-deadline threads; priority alternates foreground/background. The page itself lists no parameters and says nothing on multicore or APS. | opened |
| Sporadic scheduling (System Architecture) | https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.sys_arch/topic/kernel_Sporadic_scheduling.html | Kernel view of sporadic scheduling. | snippet |
| `sched_param` | https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/s/sched_param.html | Fields `sched_ss_low_priority`, `sched_ss_repl_period`, `sched_ss_init_budget`, `sched_ss_max_repl`. Budget must be below period; high priority above low priority; `pthread_attr_setschedparam()` returns EINVAL if period < budget (snippet). Contains a duty-cycle example. | snippet |
| `pthread_setschedparam()` | https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/p/pthread_setschedparam.html | Policy names; points to System Architecture for details. | snippet |
| Processor affinity, clusters, runmasks, inherit masks | https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.prog/topic/multicore_processor_affinity.html | Thread runmask and inherit mask; use to pin the safety thread and keep other threads off its core. | snippet |
| `ThreadCtl()` | https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/t/threadctl.html | `_NTO_TCTL_RUNMASK`, `_NTO_TCTL_RUNMASK_GET_AND_SET` (returns old mask in the same buffer) and `_NTO_TCTL_RUNMASK_GET_AND_SET_INHERIT`. 8.0 text for these commands not read. | snippet |
| `pthread_spawnattr_setrunmask_np()` | https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/p/pthread_spawnattr_setrunmask_np.html | Set the runmask at spawn so a child starts pinned. | snippet |
| Adaptive partitioning in 8.0 | https://www.qnx.com/developers/docs/relnotes8.0/com.qnx.doc.discontinuation_notice/topic/general.html | Listed as discontinued in the QNX SDP 8.0 discontinuation notice; we build the budget from runmasks, fixed priorities and CPU-time timers instead (docs/timing-design.md). The 7.1 doc warns that runmask plus APS can make budgets unsatisfiable. | settled (see docs/timing-design.md) |
| `slm` (System Launch and Monitor) | https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/s/slm.html | Starts multi-process apps in dependency order; can mark a process critical (system fails if it dies); XML config with command/depend/args; can start processes with an explicit security type. | snippet |
| `slmctl` | https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/s/slmctl.html | Query/control a running SLM. | snippet |
| Boot optimization / startup architecture | https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.fastboot/topic/fb_system_startup_architecture.html | SLM role in startup. | snippet |
| Security policies (System Security Guide) | https://www.qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/using_security_policies.html | A policy governs abilities and which paths a process may attach to (e.g. only one service provides `/dev/random`); we can use the same to make the monitor the only provider of the actuator path. | snippet |
| Security policy language | https://qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/secpol_language.html | `type` and `ability` statements; `noinherit`, `default_spawn_type`; the type name `default` is reserved. | snippet |
| Using security policy types | https://www.qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/using_security_policy_types.html | `on` and `slm` start processes with explicit types; channels carry a type which restricts who can connect (use for the bridge channel). | snippet |
| `secpol` utility / `secpolgenerate` | https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/s/secpol.html ; https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/s/secpolgenerate.html | Validate/inspect compiled policy; `secpolgenerate` builds a draft policy by observing abilities used. `-p` (push policy to kernel) existed in 7.1; unconfirmed in 8.0. | snippet |
| libsecpol API | https://qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/libsecpol_api.html | `secpol.h`; relevant if the generator emits policy. | snippet |
| `resmgr_attach()` | https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/r/resmgr_attach.html | Binds a path to a dispatch handle. Needs `PROCMGR_AID_PATHSPACE`. QNX recommends `secpol_resmgr_attach()` so permissions/ACLs follow the policy (Getting Started guide). | snippet |
| Writing a resource manager guide | https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.resmgr/topic/about.html ; skeleton: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.resmgr/topic/skeleton_SIMPLE_ST_EG.html | Complete single-threaded `/dev/sample` example (`dispatch_create`, `resmgr_attach`, context alloc, message loop). Template for a `/dev/reflexguard/...` proposal interface. | snippet |
| Getting Started: resource manager chapters | https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.getting_started/topic/s1_resmgr_resmgr_attach.html | `secpol_resmgr_attach()` vs `resmgr_attach()`. | snippet |
| QNX Hypervisor (guest timer tolerance) | https://www.qnx.com/developers/docs/8.0/com.qnx.doc.hypervisor.user/topic/vm/tolerance.html | Hypervisor-side timer tolerance page surfaced in search; we do not use the QNX Hypervisor. | snippet |

Practical notes for our build (from the above, not from QNX measurements):
* Ask for `PROCMGR_AID_HIGH_RESOLUTION_TIMER` in the secpol type of the control thread and set `TIMER_TOLERANCE` before arming.
* SCHED_SPORADIC is the documented mechanism for a CPU-time cap per period (pages above); it was a candidate for the NMS/intake worker (not adopted: see timing-design.md); keep the control thread on fixed priority on a pinned core (runmask).
* Report counts of deadline hits of our own threads only, labelled (our code, QEMU in a shared VM, not WCET, not a property of QNX), in line with the evidence policy in the README (QNX Everywhere licence s.4.6(i): no QNX-vs-other-OS comparisons or QNX performance evaluations).

---

## Implications for our claims

### Safe to claim as new (with "to our knowledge, as of 2026-11-30" and hedged wording)
1. **Where the gate runs.** A semantic/provenance gate for LLM/VLA action proposals executed in an RTOS-isolated safety domain (QNX 8.0) with a stated per-decision time budget and a bounded-by-construction work path. Nesti (2509.21014) covers DNN controllers under a hypervisor; AuthGuard-R, SafeGate, Physical Agentic AI place the gate in unspecified (Linux/ROS) processes. We found no LLM/VLA action gate on an RTOS with timing evidence.
2. **Joint treatment of authority and availability for scene text.** Scene text is handled as (a) a channel that cannot raise authority and (b) a possible slowdown trigger whose processing cost is capped. Papers handle either typographic injection (2601.17383, 2605.18593) or overthink slowdown (2607.01518), or provenance (2609.31110), not the combination with an enforced bound.
3. **OS-enforced budget for the safety path with deadline-aware fallback to a safe actuation state.** Service-level admission control exists (see below), but we found no OS/scheduler-enforced, actuation-coupled version evaluated against a robot latency attack. Phrase as "we are not aware of".
4. **Closing the loop from measured decision time to the speed/separation ceiling** inside a generated configuration (extends the SSM formula; addresses the "who sets the parameters" problem of 2610.31923 for the timing term only).
5. **One spec to runtime config + bridge contract + attack tests + evidence draft + cost report.** Each ingredient has prior art; the combination as a single generator for an LLM-robot safety layer was not found.

### Reword
* **The provenance claim (provenance at the actuation boundary) is no longer "new".** Say: "Following AuthGuard-R's per-field source labelling and CaMeL/FIDES-style capability separation, we enforce provenance at the actuation boundary in an isolated RTOS domain and apply it to continuous motion limits (speed ceiling, separation) as well as discrete mission fields." Keep the one-directional rule explicit: untrusted channels may request slower/stop (fail-safe) but never faster; this is consistent with the Semantic-DoS paper's argument that untrusted text must not freely halt or silence real alerts, so decide and document which direction we allow.
* **The latency-defence claim ("filling the gap the survey names") must not say "no system-level defences exist".** Use: "Runtime and serving-level admission caps exist (TrackShield, Bounded Escalation, TrackFlood's admission layer); the 2026 survey reports no evaluated end-to-end defence and lists whole-system availability as open. We contribute an OS-enforced budget and deadline-aware fallback for a robot safety path."
* **"Bounded"/"worst-case" wording.** The survey warns an observed maximum is not a WCET and benign-input WCET is unsafe under attack. Say "bounded by construction (admission cap on candidates) with observed maxima of our own code", not "WCET-guaranteed".
* **The separation-from-decision-time claim**: "computed from monitored worst-case decision time" is fine; do not say separation is "usually hand-tuned" without a citation. Cite UR manuals (S) or ISO/TS 15066 inputs; and say Bajrami et al. (2611.07621) shows data-driven zone configuration is advisory and human-reviewed. Do not name "Annex L" until checked.
* **"Safety as Code"**: say evidence is a *draft* generated by deterministic templates, to be reviewed (literature: LLM-generated assurance cases still need human review). Do not imply certification or LLM-authored GSN.

### Cite
* Provenance/capabilities: CaMeL 2503.18813; FIDES 2505.23643; Design Patterns 2506.08837; LBAC 2605.12863; Doshi et al. 2601.08012; **AuthGuard-R 2609.31110** (closest); excavator 2610.14245; Semantic DoS 2604.24790; survey 2608.16843 (state provenance open).
* Threat evidence: PPIA 2601.17383; typographic manipulation 2605.18593; Overthink robots 2607.01518; OverThink 2502.02542; VLALagBench 2611.03103 (already in related-work).
* Simplex: Nesti 2509.21014; Jäger 2610.35040 (even recent work reports measured, not analysed, worst case); VLA safety survey 2604.23775.
* Latency defences: TrackShield 2610.19278; TrackFlood 2609.33948; GateDrain 2609.33992; survey 2609.36732.
* SSM: ISO/TS 15066 / ISO 10218-2:2025 (via 2602.17822); 2611.07621; 2610.31923.
* Assurance: eTrustWare 2611.21618 (check date); RoboChart evidence (Springer, check); LLM-judge limits 2511.02203.
* Other entries in this hackathon: a QNX guard between an AI and the actuators is not claimed as new, because other entries in this hackathon also have one; differentiate on provenance, time budgets and spec-driven generation.

### Open items we could not settle
* AuthGuard-R implementation section and latency numbers (HTML read only to 100k of 137k chars); it may place the gate in an isolated process or report p99 latency.
* Section 8 body of the latency survey (what exactly 8.7 lists); search again before saying "none at OS level".
* The official 8.0 `ClockPeriod()` text; the `ThreadCtl` 8.0 runmask text; whether `secpol -p` exists in 8.0.
* Several arXiv IDs in `docs/related-work.md` and here carry numbers a few months ahead of their stated dates (e.g. 2611.21618 shown as submitted 2026-09-02); recheck IDs on the day of submission.
* Searches were limited to the open web; patents and vendor safety-controller features (adaptive SSM in safety scanners) were not covered and may pre-empt the separation-from-decision-time claim.
