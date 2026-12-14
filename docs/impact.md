# ReflexGuard: potential impact

**For judges, in three lines.**
1. QNX wants to grow outside cars, and robotics / physical AI is one of the named targets. Robots are starting to be driven by LLMs and VLAs, which typically run on Linux.
2. Today, AMR and cobot safety typically comes from dedicated safety hardware (safety controllers, safety scanners, MCUs) next to the AI computer. NVIDIA has announced a "Linux + QNX" split on one chip for Halos (early access), but its pages do not say what the QNX side should check for an LLM/VLA robot (as far as we found).
3. ReflexGuard is a candidate for that content: a spec-driven, time-budgeted action contract for the QNX safety domain. It comes with a cost model that shows the break-even QNX licence price.

Concept and limitations: [concept.md](concept.md). Source status: **V** = opened by us for this document; **S** = search summary only, not verified; **est.** = our own editable estimate, not a quote.

---

## 1. The market QNX serves, and the one it wants

| Fact | Value | Source |
|---|---|---|
| QNX revenue, fiscal 2026 (year ended 28 Feb 2026) | USD 268.0 M, +14% YoY; Q4 USD 78.7 M, +20% | BlackBerry FY2026 results, 2026-04-09 (V) |
| QNX royalty backlog | about USD 950 M (USD 865 M a year earlier) | same (V) |
| Installed base in vehicles | "more than 275 million vehicles" | BlackBerry FY2026 Form 10-K and press release (V) |
| Share of QNX revenue outside automotive | "Approximately 20% ... from non-automotive embedded systems as of Fiscal 2026" | 10-K (V); CEO on the Q4 call: "approximately 20% of QNX revenue comes from non-auto verticals" (V) |
| Named growth markets | "medical devices, robotics, physical AI solutions"; physical AI defined as "autonomous systems that engage with and act in the real world" | 10-K (V) |
| Main competitor named | "Linux open-source operating systems" | 10-K (V) |
| Robotics outlook | CEO: robotics is "one of our most exciting long-term opportunities"; QNX Hypervisor 8.0 for Safety targets physical-AI customers | Q4 FY2026 call transcript (V); results release (V) |

**What this means.** About 80% of QNX revenue is automotive. The remaining 20% is where QNX says it wants growth, including robotics, where the AI typically runs on Linux. ReflexGuard targets the **small, certifiable part next to the Linux AI stack**: the part that decides what reaches the motors. ReflexGuard is a concrete, reusable example of that part.

## 2. How robots are made safe today, and what it costs

| Robot class | Typical safety architecture today | Source |
|---|---|---|
| AMRs / AGVs (ISO 3691-4) | Navigation computer (often Linux/ROS) **plus** a separate safe small controller and safety laser scanner that switches protective fields with speed. Example: Pilz PNOZmulti 2 + PSENscan (up to 70 switchable fields) + SecurityBridge firewall. | MHL News on the Pilz AMR solution, 2024-01-23 (V) |
| Collaborative arms | A dedicated safety system rated PL d, Category 3 under ISO 13849-1; a fault or limit violation triggers Stop Category 0. Example: Universal Robots. | UR user manual, SW 10.13 safety functions (V) |
| Industrial arms | Controller on a commercial RTOS. Example: KUKA "since 1996 ... relied on" VxWorks; KR C4 combines control, HMI and safety on a PC platform. Other vendors are understood to use proprietary RTOSes **(unverified)**. | Wind River KUKA case study (V) |
| Humanoids / research platforms | Master controller on Linux with PREEMPT_RT plus ROS, with RTOS firmware on joint controllers. Example: HYDROïD humanoid (2024). Red Hat positions RHEL with PREEMPT_RT for humanoid control loops on one SoC shared with AI (2026). | Emerald, Industrial Robot journal 2024 (V); Red Hat blog, 2026-05-05 (V) |
| New physical-AI platforms | NVIDIA IGX Thor + Halos: Functional Safety Island and safety MCU, or NV Hypervisor with a Linux VM for AI and a QNX VM for safety. | NVIDIA, 2026-06-22 (V) |

**The pattern.** Safety is added as *separate hardware with its own rules*, configured by hand (zone tables, field sets), next to an AI computer that the safety argument must treat as untrusted. That works for scanners and fixed speed limits. It has three costs that grow with Physical AI:

| Cost | Why it grows with LLM/VLA robots |
|---|---|
| **Bill of materials** | A separate safety controller per robot. Our cost model uses USD 1,800 per unit (**est.**, not a quote) and assumes that a certified ReflexGuard could take over that controller's functions; today's build cannot (no certification, no hardware second channel). Today ReflexGuard adds checks that a safety controller cannot see; it does not replace one. |
| **Integration** | Wiring, field configuration and two toolchains. Our model: 40 engineer-hours per programme-year (**est.**). |
| **Certification evidence** | Every change in the AI or the robot means re-arguing the safety case by hand. Our model: 160 hours saved per year by generated evidence drafts (**est.**). |
| **Semantic gap** | A safety PLC sees distances and speeds. It cannot see *where an instruction came from* (operator vs. a sign on the wall) or whether the AI's self-report is a lie. Published LLM-robot gates that check provenance (closest: AuthGuard-R) describe no OS-level isolation and no decision-time bound, as far as we read ([related-work.md](related-work.md)). |

## 3. NVIDIA Halos "Linux + QNX": the platform exists, the contract does not

NVIDIA announced Halos for Robotics on 2026-06-22 (V). Relevant facts:

* Halos Core has a **"Linux plus QNX OS for Safety 8.0"** configuration in early access: an NV Hypervisor partitions IGX into a Linux VM for AI and application workloads and a QNX VM for safety-critical functions (V).
* The open **Outside-In Safety Blueprint** covers perception-side safety: SIPP turns camera streams into events, SAIM watches for degraded perception (out-of-distribution input, camera blockage), SEI fuses events and drops stale ones, and SDM runs a state machine on the Functional Safety Island (V).
* Standards named: IEC 61508, ISO 13849, ISO/IEC TR 5469, ISO/IEC TS 22440 (V). Agility plans to check its Digit humanoid against IEC 61508, ISO 13849 and TR 5469 before final third-party certification; certification is not stated as complete (V).

**The gap, as far as we could find:**

| Needed for an LLM/VLA robot | Halos (from the pages we read) | ReflexGuard |
|---|---|---|
| Typed contract for AI **action proposals** (velocity, target, source, certificate) | Not described; no LLM/VLA action checking mentioned | 64 B proposal / 48 B decision with CRC-32 and an optional 8-byte HMAC-SHA256 tag in the proposal's 12 reserved bytes. The layout is fixed in `tools/rgen.py` (not set by the spec) and emitted as `gen/rg_protocol.h` / `gen/bridge_contract.json`; the generated test vectors check the C and Python decoders against it (HMAC fields not yet in the generated contract) |
| Provenance of the instruction (scene text vs. operator) | Not described | Per-source trust and speed cap (scene text and unknown: 0 m/s). With `--require-auth`, a proposal keeps its source label only if it carries a valid HMAC-SHA256 tag from the key bound to that source, so an AI process holding only the planner key cannot claim operator authority: 0/20 forged operator labels moved the robot (`results/auth_qnx_target_2026-11-30.txt`). Without `--require-auth`, untagged proposals keep their claimed label (CRC only). |
| Deadline on the decision and fallback when the AI is late | Staleness checks on perception events (SEI) | Decision deadline from the spec (500 µs): an overrun becomes REJECT/DEADLINE, zero motion (2/2 injected 2 ms overruns, `results/deadline_injection_qnx_target_2026-11-30.txt`). Fresh-or-zero control loop on a pinned core; with `--gate` its command of every cycle goes to `rg_gate`, which passes it to the (simulated) drive only while a 25 ms lease holds (gate-driven sim at `88898c8`: 24,492 control cycles, 0 misses of the 5 ms deadline at the 10 ms period, `results/sim_vs_qnx_target_2026-12-03_v2.json`; `GATE_TEST 13/13 PASS`, `results/gate_88898c8_qnx_target_2026-12-03.txt`; no real actuator yet). `rg_perceptd`: bounded NMS under a per-frame CPU-time budget (599/599 frames on time, half of them sponge frames, [perception-budget.md](perception-budget.md)). While its status reports bad frames or stops arriving, `rg_guardd` caps speed one zone stricter (587/587 decisions in sponge windows, `results/perception_link_qnx_target_2026-11-30.txt`). All counts: our code, QEMU in a shared VM, not WCET, not a property of QNX. |
| What runs inside the QNX VM | Not specified on the pages we read; QNX is listed as an ecosystem partner | Proposed content, so far run only on the non-safety QNX 8.0 image in QEMU (not on IGX Thor or QNX OS for Safety): `rg_guardd` (intake, monitor, pinned control loop, perception-health link; monitor limits and decision deadline from the generated `gen/rg_config.h`), `rg_perceptd` (bounded NMS under a per-frame CPU-time budget), `rg_gate` (actuation gate: resource manager `/dev/rg_motor` with a 25 ms lease, latch and re-arm; its output drove a simulated robot only; `GATE_TEST 13/13 PASS` on the target at `88898c8`, `results/gate_88898c8_qnx_target_2026-12-03.txt`, [rg-gate.md](rg-gate.md)), SLM restart and privilege drop to uid 1000 (both verified on the target), security policy (compiles; not yet booted in a secure image) |

So ReflexGuard is complementary, not competing: Halos supplies the partitioned platform and perception monitors; ReflexGuard supplies a reference **QNX-side action contract** for AI-driven motion.

## 4. Regulation and standards pressure

| Instrument | What it requires / changes | Date | Source |
|---|---|---|---|
| **EU Machinery Regulation (EU) 2023/1230** | Replaces Directive 2006/42/EC. Explicitly targets autonomous mobile machinery and AI; covers cases "where specific modules of AI using learning techniques ensure safety functions". Software can be a safety component. | Applies from **20 January 2027** (notified-body rules from 20 Jan 2024) | EU-OSHA (V) |
| **EU AI Act, as amended by the Digital Omnibus on AI** | High-risk obligations delayed: Annex III systems from 2 Dec 2027; AI that is a safety component under Annex I sector law (e.g. machinery) from **2 August 2028**. Machinery with AI components avoids duplicate requirements and follows the sector rules. | Omnibus formally adopted (article dated 2026-06-30) | Loyens & Loeff (V) |
| **ISO 10218-1/-2:2025** | First major revision since 2011; still in two parts as in 2011 (Part 1 for robot manufacturers, Part 2 for integrators); more explicit functional safety; new cybersecurity requirements; **ISO/TS 15066 collaborative content folded in**. | Published early 2025 | Modern Materials Handling, 2025-02-17 (V); Hartmann et al., arXiv 2602.17822 (V, abstract) |
| **ISO/TS 15066** | Speed-and-separation and power-and-force limits for collaboration; ReflexGuard computes a simplified, robot-side form of the SSM distance: v·T_react + v²/(2·a_max) + 0.20 m margin, with T_react = decision deadline + control period + mechanical latency (all from the spec). The human-approach term S_h is not modelled, and one margin takes the place of the standard's separate intrusion and uncertainty terms (C, Z_d, Z_r). | Now integrated in ISO 10218:2025 (above) | as above |
| **ISO 13849-1** | Performance Levels (PL a–e) and categories for safety-related control parts; e.g. UR cobots PL d / Cat 3. | In force | UR manual (V) |
| **IEC 61508** | Generic functional safety (SIL 1–4) behind sector standards; IGX Safety Island "SIL 3 capable". | In force | NVIDIA blog (V) |
| **ISO 3691-4** | Safety of driverless industrial trucks / AMRs (the context of our demo spec). | In force | MHL News (V) |
| **ISO/IEC TR 5469:2024** | "Artificial intelligence — Functional safety and AI systems": AI inside safety functions, **non-AI safety functions that protect AI-controlled equipment** (ReflexGuard's category), and AI used to design safety functions. | Published January 2024 | AFNOR store page (V) |
| **ISO/IEC TS 22440** | Requirements for AI in safety-related systems, industry-agnostic, three parts. | Under development; committee draft 2026, publication expected 2027 **(S, unverified: ISO page could not be opened)** | search summary of iso.org/standard/89535 and automate.org |

**Why this matters now.** From January 2027 a European robot maker must show that AI-based safety functions meet the Machinery Regulation, and from August 2028 the AI Act's high-risk regime applies to AI safety components through that route. TR 5469 already names the pattern of a non-AI function protecting AI-controlled equipment. ReflexGuard follows that pattern, and its generated evidence draft gives manufacturers a starting point for the paperwork.

## 5. Incidents that make the problem visible

| Event | What is known | Source |
|---|---|---|
| Unitree H1 flailing during a factory test (China), May 2025 | Suspended robot flailed its arms; engineers dodged and switched it off; probable code error, not confirmed; no injuries | heise online, 2025-05-07 (V) |
| Figure AI whistleblower lawsuit, filed 2025-11-21 | Former safety engineer alleges impact tests showed forces above those needed to fracture an adult skull and that a safety roadmap was "gutted"; **allegations only**; Figure denies them and cites poor performance | Robotics & Automation News, 2025-11-26 (V) |

Neither event is an attack. Both illustrate why limits and a stop path that do not depend on the main control software matter. ReflexGuard is one design for such a layer for AI-proposed motion. As built, it limits planar speed by separation and zones and stops on stale or late decisions (2D AMR demo on the QNX target); it has no joint or contact-force limits ([concept.md](concept.md) §8).

## 6. Who buys this and why

| Buyer | Pain today | What ReflexGuard gives them | What they would buy |
|---|---|---|---|
| **AMR / humanoid OEM** adding LLM or VLA control | Cannot put an LLM inside the safety argument; separate safety controller per robot; manual safety case per release | AI stays on Linux; one QNX domain enforces speed, separation, zones and deadlines (demonstrated for a 2D AMR on the QNX target; no humanoid balance, joint or contact-force rules, [concept.md](concept.md) §8); spec-generated tests and evidence for each release | QNX OS for Safety runtime licence per unit, plus support |
| **Robot integrators** (ISO 10218-2 / ISO 3691-4 work) | Re-validate zone tables by hand whenever robot parameters change | Required separation recomputed from the spec and checked against every zone (warning in the evidence draft if a zone is too small); monitor config, test vectors and evidence draft regenerated together. Not yet covered: the check uses the spec's 1 kHz period, not the 10 ms demo profile, and some daemon defaults (10 ms period, 40 ms perception budget) are still copied from the spec by hand | Tooling and services around the spec |
| **NVIDIA IGX Thor / Halos adopters** choosing the "Linux + QNX" configuration | The pages we read do not define what the QNX VM should check for LLM/VLA action proposals | A reference action contract and generator for the QNX VM | QNX licence; faster path to inspection |
| **QNX (BlackBerry) itself** | Needs robotics reference designs to grow the ~20% non-auto share | A demo, a codelab ([codelab.md](codelab.md)) and a reusable pattern ("AI on Linux, reflex on QNX") | Product / reference-design candidate |
| **Medical and hospital robotics** (e.g. delivery robots) | Same pattern, stricter evidence | Second spec profile (planned) | Same as OEM |

**Why a separate QNX domain and not a process next to the AI.** The argument is architectural, not a performance claim: a guard inside the AI's own process or OS instance shares the AI's failures (crashes, starvation, tampering; [concept.md](concept.md) §3). A separate QNX domain gives the guard its own pinned core, fixed priorities, OS-level CPU-time budgets and a narrow message boundary, and QNX offers safety-certified variants of the OS for production. This is a design argument, not an evaluation of QNX: we make no comparison of QNX with any other OS and no performance or functional evaluation of QNX-provided software here (licence s.4.6(i)).

## 7. Break-even: what QNX licence price makes this cheaper

This is a business case for a future, certified product, not a saving available with the hackathon build: today ReflexGuard runs on the non-safety QNX image, has no hardware second channel and is not certified, so it does not replace a safety controller ([safety-argument.md](safety-argument.md)). Read the threshold as the licence price at which that future product would pay off.

The QNX runtime licence price per unit is **not public to us**, so the cost report does not guess it. It computes the **threshold** below which ReflexGuard is cheaper than the separate-safety-controller approach (`gen/cost_report.md`, generated from `cost_model` in the spec):

```
savings_per_unit = C + (H_int + H_evid) * R / N
ReflexGuard is cheaper while  L_QNX < savings_per_unit
```

Inputs (all **est.**): C = USD 1,800 separate safety controller avoided; H_int = 40 h integration; H_evid = 160 h evidence; R = USD 90/h; N = 500 units/year.

| Units per year | Integration per unit | Evidence per unit | **Break-even QNX licence per unit** |
|---|---|---|---|
| 50 | 72.00 | 288.00 | **USD 2,160** |
| 100 | 36.00 | 144.00 | **USD 1,980** |
| 500 (spec default) | 7.20 | 28.80 | **USD 1,836** (USD 918,000 per year) |
| 5,000 | 0.72 | 2.88 | **USD 1,804** |

How to read it: almost all of the saving is the avoided controller (C). If a QNX runtime licence plus the extra CPU core costs less than about USD 1.8k per robot, the single-chip design is cheaper even before counting evidence time. If the product still needs a hardware watchdog or second channel (ReflexGuard's design keeps one; it is planned, not yet built), only the **difference** in controller cost counts. Then the threshold falls, and the stronger argument becomes the evidence and integration time plus the semantic checks a PLC cannot do. Not included: QNX development seats, monitor-core hardware, maintenance. Change any input in the spec and rerun `tools/rgen.py`; the threshold updates.

## 8. Risks to impact (stated plainly)

* Inputs to the cost model are our estimates, not supplier quotes.
* No part of ReflexGuard is certified; the evidence is a draft ([concept.md](concept.md) §8).
* The safety-controller market is mature; OEMs may keep the PLC and use ReflexGuard only for semantic checks. That is still a QNX runtime per robot, but the BOM saving disappears.
* NVIDIA or QNX could ship their own action contract. ReflexGuard is open source (Apache-2.0) and spec-driven, so it can serve as the reference for such a product.

## Sources

Opened by us for this document (V):

* BlackBerry FY2026 Form 10-K (via Boardroom Alpha mirror of SEC filing 0001070235-26-000039): https://www.boardroomalpha.com/sec/bb-10-k-2026-04-09-0001070235-26-000039
* BlackBerry Q4 / FY2026 results release, 2026-04-09: https://www.newswire.com/news/blackberry-reports-fourth-quarter-and-full-fiscal-year-2026-results
* BlackBerry Q4 FY2026 earnings call transcript (auto-generated; quotes cross-checked with the 10-K where possible): https://www.fool.com/earnings/call-transcripts/2026/06/02/blackberry-bb-q4-2026-earnings-transcript/
* NVIDIA Technical Blog, Inside NVIDIA Halos for Robotics, 2026-06-22: https://developer.nvidia.com/blog/inside-nvidia-halos-for-robotics-a-full-stack-functional-safety-system-for-physical-ai/
* NVIDIA newsroom, Halos for Robotics announcement, 2026-06-22: https://nvidianews.nvidia.com/news/nvidia-announces-halos-for-robotics-the-industrys-first-full-stack-safety-system-for-physical-ai
* EU-OSHA, Regulation (EU) 2023/1230 on machinery: https://osha.europa.eu/en/legislation/directive/regulation-20231230eu-machinery
* Loyens & Loeff, EU AI Act amendments adopted under the Digital Omnibus, 2026-06-30: https://www.loyensloeff.com/insights/news--events/news/eu-ai-act-key-amendments-adopted-under-digital-omnibus-package/
* Modern Materials Handling, ISO updates industrial robot safety standards, 2025-02-17: https://www.mmh.com/article/iso-updates-industrial-robot-safety-standards-2025
* Hartmann et al., ISO 10218 2011 vs 2025 and ISO/TS 15066 integration, arXiv 2602.17822: https://arxiv.org/abs/2602.17822
* AFNOR, ISO/IEC TR 5469:2024: https://www.boutique.afnor.org/en-gb/standard/iso-iec-tr-54692024/artificial-intelligence-functional-safety-and-ai-systems/xs144851/355949
* MHL News, Pilz safety solution for AMRs, 2024-01-23: https://www.mhlnews.com/new-products/article/21281199/safety-solution-for-amrs
* Universal Robots manual, safety-related functions (SW 10.13): https://www.universal-robots.com/manuals/EN/HTML/SW10_13/Content/prod-usr-man/complianceUR15/PolyX_SW/psx_safety_func.htm
* Wind River, KUKA success story: https://www.windriver.com/success-stories/kuka
* Emerald, Distributed real-time control architecture for electrohydraulic humanoid robots (2024): https://www.emerald.com/insight/content/doi/10.1108/RIA-01-2024-0013/full/html
* Red Hat blog, humanoid robots and an enterprise-grade foundation, 2026-05-05: https://www.redhat.com/en/blog/research-lab-factory-floor-why-humanoid-robots-need-enterprise-grade-foundation
* heise online, Unitree H1 incident, 2025-05-07: https://heise.de/-10374403
* Robotics & Automation News, Figure AI lawsuit, 2025-11-26: https://roboticsandautomationnews.com/2025/11/26/former-figure-ai-engineer-at-claims-companys-humanoid-robots-powerful-enough-to-fracture-human-skull/96962

Search summary only (S, not opened; re-check before quoting): ISO/IEC TS 22440-1 project page https://www.iso.org/standard/89535.html (HTTP 403 when we tried to open it); A3 article on TS 22440 https://www.automate.org/robotics/news/the-emerging-direction-of-iso-iec-ts-22440 (HTTP 403).
