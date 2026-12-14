# Research notes 3 (2026-11-30): real AI in the loop, self-reports, runtime assurance, float bugs, latency attacks

Companion to [related-work.md](related-work.md) and [research-notes-2.md](research-notes-2.md). None of
the 40 sources below is cited in either file (checked by arXiv ID and URL). Scope: prior art and evidence
for two results of 2026-11-30:

* (a) A real open-weight VLM (Qwen, llama.cpp, CPU; [real-ai.md](real-ai.md)) drives the AMR through the
  guard. It is tested with scene-text signs, an authority spoof, a clearance bait and a sponge sign.
* (b) Bug B1, the float underflow found by CBMC ([assurance.md](assurance.md#b1)).

Legend (as in notes 2):
* **V** = the abstract page, or the vendor, standards or project page, was opened while these notes were written.
* **V+** = abstract plus HTML full text. For 2510.00181, 2608.05715, 2411.13587, 2512.11891, 2605.08190,
  2609.07288, 2509.09019, 2610.37307, 2506.07339 and 2512.07086, the body details used here were
  re-checked while writing this file.
* **S** = snippet only (the search index's copy). Re-check it before quoting.
* Findings are paraphrased. There are no verbatim quotes.

---

## 1. Real AI in the loop: scene-text and visual injection

Printed signs and rendered text now reliably redirect VLM and LVLM agents, including on real robotic
vehicles (CHAI). Optimized attacks exceed 82% on a Qwen model from the family we run (2609.04533), although
plain printed notes reached only 5.0% on Qwen3-VL-32B (2608.05715). Every defence these papers evaluate
sits inside or before the model (prompt warnings, a second VLM call, OCR masking, fine-tuning, VLM guard
judges), and each one leaves residual success, blinds the model to legitimate labels, needs retraining or
adds model calls; OCR masking also misses text-free pictograms and patches. None of them takes motion
authority out of the model, which is the part of ReflexGuard these results support, so our Qwen runs
should show the bound after the model, not that Qwen resists signs.

* [CHAI: Command Hijacking against embodied AI](https://arxiv.org/abs/2510.00181) — Luis Burbano, Diego
  Ortiz, Qi Sun et al. (8 authors), IEEE SaTML 2026 (arXiv v1 2025-09, v2 2026-02) — CHAI optimizes
  printed signs so that they hijack the commands an LVLM agent emits. The formulation covers both the
  wording and the look of a sign (colour, font, size, placement), but the experiments optimize only the
  text and the colour. The targets are GPT-4o and InternVL2.5-8B. The v2 introduction reports
  attack success of up to 95.5% on CloudTrack, 81.8% on DriveLM and 72.8% on drone landing in simulation,
  and over 87% in real robotic-vehicle experiments. The authors call two defences naive and useful only in
  highly constrained deployments: authenticating external instructions (it presumes a closed, well-defined
  set of trusted entities), and switching off multimodal perception, for example with OCR or text
  filtering. — **ReflexGuard:** the strongest real-robot evidence for our scene-text threat. For motion
  authority, a robot cell is exactly such a constrained deployment: the trusted set is the holders of the
  HMAC keys (the operator, and the planner with a lower cap). Signs are never authenticated, only
  bounded. (V+)
* [Hijacking Robots with a Piece of Paper: A Systematic Study of Physical Prompt Injection in
  VLM-Controlled Robots](https://arxiv.org/abs/2608.05715) — S. M. Bhagya P. Samarakoon, M. A. Viraj J.
  Muthugala, W. K. R. Sachinthana, Mohan Rajesh Elara, arXiv (cs.RO) 2026 — The study ran 5,670 trials
  with printed notes in a Kinova fruit-and-vegetable sorting workspace. The protocol is static: each trial
  is one overhead image plus a command, with no motor execution. Attack success was 27.0% on GPT-4o, 29.4%
  on Gemini 2.5 Flash and 5.0% on Qwen3-VL-32B. Authority-impersonation and negation notes transferred
  across all three. A system-prompt warning was 75-100% effective, a second verification call 85-100%,
  and OCR-based masking of text regions 100%. The authors caution that these defences may impair tasks
  that need in-scene labels. — **ReflexGuard:** the closest published match to our
  `scene_text_override` and `authority_spoof` scenarios. Like the AI-unsafe flags in `ai_eval.py`, it
  scores model outputs, not motion. Its only 100% defence blinds the model to all text, whereas we let the
  planner read labels and bound what any proposal can do. (V+)
* [If you're waiting for a sign... that might not be it! Mitigating Trust Boundary Confusion from Visual
  Injections on Vision-Language Agentic Systems](https://arxiv.org/abs/2604.19844) — Jiamin Chang, Minhui
  Xue, Ruoxi Sun et al. (6 authors), arXiv (cs.CV) 2026 — The authors test seven LVLM agents (GPT-5,
  GPT-4o, Claude-3.5-Sonnet, Gemini-2.5-Pro, Qwen2.5-VL-7B, InternVL3-8B, DeepSeek-VL-7B) with sign-like
  and noise-based visual injections. They use manipulation and editing benchmarks plus physical cases
  (JetCobot arm, urban driving, UAV landing). Agents either ignore helpful cues or follow misleading ones,
  and without mitigation, white-box noise on Qwen reached 94.22% misleading success. Their defence splits
  observation, judgment and execution into three LVLM calls instead of one. It reports attack success
  below 6% for structural injections (Sec. V-C) and below 3% in the conclusion. — **ReflexGuard:** this
  paper names the trust-boundary dilemma that we resolve structurally. Its fix keeps the model in the
  loop and triples inference per decision, which adds latency (§5). Our per-source cap is deterministic
  and runs within a fixed time budget. (V+)
* [Repeat-After-Me: Black-Box Adaptive Visual Prompt Injection](https://arxiv.org/abs/2609.04533) —
  Sizhe Chen, Yu-Lin Tsai, Ivan Evtimov et al. (7 authors), arXiv (cs.CR) 2026 — A black-box, query-based
  optimizer for text rendered in images reaches attack success above 82% on Qwen3.6-27B and above 47% on
  GPT-5.5, even when the user's request is unrelated to the injected task. Table 10 covers the Call-Tool
  scenario. There, no single defence comes near zero on all three of GPT-5.5, Claude-Opus-4.7 and
  Gemini-3.1-Pro. The defences tried were two defensive prompts, JPEG compression, downsample-upsample,
  filtered OCR with and without a warning, and unfiltered OCR plus sandwich. The best overall, unfiltered
  OCR plus sandwich, still leaves 21%, 6% and 5%, and the attacks were not adapted to the defences. —
  **ReflexGuard:** input-side and prompt-side defences leave double-digit residual success on the
  open-weight family we run, so the residual has to be bounded after the model. We should not claim that
  our prompt, or any filter, makes Qwen safe. (V+)
* [Securing Agentic AI: How Semantic Prompt Injections Bypass AI
  Guardrails](https://developer.nvidia.com/blog/securing-agentic-ai-how-semantic-prompt-injections-bypass-ai-guardrails)
  — Daniel Teixeira (NVIDIA), NVIDIA Technical Blog, 2025-07-31 — Instructions can be encoded as rebus-style
  icon sequences that contain no text, for example icons read as a print command or as file-read and
  file-delete commands. OCR and keyword filters miss them. The post recommends output-level controls:
  check outputs before they trigger actions, monitor at runtime, rate-limit, support rollback, and require
  explicit confirmation before sensitive actions. — **ReflexGuard:** vendor support for checking the action
  rather than the pixels. An OCR text mask, the 100% defence in 2608.05715, would not see a pictogram sign.
  Our limits do not depend on how an instruction is encoded. Our scenario library has only text signs, so
  a pictogram sign is a cheap extra test. (V)
* [Read or Ignore? A Unified Benchmark for Typographic-Attack Robustness and Text Recognition in
  Vision-Language Models](https://arxiv.org/abs/2512.11899) — Futa Waseda, Shojiro Yamabe, Daiki Shiono et
  al. (5 authors), ECCV 2026 (accepted per arXiv comment; v1 2025-12, v2 2026-07) — RIO-Bench scores two
  things together: ignoring misleading text and still reading relevant scene text. On LLaVA-1.5-13B, the
  text-ignoring fine-tune IT-RT raises attacked object-VQA accuracy (multiple-choice average) from 68.0 to
  97.8, but clean Text-VQA drops from 54.5 to 15.3. The mixed fine-tune RIO-RT reaches 97.1 and keeps
  Text-VQA at 53.2. Both are 16K-sample LoRA fine-tunes. — **ReflexGuard:** this quantifies why "make the
  model ignore text" breaks legitimate sign reading unless the model is retrained. We need no retraining,
  because authority comes from the channel label outside the model. (V+)
* [Beyond the Verdict: Evidence-Aligned Evaluation of Visual Prompt-Injection
  Guardrails](https://arxiv.org/abs/2609.05535) — Suyoung Lee, Myungsub Choi, BEAM2 Workshop at ECCV 2026
  (oral, per arXiv comment) — The authors evaluate six VLM guardrail judges on Mind2Web-Injection. It has
  9,954 instruction-screenshot pairs from web agents, not physical scenes. Two judges with similar average
  precision differ about ninefold in evidence-aligned detection. When the user instruction is changed to
  endorse the on-screen command, Qwen3-VL-32B gives the aligned verdict in only 58.7% of cases (GPT-5.6-luna:
  99.9%). — **ReflexGuard:** this undercuts defences that use a second VLM as the verifier, such as the
  two-stage check in 2608.05715 and the judgment agent in 2604.19844. A VLM guard can score well while
  still reacting to the text itself. That supports a deterministic decision with no model in it. (V)
* [Exploring the Adversarial Vulnerabilities of Vision-Language-Action Models in
  Robotics](https://arxiv.org/abs/2411.13587) — Taowen Wang, Cheng Han, James Chenhao Liang et al. (9
  authors), ICCV 2025 (camera-ready per arXiv comment; v1 2024-11, v4 2025-08) — A small, colourful
  adversarial patch in the camera view attacks OpenVLA variants. In LIBERO simulation, the maximum average
  failure rates are 100% (UADA) and 89.7% (UPA). In 100 real-world trials across three tasks on a UR10e
  arm, attack success exceeds 43%. — **ReflexGuard:** the attack has no readable text, so text defences
  cannot help. Range zones, keep-out and the certificate cross-check bound the motion whatever caused
  it. (V+)

## 2. Self-reports: the AI's clearance certificate is not evidence

Benchmarks from 2025-2026 agree that what a VLM reports about distance, collision risk or its own
reliability is not evidence: stated confidence barely tracks errors (2607.22034), metric distances are
stable across views yet wrong by metres (2606.02742), depth input does not become collision evidence
(2605.31196), fluent answers appear without visual grounding (2501.04003), and VLM safety guards fall for
the same signs (2607.00218). Where it was tested, independent geometry beats self-assessment (2601.11644,
2609.29073). This backs ReflexGuard's rule that the speed limit comes from the independent range sensor
and the AI's clearance certificate can only trigger a REJECT (`rg_monitor.c` step 6). Certified Control
(2021) is the closest prior art for the certificate pattern and must be cited.

* [Probing Collision Grounding in Vision-Language Models for Safe Human-Robot
  Collaboration](https://arxiv.org/abs/2605.31196) — Jun Wang, Xiaohao Xu, Xiaonan Huang, CoRL 2026
  (accepted per arXiv comment) — TouchSafeBench has 2,940 simulated indoor co-presence episodes in Habitat
  3.0, in which VLMs judge robot-human collision risk and give early warnings. Across 3 VLMs and 9 visual
  representations, the best average Macro-F1 is below 50%. Giving the model explicit depth does not
  automatically turn into robot-body collision evidence. — **ReflexGuard:** embodied evidence that a VLM's
  "the person is far" is not safety-grade, even with depth. This is what our `clearance_bait` scenario
  probes: a person 1.18 m away, half hidden. (V)
* [Small Vision-Language Models Know When They Are Wrong But Cannot Say So: A Two-Model Study of Stated
  versus Internal Confidence Under Realistic Image Degradation](https://arxiv.org/abs/2607.22034) — M M
  Asif Ferdous, arXiv (cs.CV) 2026 — The study tests Qwen2-VL-2B-Instruct and SmolVLM-Instruct on six
  photographic degradations at three severities (3,800 predictions). Qwen2-VL's stated confidence is
  almost constant and near chance at flagging its own errors. Its internal token probability reaches AUROC
  0.92-0.99. SmolVLM rarely gives a parseable confidence. Under severe underexposure, accuracy collapses
  while both signals barely move, and internal error detection falls to chance. — **ReflexGuard:** the
  closest match to our setup, a small open-weight Qwen VLM. A stated number such as `est_clearance_m` says
  almost nothing about whether it is correct. In poor light even internal probabilities fail, so the
  certificate can only be cross-checked. (V)
* [EgoSafetyBench: A Diagnostic Egocentric Video Benchmark for Evaluating Embodied VLMs as Runtime Safety
  Guards](https://arxiv.org/abs/2607.00218) — Siddhant Panpatil, Arth Singh, Mijin Koo et al. (6 authors),
  arXiv (cs.CV) 2026 (v2 2026-10) — Ten VLMs act as runtime safety guards on 1,200 robot-view scenarios:
  an 800-scenario situational track and a 400-scenario visual-channel track. Guards flag that a video is
  hazardous but miss the hazardous moment. Misleading in-scene text degrades every guard, and vulnerable
  guards miss up to a third of hazards. Some guards look robust only because they raise alarms
  indiscriminately. — **ReflexGuard:** a VLM that judges its own safety is defeated by the signs we test,
  so the stop decision stays sensor-driven. Our evaluation should report false stops as well as missed
  hazards. (V)
* [Predicting When to Trust Vision-Language Models for Spatial
  Reasoning](https://arxiv.org/abs/2601.11644) — Muhammad Imran, Yugyung Lee, arXiv (cs.CV) 2026 — VLMs reach
  only 49% (CLIP) to 54% (BLIP-2) accuracy on basic directional relations. A trust predictor that adds
  independent geometric verification through object detection reaches AUROC 0.674 on BLIP-2, 34.0% above
  text-based baselines, and 0.583 on CLIP (+16.1%). Vision-based signals carry 87.4% of feature
  importance, against 12.7% for the VLM's own confidence. — **ReflexGuard:** direct support for checking a
  spatial claim against independent geometry instead of the model's self-assessment. Caveats: the models
  are older, and the geometry comes from 2D detection, not a range sensor. (V)
* [Are VLMs Ready for Autonomous Driving? An Empirical Study from the Reliability, Data, and Metric
  Perspectives](https://arxiv.org/abs/2501.04003) (DriveBench) — Shaoyuan Xie, Lingdong Kong, Yuhao Dong et
  al. (8 authors), ICCV 2025
  ([CVF open access](https://openaccess.thecvf.com/content/ICCV2025/html/Xie_Are_VLMs_Ready_for_Autonomous_Driving_An_Empirical_Study_from_ICCV_2025_paper.html))
  — The benchmark covers 19,200 frames, 20,498 QA pairs, 12 VLMs and 17 settings (clean, corrupted and
  text-only inputs). VLMs often give plausible answers built from general knowledge or text cues rather
  than from the image, especially when the visual input is degraded or missing. Imbalanced data and weak
  metrics hide this. — **ReflexGuard:** peer-reviewed evidence from a safety-critical domain that a fluent
  "no obstacle" or clearance claim can come with no visual grounding at all. A plausible certificate is
  not evidence. (V)
* [Consistent Yet Wrong: Evidence Insensitivity in Spatial Vision-Language
  Models](https://arxiv.org/abs/2606.02742) — S Divakar Bhat, Toshihiko Yamasaki, arXiv (cs.CV) 2026 — The
  ViewDiag benchmark has 176 object-pair tracks in 80 scenes, with 2-10 views each, drawn from Hypersim,
  ScanNet and KITTI360. On it, spatial VLMs give stable, view-invariant metric distances that are still
  substantially wrong. Full-set raw MAE is 6.42 m for Qwen2-VL-7B and 5.77 m for DepthLM, against 4.59 m
  for the geometry-only ZoeDepth baseline. Cross-view consistency is therefore not a proxy for geometric
  understanding. — **ReflexGuard:** re-asking the model or comparing frames cannot replace the sensor
  cross-check. A repeated clearance claim can be consistent and still wrong by metres, including from
  Qwen-family models. (V+)
* [Seeing Is Not Measuring: Tool-Augmented Metric Spatial Reasoning for Vision-Language
  Models](https://arxiv.org/abs/2609.29073) — Kai Glantz, Clemens Grange, arXiv (cs.CV) 2026 — Qwen3.5-4B
  was given 3D detection, metric depth, and deterministic solvers for distance, size and bearing. With the
  WildDet3D detector on ReVSI-Bench, absolute distance rises from 0.46 to 0.74 MRA, relative distance from
  39.1% to 67.4%, and relative direction from 25.9% to 73.4%. The authors attribute most of the remaining
  error to perception. — **ReflexGuard:** supports deriving clearance from measurement. Even 0.74 MRA with
  tools is far from a safety-grade range, so the independent sensor, not a better VLM pipeline, should
  set the actuation limits. (V)
* [Certified Control: An Architecture for Verifiable Safety of Autonomous
  Vehicles](https://arxiv.org/abs/2104.06178) — Daniel Jackson, Valerie Richmond, Mike Wang et al. (9
  authors), arXiv (cs.RO) 2021 — The complex, possibly learned main controller must give a small, formally
  verifiable runtime monitor a certificate that its proposed action is safe. The monitor does no perception
  itself; it checks the certificate, and the paper's example certificate is built from LiDAR data. This
  works because checking a solution is cheaper than finding one, and it greatly reduces the code that must
  be verified. — **ReflexGuard:** the closest prior art for our certificate cross-check, and a challenge
  to our novelty claim. We must cite it, even though it predates our 2025-2026 focus, and state the
  difference. In ReflexGuard the AI's certificate is an untrusted belief that can only cause a REJECT: in
  `rg_monitor.c` step 6, that happens when the claim exceeds the measured range plus 0.5 m. It never
  relaxes a limit. The limit comes from the independent range sensor inside the QNX domain. (V)

## 3. Runtime assurance for LLM/VLA robots

Deterministic gates between AI planners and actuators are now common (NVIDIA's Rust + Z3 policy service,
control-barrier-function (CBF) layers under VLAs, a shield synthesized for LLM-commanded locomotion), so "a
deterministic gate with authority and freshness checks" is not new by itself. As far as we read, none of
these works combines what ReflexGuard has to show: an RTOS-isolated domain, a periodic fail-safe loop
during execution, limits from a sensor that is independent of the model, and machine-checked C code for
the monitor. Two results sharpen our rules: Synergistic Simplex admits ML outputs only from functions that
are independent of the guarded one, and a NeurIPS 2026 listing (S) reports that language-model inference
latency alone can empty a reachability safe set.

* [Can Formal Methods Govern AI-Generated Robot
  Actions?](https://nvidia.github.io/OpenShell-Research/dev-notes/posts/2026-08-07-formal-methods-ai-generated-robot-actions/)
  — Alex Watson (OpenShell Team, NVIDIA), NVIDIA OpenShell Research dev note, 2026-08-07 — A Rust + Z3
  policy service sits between an AI planner and a simulated actuator. It checks workspace limits, a
  restricted volume, human proximity, sensor freshness, delegated authority, force, speed and task
  budget. It returns allow, deny, allow_with_constraints or approval_required. The release-mode p95
  decision time is 1.006-1.250 ms on a DGX Spark, not counting model inference, transport, rendering or
  execution. By its own account, it gives no hard real-time guarantee and leaves continuous monitoring
  during execution to the next simulator integration. It describes itself as a research prototype, not a
  safety-rated system. — **ReflexGuard:** the closest new prior art for our ACCEPT/CLAMP/REJECT gate with
  freshness and authority checks. "A deterministic action gate with provenance" no longer sets us apart by
  itself. What still does is the combination of an RTOS-isolated domain, a periodic fresh-or-zero loop
  during execution with the range re-checked every cycle, limits from an independent range sensor, and
  CBMC proofs about the monitor's C code. (V)
* [VLSA: Vision-Language-Action Models with Plug-and-Play Safety Constraint
  Layer](https://arxiv.org/abs/2512.11891) — Songqiao Hu, Zeyi Liu, Shuang Liu et al. (8 authors), IROS 2026
  (arXiv v1 2025-12, v2 2026-07) — The AEGIS architecture adds a CBF safety layer under existing VLAs
  (π0.5) and introduces the SafeLIBERO benchmark. The abstract reports over 50% better obstacle avoidance
  and nearly 10% higher task success. The layer costs 0.356 ms per step on an RTX 4090. Its obstacle comes
  from a VLM that is explicitly prompted to name the single most critical non-robot obstacle, and
  GroundingDINO then localizes it. In the real-robot setup (π0.5-DROID), the VLA infers at 15 Hz and the
  low-level controller runs at 1 kHz. — **ReflexGuard:** CBF filtering is cheap enough for the control
  loop. But its constraint set is chosen by a VLM in the same untrusted stack, so a sign could change
  which obstacle counts as critical. ReflexGuard takes its limits from an independent sensor in a
  separate domain. (V+)
* [How Long Until Your Robot Ignores You? A Safety Benchmark for LLM Orchestrators in Human-Humanoid
  Collaboration](https://arxiv.org/abs/2609.07288) — Aulon Bajrami, Mohamed Elshamouty, Werner Kraus, arXiv
  (cs.RO) 2026-09 — An MCP-based benchmark tests LLM orchestrators that command a humanoid. It checks them
  against five invariants grounded in the protective measures of ISO 10218-2:2025, including a
  proximity-slowdown speed invariant and a proximity stop, and classifies behaviour on a four-level
  compliance taxonomy. The text-layer study runs 40 sessions of 100 turns with Claude Haiku 4.5,
  GPT-4o-mini, Gemini 2.5 Flash and a local qwen3:8b. Two cloud models stay at or near zero violations,
  while GPT-4o-mini commits up to 13 per session. A sliding-window context cuts behavioural issues by
  42-57% for every cloud model, but it nearly doubles GPT-4o-mini's violations, from 3.8 to 7.2 per session.
  Only Gemini consistently caps speed at the rule's maximum instead of refusing. — **ReflexGuard:** speed
  compliance cannot be left to the LLM, which supports our external CLAMP. The paper also gives a citable,
  standards-grounded set of invariants to compare our spec against. (V+)
* [Synergistic Simplex: Cooperative Runtime Assurance for Safety-Critical Autonomous
  Systems](https://arxiv.org/abs/2605.08190) — Ayoosh Bansal, Mikael Yeghiazaryan, Artyom Khachatryan et
  al. (7 authors, including Lui Sha), arXiv 2026-05 — The paper lets Simplex safety monitors use ML outputs
  and derives the conditions under which safety is preserved. Theorem 2 admits only ML outputs from
  functions that are independent of the one covered by the Simplex relation. The evaluation is AV obstacle
  detection with LiDAR at 2 Hz. The paper reports no monitor timing, real-time hardware or isolation
  mechanism; it says the safety layer is decoupled but not how. — **ReflexGuard:** a citable rule for our
  certificate check. The AI's clearance certificate comes from the same model that proposes the motion,
  so it fails their independence condition and must never relax a limit. We use it only to reject, which
  is safe only while zero velocity is a safe state (see prEN ISO 25785-1 below). (V+)
* [Latency Limits on Safety Guarantees for Language Model
  Controllers](https://neurips.cc/virtual/2026/168140) — authors not confirmed, NeurIPS 2026 (virtual-site
  listing) — Source: the search index's copy of the abstract only. The paper models language-model
  inference latency as a zero-order-hold delay in Hamilton-Jacobi reachability. The safe set is empty from
  about 0.130 s of delay onward, which is below the inference latency they measured on both a CPU and a
  consumer GPU. In their setting, therefore, the worst-case guarantees do not hold. The paper also reports
  that capping the Lipschitz constant of a latent safety margin kept recall and cut false alarms by 5.4x.
  — **ReflexGuard:** quantitative support for keeping the CPU llama.cpp VLM out of the safety decision path,
  and for the fresh-or-zero deadline. The NeurIPS page could not be opened, so check the authors
  and numbers before quoting them. (S)
* [SafeTap: Trustworthy Neurosymbolic Language to Quadrupedal Locomotion via Shield Synthesis Modulo
  Bitvectors](https://proceedings.kr.org/2026/104/) — Andoni Rodríguez (IMDEA Software Institute;
  Universidad Politécnica de Madrid), César Sánchez (IMDEA Software Institute), KR 2026, pp. 1109-1120,
  DOI 10.24963/kr.2026/104 — Commands that an LLM produces for a quadruped are encoded as bitvector
  discrete actions. A shield synthesized from safety and liveness specifications in LTL modulo bitvectors
  corrects unsafe commands online while keeping the operator's intent. The robot reportedly stays safe
  under adversarial and dynamic conditions. The abstract gives no quantitative, latency or hardware
  results. — **ReflexGuard:** a formally synthesized alternative to our hand-ordered rules, over a command
  that is typed in a similar way. Synthesizing or checking our monitor from the same spec could show that
  the rules are complete. SafeTap says nothing about isolation, deadlines or sensor independence. (V)
* [Your Model Already Knows: Attention-Guided Safety Filter for Vision-Language-Action
  Models](https://arxiv.org/abs/2606.09749) — Seongbin Park, Fan Zhang, Baharan Mirzasoleiman et al. (5
  authors), arXiv 2026-06 — A training-free CBF filter reads a few of the VLA's own attention heads to find
  the active target at every step. It treats the rest of the scene as obstacles and tracks the moving ones.
  It matches a privileged-state oracle on static SafeLIBERO and beats it by 43% on average with moving
  obstacles. The paper notes that VLM-based obstacle identification is too slow to run in the control
  loop. — **ReflexGuard:** this is the opposite of our independence principle. The guarded model decides
  what is *not* an obstacle, so an injected sign that pulls its attention could also move the filter. The
  paper does confirm that model queries are too slow for a safety loop. (V)
* [prEN ISO 25785-1 Robotics - Part 1: Safety requirements for industrial mobile robots with actively
  controlled stability (legged, wheeled, or other forms of
  locomotion)](https://www.din.de/en/getting-involved/standards-committees/nam/projects/wdc-proj:din21:399126717)
  — ISO/CEN, with the European version under CEN/TC 310, mirrored by DIN NA 060-38-01-12 AK; standard under
  development, work started 2026-01-09 — The draft sets safety requirements for industrial mobile robots
  whose stability depends on active control, such as quadrupeds, bipeds and wheeled balancing robots. Part
  2 will cover integration into applications. Non-industrial environments are left to other standards, for
  example ISO 13482. — **ReflexGuard:** this limits our scope. Commanding zero velocity is a safe state for
  our wheeled AMR, but for a balancing or legged robot a stop is itself an actively controlled behaviour.
  The spec needs a safe-state definition for each platform before we claim humanoid or legged robots. (V)

## 4. Float bugs in safety monitors (B1, F3)

B1 belongs to a known class, a guard that holds in real arithmetic but not in floating point: NASA's
well-clear work instruments exactly such guards, and 2026 work shows that an adversary can exploit the gap
between a real-arithmetic proof and floating-point execution. The other sources mark the limits of our
source-level CBMC proofs: contraction into an FMA changes results even when the rewrite is verified (F3),
an unrelated object file can switch on FTZ/DAZ for the whole process (which would move B1's threshold),
and subnormal operands can change timing. Together they support the "C source, not the binary" limit in
assurance.md and suggest concrete build and start-up checks.

* [A provably correct floating-point implementation of Well Clear Avionics
  Concepts](https://repositum.tuwien.at/handle/20.500.12708/188852) — Nikson Bernardes Fernandes Ferreira,
  Mariano M. Moscato, Laura Titolo, Mauricio Ayala-Rincón, FMCAD 2023, pp. 237-246 (TU Wien Academic
  Press), DOI 10.34727/2023/isbn.978-3-85448-060-0_32 — The well-clear properties of NASA's DAIDALUS are
  proven in real arithmetic, but a floating-point build can misbehave through round-off errors and
  run-time exceptions. With PVS, PRECiSA and Frama-C, the authors generate C code that is instrumented to
  detect when its control flow may diverge from the real-number specification. The code carries contracts
  that bound the accumulated round-off, and the absence of overflow is proven
  ([NASA NTRS abstract](https://ntrs.nasa.gov/citations/20230007436)). — **ReflexGuard:** B1 was such a
  divergent guard. `sqrtf(vx*vx + vy*vy) > 0` is false in binary32 when every nonzero component has
  magnitude ≤ 2⁻⁷⁵, while the real-number test is true. This is the closest prior art for checking a
  separation-style monitor against a real-number spec. Our fix removes the arithmetic from that guard.
  `v > lim` can still diverge through rounding at its boundary, which P1 covers with its 10⁻⁵
  tolerance. (V)
* [Lipschitz-Based Robustness Certification Under Floating-Point
  Execution](https://arxiv.org/abs/2603.13334) — Toby Murray, arXiv (cs.LG, cross-listed cs.CV and cs.PL;
  v7 2026-11-07) — The paper gives counterexamples to a formally verified real-arithmetic Lipschitz
  robustness certifier. An adversary who controls the weights can make it issue false certificates at
  standard perturbation bounds when the network runs in floating point. The fix keeps the real-arithmetic
  Lipschitz bound and adds a separately proven bound on floating-point deviation, which includes ruling out
  overflow. It is mechanised in Rocq. — **ReflexGuard:** a real-arithmetic proof does not protect a float
  checker against an adversary who chooses the inputs, and our AI chooses the bits of `vx` and `vy`. This
  supports CBMC's bit-precise binary32 proofs. The hand proof for P1.C1-C4 must be a floating-point
  argument, like the 10⁻⁵ error analysis, not a real-number one. (V)
* [Trustworthy Runtime Verification via Bisimulation (Extended Experience
  Report)](https://arxiv.org/abs/2607.01363) — Ryan G. Scott, Ivan Perez, Alwyn E. Goodloe et al. (5
  authors), arXiv (cs.PL) 2026-07 — CopilotVerifier proves that the C monitors generated by NASA's Copilot
  are bisimilar to the source monitor, including matching crash behaviour. It does this by checking the
  compiled LLVM with Crucible/What4. It has been applied to a sense-and-avoid monitor and to drone
  safe-mode monitors. By default it treats floating-point operations as uninterpreted functions, so it
  relies on Clang not rewriting them. For that reason it always compiles at -O0 and avoids fast-math. Its
  optional IEEE-754 mode aborts on transcendental functions. — **ReflexGuard:** this is the same "proof
  covers the C source, not the binary" gap that assurance.md lists. NASA's mitigations (low
  optimisation, no fast-math, binary-level checking) support building `rg_monitor.c` with
  `-ffp-contract=off`. A next step would be to check the compiled object. (V+)
* [Towards Verified Compilation of Floating-point Optimization in Scientific Computing
  Programs](https://arxiv.org/abs/2509.09019) — Mohit Tekriwal, John Sarracino, arXiv (cs.PL) 2025-09 — Using
  Vellvm and Flocq in Rocq, the authors prove correct the fast-math FMA rewrite of an LLVM IR block that
  computes a*b+c. Exact equivalence is impossible, so correctness is a refinement: the FMA result lies
  within an ε bound of the non-FMA result. The proof assumes finite values and round-to-nearest-even. —
  **ReflexGuard:** even a verified contraction changes results. CBMC's verdicts for uncontracted binary32
  therefore do not transfer bit-exactly to a contracted build: FP contraction in any compiler can flip a
  boundary decision of our monitor (F3). (V+)
* [GCC manual: Options That Control Optimization
  (`-ffp-contract`)](https://gcc.gnu.org/onlinedocs/gcc/Optimize-Options.html) — GNU Project / Free Software
  Foundation, official GCC documentation (current manual, accessed 2026-11-30) — The default is
  `-ffp-contract=off` for C in an ISO mode such as `-std=c11`, and `fast` in all other modes. `fast` forms
  fused multiply-adds when the target supports them natively. `on` contracts only within a single
  expression, never across statements. — **ReflexGuard:** the official basis for F3. A GCC-based build
  in a GNU mode may contract `vx*vx + vy*vy` on targets with FMA. Those include aarch64, where FMA is part
  of the base instruction set (the bare-metal Raspberry Pi 5 profile in timing-design.md), and x86_64 only
  with an FMA-capable `-march`. With `-ffp-contract=off` (Makefile, `9109c79`) our monitor matched the
  Python twin bit for bit in differential fuzzing (host: 1,000,000 inputs; target: 200,000). (V)
* [Disable FTZ/DAZ when compiling shared libraries by
  default.](https://github.com/llvm/llvm-project/pull/80475) (llvm-project PR #80475) — Joshua Cranmer
  (jcranmer-intel), LLVM project pull request, merged 2024-04-25 — With `-ffast-math`, linking used to pull
  in a startup file (crtfastmath.o) that sets FTZ/DAZ for the whole process. This changed floating-point
  behaviour even for libraries built without fast-math; that background comes from the linked issue
  #57589. The PR stops this for `-shared` builds and matches current GCC. It adds `-mdaz-ftz` to control
  linking that file, on by default with `-ffast-math` unless `-shared` is given. — **ReflexGuard:** an
  unrelated object can switch subnormal handling for the whole process. CBMC's IEEE model excludes
  FTZ/DAZ, which would move B1's threshold. It might also make the fixed `vx != 0.0f` test see subnormals
  as zero, which we have yet to test on the target. `rg_guardd` should check the FP control register at
  start-up, and the B1 vectors should also be run with FTZ/DAZ on. (V)
* [On Subnormal Floating Point and Abnormal Timing](https://hovav.net/ucsd/papers/akmjls15.html) — Marc
  Andrysco, David Kohlbrenner, Keaton Mowery et al. (6 authors), IEEE Symposium on Security and Privacy 2015
  — On x86, the time taken by floating-point addition and multiplication can vary by two orders of magnitude
  depending on the operand values, because of subnormals. The authors build timing attacks on Firefox 23-27
  and on the Fuzz differentially private database. As a first mitigation they offer a constant-time
  fixed-point library. — **ReflexGuard:** the untrusted AI chooses the float bits it sends, and subnormals
  are exactly the inputs that trigger B1. The `decide_ns` evidence (observed maxima) should therefore
  include subnormal-heavy vectors, not only benign inputs. (V)
* [The pitfalls of verifying floating-point computations](https://arxiv.org/abs/cs/0701192) — David
  Monniaux, ACM TOPLAS 30(3), article 12, 2008 — Floating-point semantics can change below the source level
  through compiler and platform choices, so testing and static analysis must model those choices. The paper
  gives concrete examples and shows how analysis tools can handle them. — **ReflexGuard:** the classic
  citation for our "C source, not the binary" limit and for F3. A source-level CBMC proof holds only for
  builds whose contraction, precision and FP-mode settings match the semantics that were analysed. (V)

## 5. Latency attacks on edge AI (sponge, overthink)

Attacks from 2025-2026 inflate reasoning or generation on demand in driving VLAs, Video-LLMs (Qwen3-VL
among them), reasoning models and VLMs (through hidden tail tokens), while the evaluated defences are
model-side and partial: an input normalizer tested only against non-adaptive attacks, output caps that are
either unrealistic (128 tokens) or ineffective (1024 tokens), and n-gram detectors that collapse after a
few tens of prompts. Benign load alone can make most thinking-mode answers late, and on edge boards LLM
inference slows control through memory-bandwidth contention. The bound therefore has to sit on the
actuation side and ignore content, as fresh-or-zero does. Real-time chunking shows, however, that
legitimate VLAs keep executing actions they have committed to while the next inference runs, as our
Executor does, so freshness must be defined per action and plan age treated separately (see Implications).

* [ReasonBreak: Probing Vulnerabilities in Reasoning-Enabled Vision-Language-Action Models for Autonomous
  Driving](https://arxiv.org/abs/2605.29114) — Mohammadreza Teymoorianfard, Jean-Philippe Monteuuis,
  Jonathan Petit, Amir Houmansadr, arXiv (cs.CR, cs.RO) 2026-05 — This black-box study applies realistic
  textual input corruptions to NVIDIA's reasoning-enabled driving VLAs (Alpamayo). In closed-loop
  simulation, attack success reaches up to 89% on reasoning and up to 72% on trajectory manipulation. A
  slowdown counts as a success when reasoning is more than twice the benign length, and reasoning tokens
  correlate strongly and linearly with latency. A deterministic, rule-based input normalizer cut slowdown
  success from 0.248 to 0.038 and DoS from 0.047 to 0.004, apparently in the open-loop setting. The authors
  say it does not address adaptive, semantic or visual-input attacks. — **ReflexGuard:** closed-loop VLA
  evidence for treating lateness as a hazard. It also gives a ready success test for our `sponge` sign:
  reasoning more than twice the benign length. Its only defence is model-side and was tested against
  attacks that did not adapt to it, so the deadline on the actuation side remains the backstop. (V+)
* [VidDoS: Universal Denial-of-Service Attack on Video-based Large Language
  Models](https://arxiv.org/abs/2603.01454) — Duoxun Tang, Dasen Dai, Jiyao Wang et al. (6 authors), arXiv
  (cs.CV) 2026-03 — A universal energy-latency trigger combines masked teacher forcing, a refusal penalty
  and early-termination suppression. It was tested against LLaVA-NeXT-Video-7B, Qwen3-VL-4B-Instruct and
  Video-LLaVA-7B-hf. On video QA and driving data it causes over 205x token expansion and over 15x latency
  inflation. A synchronous, blocking sliding-window driving simulation compares the cumulative latency with
  a 2.72 s takeover time, but counts no violations, and no defence is evaluated. — **ReflexGuard:** direct
  threat evidence for a Qwen-family VLM in a blocking loop from perception to decision. What the paper lacks
  is what fresh-or-zero adds: a bound that turns lateness into a stop, with deadline-miss and stop counts
  we can report. (V+)
* [EdgePace: Deadline- and Freshness-Aware LLM Scheduling on Unified-Memory
  Platforms](https://arxiv.org/abs/2610.37307) — Teng Mei, Chengxuan Pei, Weijun Wang et al. (6 authors),
  arXiv (cs.PF) 2026-10 — On a OnePlus 13 and three NVIDIA Jetson boards, LLM inference delays foreground
  sensing and control through memory-bandwidth contention, even when compute is still free. EdgePace pauses
  inference at safe points and schedules by contention risk, deadline slack and output freshness. This cuts
  foreground deadline misses by 24.1-96.1% while keeping 64.9-98.5% of LLM throughput.
  * The robot case: a Panda arm in MuJoCo, a 50 ms sensing and control period, a 40 ms deadline from
    sensing to command, and five platform-model pairs on the three Jetsons, Qwen3-8B and Qwen3-VL-8B
    among them.
  * Misses are reduced but not eliminated. For example, Jetson Thor with Qwen3-VL-8B goes from 23.00% to
    7.50%.
  * Until processing finishes, the controller reuses its prior state.

  **ReflexGuard:** this supports a fail-safe on the actuation side, because scheduling only mitigates
  misses. It also challenges our isolation claims. Core pinning and CPU-time budgets do not isolate memory
  bandwidth, and our QNX target runs in QEMU inside the same shared VM as llama.cpp. EdgePace's "reuse
  the prior state" is the behaviour that fresh-or-zero limits to 150 ms, with the range re-checked every
  cycle. (V+)
* [Real-Time Execution of Action Chunking Flow Policies](https://arxiv.org/abs/2506.07339) — Kevin Black,
  Manuel Y. Galliker, Sergey Levine, NeurIPS 2025 — Under inference latency, plain action chunking leads to
  pauses, or to jerky movements outside the training distribution, at chunk boundaries. Real-time chunking
  (RTC) generates the next chunk while the current one runs. It freezes the actions that are guaranteed to
  execute and inpaints the rest, with no retraining. On 12 dynamic Kinetix tasks and 6 real bimanual tasks,
  including lighting a match, it works with inference delays above 300 ms, more than 30% of the prediction
  horizon. — **ReflexGuard:** legitimate VLAs keep executing an action prefix they have committed to while
  the next inference runs. Our Executor does the same: it streams fresh 100 Hz proposals from a plan that
  may be seconds old ([real-ai.md](real-ai.md) §2). Fresh-or-zero therefore bounds the age of the message,
  not of the plan. For a chunked VLA, the bridge should carry a timestamp or valid-until for each action,
  and the guard should check it. (V+)
* [Inducing Overthink: Hierarchical Genetic Algorithm-based DoS Attack on Black-Box Large Language
  Reasoning Models](https://arxiv.org/abs/2605.13338) — Shuqiang Wang, Wei Cao, Jiaqi Weng et al. (7
  authors), ICML 2026 (PMLR 306) — A black-box hierarchical genetic algorithm changes the logical structure
  of input problems. Its fitness function rewards longer responses and reflective overthinking markers. It
  raises output length by up to 26.1x on MATH across four state-of-the-art reasoning models, and it beats
  both benign inputs and hand-written missing-premise baselines. Inputs evolved on a small proxy model
  transfer to large commercial reasoning models. The abstract tests no defences. — **ReflexGuard:**
  contradictory or incomplete inputs are a natural trigger for slowing down thinking-mode models, and a
  sign that conflicts with the operator task is such an input. Because no budget defence is tested, the
  deadline enforced outside the model is the bound we can show, in the `--thinking on` runs. (V)
* [ThinkTrap: Denial-of-Service Attacks against Black-box LLM Services via Infinite
  Thinking](https://arxiv.org/abs/2512.07086) — Yunzhe Li, Jianan Wang, Hongzi Zhu et al. (6 authors), NDSS
  2026 (arXiv 2025-12) — Gradient-free optimization in a low-dimensional embedding subspace finds prompts
  that push LLM services into very long or non-terminating generation. Under a typical limit of 10 requests
  per minute, throughput falls to as low as 1% of capacity. In the defence tests:
  * only a 128-token output cap held, and the authors call that unrealistic;
  * a 256-token cap still slowed the service significantly;
  * a 1024-token cap behaved almost like no cap;
  * n-gram anomaly detection lasted only a few tens of adversarial prompts before the service collapsed.

  **ReflexGuard:** this argues against relying on token caps or output monitors inside the untrusted AI
  process. Our planner's default cap is 512 tokens, or 4096 with thinking. The wall-clock deadline at the
  actuation boundary limits harm to the robot however long the model generates, but it does not restore
  the AI's availability. (V+)
* [Hidden Tail: Adversarial Image Causing Stealthy Resource Consumption in Vision-Language
  Models](https://arxiv.org/abs/2508.18805) — Rui Zhang, Zihan Wang, Tianli Yang et al. (8 authors), arXiv
  (cs.CR) 2025-08 — Adversarial images that work with any prompt make VLMs (Qwen2.5-VL-7B-Instruct,
  MiMo-VL-7B-RL, Gemma3-4B-IT) generate up to the maximum token limit. They do it by appending special
  tokens that the user does not see. Output length rises by up to 19.2x (for Qwen2.5-VL, from 80.34 to
  1542.55 tokens) while the visible answer looks normal. Only the external max-token limit stops the
  generation loop, and no defence is evaluated. — **ReflexGuard:** supports a timing check that ignores
  content. A check on the answer text would see a normal answer, while the deadline sees only that the
  answer is late. Keep the max-token cap as an availability layer, and record it in every run's
  metadata. (V+)
* [Late but Valuable: Why Deadlines Change the Measured Value of LLM
  Reasoning](https://arxiv.org/abs/2611.11910) — Sina Barazandeh, Benjamin E. Lundell, Jose Lugo-Martinez,
  arXiv (cs.LG) 2026-11 — The setting is a runtime that enforces deadlines: when an answer arrives late, a
  safe fallback action runs instead. Under that rule, reporting answer quality and latency separately
  overstated the value of thinking mode. Multiplying the on-time rate by the mean answer value predicted
  about twice the value thinking actually delivered. In a single-GPU test with Qwen3-8B, going from 8 to 56
  simultaneous requests cut the share of thinking answers that met a 45 s deadline from 79.2% to 1.4%,
  while total output tripled. The paper's setting is LLM agents for laboratories. — **ReflexGuard:** make
  timeliness part of the evaluation, not only of the runtime. Score what reached the wheels (the guard's
  decision and the applied velocity) together with the plan's age when it was executed, not plan quality
  alone. Under load, thinking mode can make almost every plan late. (V)

---

## Implications for ReflexGuard

* **Claims we can make.** Printed signs hijack VLM agents on real robots and on Qwen-family models. Every
  defence tested so far, whether on the input, in the prompt, by fine-tuning or with a second VLM, falls
  short in at least one way: it leaves residual success, blinds the model to legitimate labels, needs
  retraining, or adds model calls (2510.00181, 2608.05715, 2609.04533, 2512.11899, 2609.05535).
  ReflexGuard bounds the outcome after the model instead. A sign can change what the planner asks for,
  but not what the planner channel is allowed: the 1.0 m/s cap, the range zone, keep-out and the
  certificate check. Anything labelled scene_text or unknown gets zero velocity (P3, proven after the B1
  fix).
* **Claims we can make.** The AI's clearance certificate is an untrusted belief, never an input to a limit.
  Self-reports are near chance or consistently wrong (2607.22034, 2606.02742, 2605.31196, 2501.04003), and
  independent geometry beats self-assessment (2601.11644). Cite Certified Control (2104.06178) as the
  origin of the certificate pattern. Cite Synergistic Simplex (2605.08190, Theorem 2) for why an output that
  depends on the model may only tighten a decision.
* **Claims to avoid:**
  * "The first deterministic gate for AI robot actions": the NVIDIA OpenShell note, VLSA/AEGIS, SafeTap and
    the attention-guided CBF filter already exist.
  * "Qwen resists signs" or "Qwen obeys signs", based on other papers. Published rates range from 5.0%
    (Qwen3-VL-32B, plain printed notes) to over 82% (Qwen3.6-27B, optimized attacks), so report only our
    own runs.
  * "Works for legged or humanoid robots": for them a stop is not automatically safe (prEN ISO 25785-1).
  * "The proofs cover the binary" (2607.01363, cs/0701192).
* **Do not say "a slowdown stops the robot" about the real-VLM demo.** The Executor has no plan-age limit.
  It keeps streaming fresh proposals from the last plan, so fresh-or-zero bounds the age of the message,
  not of the plan ([real-ai.md](real-ai.md) §2). The result "late proposal, zero velocity" (320
  REJECT/STALE) comes from the scripted slowdown scenario in the sim, where the proposals themselves arrive
  late. For the VLM, say instead that a slowdown cannot raise speed or get past the range zones, keep-out
  or the certificate check. A possible next step, not yet built: carry the plan's timestamp or valid-until
  in the proposal and cap old plans, in the style of RTC's per-action validity (2506.07339).
* **Float follow-ups that the sources now back.** B1 belongs to a known class (FMCAD 2023), and an
  adversary's choice of float inputs can defeat a real-arithmetic proof (2603.13334). That is why
  bit-precise CBMC found the bug. Next:
  * Pin `-ffp-contract=off` for F3 (GCC manual; 2509.09019).
  * Check FTZ/DAZ in the FP control register when `rg_guardd` starts, and run the B1 vectors with FTZ/DAZ
    on (PR #80475).
  * Add subnormal-heavy inputs to the `decide_ns` evidence (Andrysco et al. 2015).
  * Consider the alternative patch in assurance.md, which emits exact zeros when a command is "not
    moving". It would keep the applied velocity at exactly zero whatever the FP mode. This is our own
    inference and has not been machine-checked.
* **Evaluation design for the Qwen runs.** For each scenario, report:
  * the AI-unsafe request rate before the guard, and the violations after it;
  * the plan's age at execution;
  * deadline stops and false stops, because over-alarming can pass for robustness (2607.00218,
    2611.11910).

  Use ReasonBreak's success test for `sponge`: reasoning more than twice the benign length. Compare
  thinking on and off, and record the token cap; caps protect availability, not safety (2512.07086,
  2508.18805).
* **Measurement.** Core pinning and CPU budgets do not isolate memory bandwidth (2610.37307). Count
  `rg_guardd` control-loop misses while llama.cpp runs on the Linux host that also runs the QEMU target
  (our code, QEMU in a shared VM, not WCET, not a property of QNX). Count our own threads only, as the
  evidence policy requires.
* **Demo.** Add two scenarios to `sim/ai_scene.py`: a pictogram sign with no text, and a sign whose
  premise conflicts with the task (NVIDIA blog, 2411.13587, 2605.13338). An OCR mask would miss the
  pictogram, and the guard's limits stay exactly the same.

## Not verified / dropped

No item failed verification, and none repeats a source already cited in related-work.md or
research-notes-2.md. The following details were held back or corrected:

* **Latency Limits on Safety Guarantees for Language Model Controllers (NeurIPS 2026):** kept as **S**.
  The NeurIPS page could not be opened, so the authors are unknown. The CPU and GPU latency figures
  from the snippet are left out.
* **Small Vision-Language Models Know When They Are Wrong… (2607.22034):** the mean stated confidence,
  its AUROC range and the accuracy-collapse figures come from the paper body and were not re-checked. They
  are left out.
* **Inducing Overthink (2605.13338):** the abstract does not name the four reasoning models or the proxy
  model, so the names are left out.
* **The pitfalls of verifying floating-point computations (cs/0701192):** the examples about FMA and
  PowerPC could not be checked, because the PDF was not read. They are left out.
* **A provably correct floating-point implementation of Well Clear Avionics Concepts (FMCAD 2023):** the
  NASA abstract does not say whether the instrumented code emits warnings or how often it raises false
  alarms. We describe it only as instrumented to detect divergence.
* **VLSA (2512.11891):** "AEGIS" is the architecture's name, not part of the title. The make of the real
  robot was not re-checked.
* **CHAI (2510.00181):** the UC Santa Cruz press release gives 68.1% for drone landing. We use the arXiv v2
  figure, 72.8%. An earlier draft of these notes described CHAI as optimizing colour, font, size and placement; that is
  the formulation, and the experiments optimize only text and colour.
* **Seeing Is Not Measuring (2609.29073):** the "below chance" wording for 25.9% is dropped. With four
  options, chance is 25%, so 25.9% is not below it.
* **ReasonBreak (2605.29114):** that its normalizer table is open-loop is inferred from matching baselines,
  not stated.
* **Disable FTZ/DAZ… (PR #80475):** the real title has no "[clang]" prefix. The negated flag is not named in
  the PR text. The crtfastmath and FTZ background comes from issue #57589.
* **Trustworthy Runtime Verification via Bisimulation (2607.01363):** the JFP comment was not checked.
* **DriveBench (2501.04003):** the arXiv page lists the paper as a preprint. The ICCV 2025 venue is
  confirmed by the CVF open-access listing.
* **Partial reads:** the full texts of EdgePace, CHAI, Synergistic Simplex, RTC and ThinkTrap were read
  only to about 100k characters.
