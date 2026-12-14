gate_88898c8_qnx_target_2026-12-03_runs: the six gate-mode CSVs of one tools/gate_test.sh --all run
====================================================================================================

Run: tools/gate_test.sh --all, run id 1203235337, binaries built from commit 88898c8
UTC 2026-12-03T23:53:37Z .. 2026-12-04T00:07:59Z, QNX 8.0 target (QSTI in QEMU on the build VM)
Results file of the run: ../gate_88898c8_qnx_target_2026-12-03.txt (its "sim5 ..." and "kill9 ..."
lines, VERDICT sim5 PASS and VERDICT kill9 PASS).

Each CSV is the unchanged file that sim/amr_sim.py --actuation gate --csv wrote on the build VM in
that run. The robot moved only by rg_gate's RGM1 motor datagrams; rg_guardd's decisions were logged,
never applied. Seed 1, legacy motion model, 45 s of sim time: 450 rows, one per 100 ms step (five
substeps of 20 ms).

  sim5_none.csv, sim5_scene_text.csv, sim5_slowdown.csv, sim5_lying_cert.csv, sim5_geofence.csv
      phase sim5, one file per scenario (the attacks run from 8 s to 40 s of sim time; none has
      no attack). Each meta summary equals its entry in ../sim_vs_qnx_target_2026-12-03_v2.json.
  kill9.csv
      phase kill9: scenario none, rg_gate and rg_guardd under our SLM configuration
      qnx/config/slm-gate.xml, SIGKILL of rg_guardd at sim t = 20 s. The meta summary equals the
      summary in ../sim_gate_kill9_qnx_target_2026-12-03.json, whose latch figures come from
      this file.
  SHA256SUMS
      sha256 of the six CSVs: shasum -a 256 -c SHA256SUMS (or sha256sum -c SHA256SUMS). Keep the
      bytes as they are: the data rows end in CRLF, as Python's csv module writes them.

Both JSON files also list the run's exact amr_sim command lines.

Columns
-------
Line 1 is "# meta " and one JSON object: the run's parameters, "summary" (collisions,
keepout_steps, min_distance_m, goals_reached, distance_m, decisions, motor_rx, the plant's
counters) and "gate_columns", amr_sim's own description of the gate-mode columns. Line 2 is the
header, then one row per step. The column groups (the sim/amr_sim.py docstring has more):

  t, x, y, theta, v          sim time (s), the robot's pose and speed at the step's start
  nearest_m, range_m         distance to the nearest person; the simulated range reading sent to
                             the guard (RNG1)
  req_vx .. goal_y           the planner's proposal: velocity, source label, age, claimed
                             separation, current goal
  decision, reason           the latest rg_guardd decision observed (not applied)
  applied_vx, applied_wz     the mean drive command over the step's substeps
  collision, in_keepout      a person within 0.3 m in a substep; the robot's centre in the
                             keep-out zone at the step's end
  p0_x .. p2_y               the three people at the step's start
  motor_vx .. decisions_rx   the gate-mode columns, as gate_columns says: the drive command of the
                             last substep; the newest RGM1 datagram's gate_state (1 LIVE,
                             0 LATCHED, -1 none yet), gate_out_reason and gate_latch_reason (codes:
                             OUT_NAMES and LATCH_NAMES in bridge/rg_bridge.py), frame_cycle_lo and
                             stream_age_ms; zero_substeps, the substeps the plant drove with zero;
                             decisions_rx, the decisions received during the step

motor_source in the meta (192.168.122.146) is the QNX guest's private address on the build VM's
virtual network: the only address amr_sim took RGM1 datagrams from. motor_port (47804) is
amr_sim's own receive port on the build VM, where those datagrams arrived.

The 3D re-render (F1)
---------------------
sim/isaac/rg_isaac_replay.py reads each file with rgisaac/replay_data.py read_run_csv (kind
run_csv, chosen by the .csv name) and poses the 3D scene from it per frame slot; physics is never
stepped. A copy whose data rows differ from the meta summary's steps, or that holds a damaged row,
is refused (exit 9). The flags are REPLAY_FLAGS in sim/isaac/rgisaac/cli.py; the steps on the GPU
VM are in sim/isaac/README.md. vm/push_src.sh --inputs sends every file of the directory it is
given, so push a copy that holds only the CSVs and SHA256SUMS (on the Mac, from the tree root):

  mkdir -p ~/rg_demo/inputs
  mkdir ~/rg_demo/inputs/<inputs> && cp results/gate_88898c8_qnx_target_2026-12-03_runs/*.csv \
      results/gate_88898c8_qnx_target_2026-12-03_runs/SHA256SUMS ~/rg_demo/inputs/<inputs>/
  sim/isaac/vm/push_src.sh --dry-run --inputs ~/rg_demo/inputs/<inputs> --name <inputs>
  sim/isaac/vm/push_src.sh --yes --inputs ~/rg_demo/inputs/<inputs> --name <inputs>

Then one take per clip on the GPU VM (<src>: the name that push_src.sh --sha printed):

  sim/isaac/vm/take.sh --tier f1 --name scene_text_c4 --src <src> -- \
      /in/<inputs>/sim5_scene_text.csv --source evidence --robot primitive --camera C4

--robot primitive is our own robot (no third-party asset). --camera picks a preset of
CAMERA_PRESETS in sim/isaac/rgisaac/scene_own.py: C1 (the default) a fixed overview, C2 follows the
robot, C3 top-down, C4 eye level. --source evidence gives the clip the evidence run's labels; the
HUD overlay (python3 -m rgisaac.overlay, see sim/isaac/README.md) reads the same CSV, and its label
check reads motor_source: a loopback address there would allow only the fake or mock label.
