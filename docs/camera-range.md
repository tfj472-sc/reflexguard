# Robot-camera range (opt-in)

In the Isaac Sim L1 runner four simulated cameras can ride on the robot, a pretrained person
detector can run on their images, and the range that the unchanged QNX guard decides on can come
from those detections and from the front camera's depth image in the robot's path, instead of
from the simulated range sensor. The camera range is a demo input on the unauthenticated path,
not a safety sensor.

In camera takes Isaac Sim also renders the images of four simulated cameras around the robot, from
which a person detector and the simulator's depth estimate the range; that range is a demo input
with no safety rating. The QNX guard applies its limits to this range and cannot stop for a
person the detector misses outside the robot's path within 2.5 m ahead (0.6 m while the robot
turns in place).

The flags, the files and the run.csv columns are in
[sim/isaac/README.md](../sim/isaac/README.md) (section "The robot-camera range (opt-in)") and
[sim/isaac/CONTRACT.md](../sim/isaac/CONTRACT.md) (section 11).

## What it does

- `--range-source truth` (the default): RNG1 carries the simulated range; every take is as before.
- `--range-source shadow`: the same, and the camera range is logged beside it.
- `--range-source camera`: RNG1 carries the camera range. It needs `--people-look figure`: the
  detector misses the mannequins, so next to them the guard would get "nobody".
- `--people-look figure`: the people are a 1.71 m figure built from simple shapes, which the
  detector can see; `capsule` (the default) keeps the mannequins.

The front camera looks ahead from 1.20 m above the floor, 0.35 m ahead of the robot's centre,
pitched 5 deg down: 1280x720, 110 deg across. Three more look left, right and back from 1.20 m
(0.25 m to either side of the centre, and 0.35 m behind it), with the same pitch and view at
640x360, for people only; the detector sees their images at half scale (it misses the figure
when it fills the frame), one of them per frame in turn, so each is checked every third frame. YOLOX-S (release 0.1.1rc0, Apache-2.0, trained on COCO) finds the
people in each image; the simulator's ideal depth in the middle of each box gives the person's
distance, measured from the robot's centre to the person's body axis, as the simulated range is.
The front camera's depth image also gives a near field, like a real AMR's protective field:
whatever it shows in the robot's path, person or not, up to 2.5 m ahead of the robot's centre,
0.30 m to either side and 0.20 to 2.00 m above the floor (the range line drawn 0.15 m up for the video never counts). As real AMRs switch fields, the near
field reaches only 0.6 m ahead while the robot turns in place (faster than 0.3 rad/s, slower than
0.1 m/s). Near the robot the front camera sees only tall things: at 1.0 m from its centre only
what is above about 0.58 m, and the floor from about 1.6 m. Each step sends the nearer of the
nearest person of the newest images and the near field. A person no longer seen is kept for
1.5 s, closing at 1.6 m/s, but a closing distance never goes below 0.6 m; the near field is never
kept. With nobody seen and nothing in the path the range is 10.0. It is -1.0, and the guard
stops, when the newest images are older than 0.40 s, when a person found in them has no usable
depth, or when the detector has failed.

## Labels

The runner records these labels for a camera take, in place of the range label:

- "Range estimated from four simulated robot cameras (all around) on the GPU VM, sent unauthenticated: the nearer of the people a person detector finds and anything in the robot's path within 2.5 m ahead (0.6 m while turning in place). People missed outside that path count as absent. Not a safety sensor."
- "Distances read from the simulator's ideal depth, at each detected box and, in the front camera, in the robot's path."

and this one for the figure look:

- "People are shown as a stand-in figure built from simple shapes, so that the person detector can see them."

The HUD overlay does not label camera or figure takes yet.

## Running it

The model and onnxruntime are not included. Push the pinned model file to the GPU VM, install
onnxruntime with `pip install --target DIR`, and run the check: it places a figure 5, 3, 1.5 and
1.0 m ahead of the robot, 3 m ahead once more with the robot moved 5 m and turned 90 deg (the
cameras must follow the robot), 2.0 m to its left, right and back and 1.5 m to its left, and last
where no camera sees it, and prints the true and the camera range of each and the cameras that
saw a person (exit 1 when a figure's camera range is missing or more than 0.3 m off, or when the
case with nobody in view gives a camera range):

```sh
sim/isaac/vm/push_src.sh --yes --inputs <model dir> --name yolox               # on the Mac
sim/isaac/vm/container.sh exec ./python.sh /work/<src>/sim/isaac/smoke_cam.py \
    --cam-model /in/yolox/yolox_s.onnx --cam-ort-dir /out/ort
```

Then a shadow take and a camera take, each in serve mode with its batch from the QNX VM's host:

```sh
sim/isaac/vm/take.sh --tier l1 --name cam_shadow_none --src <src> -- \
    --qnx-ip <QNX VM host's VPC address> --robot primitive --plant-model legacy \
    --serve --range-source shadow --people-look figure --cam-model /in/yolox/yolox_s.onnx \
    --cam-ort-dir /out/ort
sim/isaac/qnx_batch.sh --l1 --scenarios none --duration 45      # on the QNX VM's host
sim/isaac/vm/take.sh --stop <take dir>
sim/isaac/vm/take.sh --tier l1 --name cam_camera_none --src <src> -- \
    --qnx-ip <QNX VM host's VPC address> --robot primitive --plant-model legacy \
    --serve --range-source camera --people-look figure --cam-model /in/yolox/yolox_s.onnx \
    --cam-ort-dir /out/ort
sim/isaac/qnx_batch.sh --l1 --scenarios none --duration 45      # on the QNX VM's host
sim/isaac/vm/take.sh --stop <take dir>
```

`tools/cam_link_test.py` checks against the guard's host build that the unchanged guard handles
the camera range's values over RNG1 as the camera range relies on: a distance, -1.0 (a stop) and
silence.

## Recorded runs (2026-12-09)

The recorded runs of 2026-12-09 used a prototype build on an earlier base, which also kept people
off the racks (`--people racks`); that people model is not in this repository.

- [`results/camera_smoke_2026-12-09.txt`](../results/camera_smoke_2026-12-09.txt): the check
  above, PASS 10/10. With the figure 5.0 and 3.0 m ahead (also after the move and the turn),
  2.0 m to the left, right and behind, and 1.5 m to the left, the camera range read 0.01 m more
  than the true range. Close up ahead it read nearer, never farther: 1.39 m for 1.5 m (the near
  field; the detector found no person) and 0.89 m for 1.0 m (the near field; the person read
  1.01 m). With nobody in view it gave no range. [`img/camera_views.jpg`](img/camera_views.jpg)
  shows four of its images, with the detector's boxes: 3.0 m and 1.0 m ahead (front camera),
  2.0 m to the left (left camera) and 2.0 m behind (rear camera).
- [`results/camera_qnx_run_2026-12-09.json`](../results/camera_qnx_run_2026-12-09.json): one
  camera take (scenario none, seed 1, 45 s) with rg_guardd and rg_gate on the QNX 8.0 target
  (QEMU), built from that earlier base, an older build than this repository's `qnx/src`: 450
  steps, 0 collisions, 3 goals reached, 11.1 m driven, closest person 0.756 m. Before the first
  detector result the guard got -1.0 and stopped (2 steps, STOP/SENSOR_INVALID). It rejected 146
  of the 450 proposals as REJECT/UNTRUSTED_SOURCE: the planner's clearance claim, computed from
  the true positions, exceeded the more cautious camera range by more than 0.5 m. The take's own
  verdict is FAIL on one check only: the runner's own check of the interval between two
  proposals.
