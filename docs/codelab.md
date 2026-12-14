# Codelab: Build a time-budgeted safety monitor on QNX 8.0 without Adaptive Partitioning

The finished codelab is in
[`docs/codelab/time-budgeted-safety-monitor-qnx8/time-budgeted-safety-monitor-qnx8.md`](codelab/time-budgeted-safety-monitor-qnx8/time-budgeted-safety-monitor-qnx8.md).
It is written in the format of [github.com/qnx/codelabs](https://github.com/qnx/codelabs)
and is the entry for the hackathon bonus prize "Best Codelab / Tutorial", submitted as a
pull request to that repository.

## Format required by qnx/codelabs (checked 2026-11-30)

* One folder per codelab: `markdown/<id>/<id>.md`, plus any images in the same folder.
  Contributors change **only** their own folder under `markdown/`; maintainers run
  `claat export` and regenerate `docs/codelabs-list.js` (see recent merged PR #79,
  which touched only `markdown/mender-installation-and-setup-rpi5/*.md`).
* The file starts with a metadata block (template: `markdown/markdown-template.md`),
  no blank lines inside it: `id` (= file name), `title`, `summary`, `categories`
  (1-2 topics), `tags` (exactly one of beginner / intermediate / advanced),
  `platforms` (optional), `published` (YYYY-MM-DD, set once), `featured`, `status`
  (`published` / `draft` / `hidden`), `authors`, `feedback_link`.
* Then `# Title`, and one `## Step` per page with a `Duration: M:SS` line. Claat
  callouts are written `Positive` / `Negative` followed by a `: text` line.
* Contribution guide: <https://qnx.github.io/codelabs/codelab-to-create-codelab/#0>.
  The repository has no licence file.

## What the codelab covers

Overview and licence note, host and target set-up (x86_64 Ubuntu with KVM; macOS and
ARM hosts not supported by SDP 8.0), core pinning with a runmask, high-resolution
periodic timer with `TIMER_TOLERANCE`, `PROCMGR_AID_HIGH_RESOLUTION_TIMER` and pulses,
per-thread CPU-time budget timer, the explicit thread attributes pitfall, the bounded
decision `rg_decide()`, the UDP intake and fail-safe control step, the host smoke test,
troubleshooting, and a "what you built" recap. It contains no QNX timing numbers and no
comparison with other OSes; readers only count their own program's behaviour.

## Codelab PR checklist

Before the PR:

1. [ ] Publish the ReflexGuard repository (public, Apache-2.0). The codelab's two links
       (`github.com/tfj472-sc/reflexguard`, in the Overview and in "Get the code") resolve
       once it is public.
2. [x] `tools/smoke_guardd.py`: the case "operator over robot max" expects
       `CLAMP/ROBOT_MAX`, which `rg_decide()` returns (the robot maximum, the zone and the
       operator limit are all 1.5 m/s, and the documented tie order puts `ROBOT_MAX`
       first). Done in `b8112a1`.
3. [ ] Follow the codelab once on a clean x86_64 Ubuntu host with the QSTI. Check in
       particular the two build commands (`qcc ... -lsocket -lm`), `sudo sh -c 'nohup ...'`
       on the target, and that the smoke test ends with all cases passed. Adjust the
       `Duration:` values if needed.
4. [ ] Set `authors:` to the real names and `published:` to the date the PR is opened
       (YYYY-MM-DD; never changed afterwards).
5. [ ] Optional: preview locally with Claat from <https://github.com/qnx/tools>
       (`claat serve time-budgeted-safety-monitor-qnx8.md` in the folder).

The PR:

6. [ ] Fork <https://github.com/qnx/codelabs> and clone the fork.
7. [ ] `git checkout -b time-budgeted-safety-monitor-qnx8`
8. [ ] Copy the folder:
       `cp -r <reflexguard>/docs/codelab/time-budgeted-safety-monitor-qnx8 codelabs/markdown/`
       Do not touch any other file in the codelabs repository.
9. [ ] Commit, push the branch and open a PR against `qnx/codelabs` `main`. In the
       description, mention the hackathon prize "Best Codelab / Tutorial" and that the
       codelab reports no QNX performance measurements (licence s.4.6(i)).
10. [ ] Answer reviewer comments; maintainers export the HTML.
