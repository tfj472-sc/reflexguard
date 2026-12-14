# Commit IDs in these docs

The docs and the results files name commits of our development repository by a short ID, for
example `3cdf619`, and some results file names carry one
(`results/gate_3cdf619_qnx_target_2026-12-11.txt`). The public repository holds the tree as one
commit: our development history (from 2026-11-30) is not published, so these IDs cannot be
looked up here. Read each one as the state of the code that the citing file describes.

**What you can still check.** Git names every file and folder by a hash of its content, so a
path that has not changed since a commit has the same ID in any repository. The latest runs on
the QNX target ([`results/README.md`](../results/README.md): gate test 13/13, link tags 6/6,
regression 7/7; the `results/*_3cdf619_*` files) built commit `3cdf619`. These paths are the same
here as in that commit; `git rev-parse HEAD:<path>` prints the ID (`qnx/proofs/` has one file
more; see below the table):

| Path | ID in `3cdf619` |
|---|---|
| `qnx/src/` (daemons and safety core) | `d25e0fa351906fcb174b76910c554ed9e67ea5e1` |
| `qnx/tests/` | `d74c07d48e21c742f6a97ce66ec509ec34c42a0c` |
| `qnx/config/` (QNX configurations) | `472781d06be51c5d2d1703f93f73a18cb021d501` |
| `qnx/proofs/` (CBMC harnesses) without `p1_split_clamp.c` | `a65f4147668892a94473c2548ad6c6b0779b8f66` |
| `spec/` | `215954cc115dfcbf88ea36f2b92685594feb2a3b` |
| `gen/` | `17eb5ee26740b9daf5b5c0bccb6e7b04247aa80b` |
| `bridge/rg_bridge.py` | `0f7940e421815bb838a3fe6f7b15cfc80326da07` |
| `sim/amr_sim.py` | `b18883da52242f532709b7837b3718fd7ed7fdc1` |
| `tools/gate_test.sh` | `29ba746de689c2dc07c82e975874a33206de2fc7` |
| `tools/regress_target.sh` | `9f5967ba1ffa042971922543c1b8b11bb2a1c190` |
| `tools/gate_drive.py` | `f59fd2b25d9fcec2cdc77e248afa3e015ef7d9ad` |
| `tools/reaction_test.py` | `1c3c4f921e7ca871fb2325743b335a325b367564` |

The only change under `qnx/` since `3cdf619` is one CBMC harness added on 2026-12-14,
`qnx/proofs/p1_split_clamp.c` ([`results/proofs_monitor_p1split_2026-12-14.txt`](../results/proofs_monitor_p1split_2026-12-14.txt)).
Without it the folder has its `3cdf619` ID: `git ls-tree HEAD:qnx/proofs | grep -v p1_split_clamp.c | git mktree`
prints `a65f4147668892a94473c2548ad6c6b0779b8f66`.

The right column comes from our history, so it is our statement, like the results files; the
command shows that the code here matches it. The gate and reaction results files of `3cdf619`
also record the sha256 of the Linux-side files they ran (lines `# sha256 <hash>  <path>`);
`shasum -a 256 <path>` compares them with the files here. The QNX binaries they list
(`build/rg_guardd`, `build/rg_gate`, `build/gate_probe`) were built with the QNX SDP and are not
in the repository.

Older target runs, such as those of `88898c8` (2026-12-03), built earlier code: the link tags,
the absolute freshness option and `--drop-unauth` came later. The `3cdf619` runs repeated the
same regression, gate and reaction tests.
