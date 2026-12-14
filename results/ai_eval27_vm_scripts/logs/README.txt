Redacted 2026-12-07: in two logs here the build VM's home directory (/home/<user>)
now reads ~, so /home/<user>/rg_ai/... became ~/rg_ai/...:

  after27.log         2 paths
  replay_inj27.log    1 path

The rest of each path and every other byte of these logs are unchanged. The other logs
here, guard_logs/ included, had no such path and were not touched. results/README.md
lists the other files redacted the same way that day.
