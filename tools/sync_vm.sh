#!/bin/bash
# Dev helper: copy this repo to the build VM (x86_64 Ubuntu with QNX SDP 8.0).
# Not for evidence runs: it copies the working tree without .git or ./COMMIT (results would say
# commit 'unknown'); evidence runs use tools/release_copy.sh (git archive + ./COMMIT, new directory).
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
tmp="$(mktemp -d)/rg.tgz"
COPYFILE_DISABLE=1 tar czf "$tmp" --exclude=.git --exclude=LICENSE -C "$(dirname "$here")" "$(basename "$here")"
gcloud compute scp "$tmp" qnx-dev:~/rg.tgz --configuration=qnx --zone=asia-northeast1-b --quiet >/dev/null
gcloud compute ssh qnx-dev --configuration=qnx --zone=asia-northeast1-b --quiet \
  --command='rm -rf ~/reflexguard && tar xzf ~/rg.tgz -C ~ 2>/dev/null && echo synced'
