#!/usr/bin/env bash
# VÉLORA - waits for the running installer; if it did not reach DONE, re-runs it (max 6 times).
# Usage, inside the VM, in a second terminal:  sudo bash retry_install.sh
[ "$(id -u)" -eq 0 ] || { echo "Run with: sudo bash $0"; exit 1; }
# Stop Ubuntu from going to sleep while this runs.
[ -n "${VELORA_INHIBIT:-}" ] || VELORA_INHIBIT=1 exec systemd-inhibit --what=idle:sleep --who=velora --why=install bash "$0"
dir=$(cd "$(dirname "$0")" && pwd)
log=/var/log/velora_install.log
finished() { tac "$log" | grep -am1 -E '^== (DONE|1/5)' | grep -q DONE; }
echo "Watching the installer. You can leave this window open."
while pgrep -f '^bash .*install_velora_env\.sh' >/dev/null; do sleep 10; done
for n in 1 2 3 4 5 6; do
  finished && { echo "ALL DONE"; exit 0; }
  echo "== RETRY $n at $(date +%T)" | tee -a "$log"
  sleep 60
  dpkg --configure -a >>"$log" 2>&1
  bash "$dir/install_velora_env.sh"
  sleep 2
done
finished && echo "ALL DONE" || { echo "== GAVE UP after 6 retries" | tee -a "$log"; exit 1; }
