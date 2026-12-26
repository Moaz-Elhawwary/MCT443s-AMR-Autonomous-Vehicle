#!/usr/bin/env bash
# Laptop -> Pi sync of ~/amr_ws (laptop is the source). Run on the LAPTOP:
#   ./sync_to_pi.sh            # dry run: lists the files that differ, changes nothing
#   ./sync_to_pi.sh --go       # back up the Pi copy, copy, verify md5, build, reinstall the panel
# amr_sim (Gazebo simulation) is laptop-only: not copied, not checked, not built on the Pi.
# Docs live in ~/amr_ws/untracked on the laptop only; never copied. Any .md found on the Pi is moved to ~/backup.
# Needs: Pi reachable over SSH, robot stopped (Stop everything on the panel).
set -euo pipefail

PI=${PI:-pi@pi.local}     # DHCP: the IP changes per network; pi.local follows it
LOCAL=~/amr_ws
FILES=(src pi_panel docker-compose.yml Dockerfile ros.sh sync_to_pi.sh)
FIND='find src pi_panel docker-compose.yml Dockerfile ros.sh sync_to_pi.sh -type f \
      -not -path "src/amr_sim/*" -not -name "*.md" -not -path "*/__pycache__/*" -not -path "*/.pytest_cache/*" | sort | xargs md5sum'

ssh -o ConnectTimeout=5 "$PI" true || { echo "Pi not reachable at $PI"; exit 1; }

sums() { (cd "$LOCAL" && eval "$FIND"); }
pisums() { ssh "$PI" "cd ~/amr_ws && $FIND" 2>/dev/null || true; }

echo "== files that differ (< laptop, > Pi) =="
diff <(sums) <(pisums) || true
[[ "${1:-}" == "--go" ]] || { echo "Dry run only. Re-run with --go to sync."; exit 0; }

stamp=$(date +%Y%m%d_%H%M%S)
echo "== backup Pi copy -> ~/backup/amr_ws_$stamp.tgz =="
ssh "$PI" "mkdir -p ~/backup && tar czf ~/backup/amr_ws_$stamp.tgz --ignore-failed-read --exclude=*.db3 --exclude=*.mcap -C ~ amr_ws/src amr_ws/pi_panel"

echo "== copy =="
# src and pi_panel are replaced whole, so files deleted on the laptop go on the Pi too
# empty the folders but keep src itself: the container bind-mounts it, and a new src folder
# would leave the running container on the old (deleted) one
ssh "$PI" "cd ~/amr_ws && mkdir -p src pi_panel && sudo -n find src pi_panel -mindepth 1 -delete"   # sudo: container leaves root-owned __pycache__
(cd "$LOCAL" && tar czf - --exclude=src/amr_sim --exclude=*.md --exclude=__pycache__ --exclude=.pytest_cache "${FILES[@]}") | ssh "$PI" "tar xzf - -C ~/amr_ws"

echo "== docs off the Pi: any .md left in ~/amr_ws -> ~/backup/pi_docs_$stamp =="
ssh "$PI" "mkdir -p ~/backup/pi_docs_$stamp && find ~/amr_ws -name '*.md' -not -path '*/build/*' -not -path '*/install/*' -exec mv -t ~/backup/pi_docs_$stamp {} + ; ls ~/backup/pi_docs_$stamp"

echo "== verify md5 =="
if diff <(sums) <(pisums); then echo "MD5 OK: laptop and Pi identical"; else echo "MD5 MISMATCH"; exit 1; fi

echo "== build in the container =="
ssh "$PI" "cd ~/amr_ws && docker compose up -d >/dev/null && docker exec amr_ros2 bash -ic 'cd /ros2_ws && rm -rf build/amr_sim install/amr_sim && colcon build --symlink-install 2>&1 | tail -4'"

echo "== panel (Pi has passwordless sudo) =="
ssh "$PI" "sudo cp ~/amr_ws/pi_panel/*.py /opt/amr-panel/ && sudo systemctl restart amr-panel && systemctl is-active amr-panel"

echo "Done. Next: Stop, then Start sensors on the panel."
