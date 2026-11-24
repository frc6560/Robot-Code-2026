#!/usr/bin/env bash
# Run on your Mac. Remote commands only inspect state; they never restart services or command motors.
set -euo pipefail
robot_host=${1:-10.65.60.200}
if [[ "$robot_host" == -* || "$robot_host" == *[!a-zA-Z0-9._:-]* ]]; then
  printf 'Invalid robot hostname/IP: %s\n' "$robot_host" >&2
  exit 2
fi
project_root=$(cd "$(dirname "$0")/.." && pwd)
mkdir -p "$project_root/build"
report="$project_root/build/systemcore-diagnosis-$(date +%Y%m%d-%H%M%S).log"
ssh -o ConnectTimeout=8 "systemcore@$robot_host" 'sh -s' <<'REMOTE' | tee "$report"
section() { printf '\n=== %s ===\n' "$1"; }
section 'OS and uptime'
cat /etc/os-release
uname -a
uptime
section 'Addresses and routes'
ip -br address
ip route
section 'CAN links and driver binding'
ip -details -statistics link show can0 2>&1 || true
ip -br link
lsusb -t
modinfo canivore_usb 2>&1 | head -25
section 'Robot runtime processes'
ps -eo pid,ppid,comm | sed -n '1,110p'
pgrep -af 'frc.robot|java|robotCommand|wpilib' || true
section 'Runtime service names'
if command -v systemctl >/dev/null 2>&1; then
  systemctl --no-pager --failed 2>&1 || true
  systemctl --no-pager list-units --all 2>/dev/null | grep -iE 'robot|wpilib|systemcore|limelight' || true
fi
ls /etc/init.d 2>/dev/null || true
section 'Recent robot service logs'
if command -v journalctl >/dev/null 2>&1; then
  journalctl -b --no-pager -n 120 --grep='frc.robot|robotCommand|Exception|SYSTEMCORE|CAN |heartbeat|HAL' 2>&1 || true
fi
section 'Recent CANivore, USB, and voltage events'
(dmesg 2>/dev/null || sudo -n dmesg 2>&1) | grep -iE 'canivore|usb.*(disconnect|reset|device)|voltage|under.?volt|throttl|bit-timing' | tail -70 || true
if command -v vcgencmd >/dev/null 2>&1; then vcgencmd get_throttled; fi
section 'Deployment files and available logs'
ls -lah /home/systemcore/deploy /home/systemcore/wpilib/classpath /home/systemcore/robotCommand /home/systemcore/robotCommand.args /home/systemcore/robotProgram* 2>/dev/null || true
sed -n '1,75p' /home/systemcore/robotCommand.args 2>/dev/null || true
find /home/systemcore -maxdepth 2 -type f \( -name '*.log' -o -name '*stdout*' -o -name '*stderr*' \) -print 2>/dev/null | head -30
section 'End of read-only report'
REMOTE
printf '\nSaved report: %s\n' "$report"
