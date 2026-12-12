#!/usr/bin/env bash
# READ-ONLY survey of the Pi: what is installed, where things are, how they are started.
# Changes nothing. Run from the Mac:
#   ssh safe-landing@uav-safe-landing.local 'bash -s' < scripts/survey_pi.sh
set -uo pipefail
section() { echo; echo "== $* =="; }

section "system"
. /etc/os-release; echo "$PRETTY_NAME, kernel $(uname -r)"
grep -m1 Model /proc/cpuinfo; free -h | sed -n 2p; df -h / | tail -1
timedatectl 2>/dev/null | grep -E "Local time|synchronized|NTP" || date

section "home folder (2 levels, no build/install/log/.git)"
find "$HOME" -maxdepth 2 \( -name .git -o -name build -o -name install -o -name log -o -name '.cache' \) -prune -o -print 2>/dev/null \
  | sed "s|$HOME|~|" | grep -vE '^~/\.(local|config|ros|ssh|cache|dbus|gnupg|vscode-server|npm)' | sort | head -80

section "workspace ~/ros2_ws/src"
ls -la ~/ros2_ws/src 2>/dev/null
for d in ~/ros2_ws/src/*/ ~/uav-safe-landing ~/uav-safe-landing-cpp; do
  [ -d "$d/.git" ] || continue
  echo "-- $d: $(git -C "$d" remote get-url origin 2>/dev/null) $(git -C "$d" log --oneline -1 2>/dev/null)"
  git -C "$d" status --short 2>/dev/null | head -10
done
echo "-- built packages:"; ls ~/ros2_ws/install 2>/dev/null | grep -v '\.' | tr '\n' ' '; echo

section "ROS packages that matter"
DISTRO=$(ls /opt/ros 2>/dev/null | head -1); set +u; source /opt/ros/$DISTRO/setup.bash 2>/dev/null; [ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash; set -u
ros2 pkg list 2>/dev/null | grep -iE 'camera|mavros|joy|range|sonar|serial|libcamera|v4l|image|safe' | tr '\n' ' '; echo

section "how things are started (shell history, rc files, your own scripts)"
grep -hE 'ROS|ros2|source .*setup' ~/.bashrc ~/.profile 2>/dev/null | head -20
echo "-- recent commands mentioning ros2 / mavros / camera / colcon:"
grep -hE 'ros2 (launch|run)|mavros|camera|colcon|fcu_url|ttyACM|ttyUSB|ttyAMA' ~/.bash_history 2>/dev/null | grep -viE 'pass(word)?=|token' | awk '!seen[$0]++' | tail -40
echo "-- your own launch/param/script files in home (not in workspaces):"
find "$HOME" -maxdepth 3 \( -path '*/ros2_ws/*' -o -path '*/uav-safe-landing*' -o -path '*/.*' \) -prune -o \
  \( -name '*.launch*' -o -name '*.yaml' -o -name '*.sh' -o -name '*.service' \) -print 2>/dev/null | sed "s|$HOME|~|" | head -30

section "camera"
grep -vE '^\s*#|^\s*$' /boot/firmware/config.txt 2>/dev/null | grep -iE 'camera|dtoverlay|ov5647|imx|start_x' || echo "(no camera lines in /boot/firmware/config.txt)"
ls /dev/video* /dev/media* 2>/dev/null | tr '\n' ' '; echo
command -v cam >/dev/null && cam -l 2>&1 | head -10 || echo "(no libcamera 'cam' tool)"
journalctl -k -b 2>/dev/null | grep -iE 'ov5647|imx[0-9]+|unicam|rp1-cfe' | tail -8 || true
echo "-- camera_ros launch files:"; find ~/ros2_ws/src/camera_ros -name '*.launch*' 2>/dev/null | sed "s|$HOME|~|"

section "autostart"
systemctl list-unit-files --state=enabled 2>/dev/null | grep -viE '^(systemd|dbus|getty|ssh|cron|rsyslog|networkd|snapd|cloud|apparmor|ufw|unattended|polkit|udisks|ModemManager|wpa|e2scrub|fstrim|keyboard|console|apport|lvm|multipathd|open-iscsi|pollinate|secureboot|setvtrgb|ua-|ubuntu|finalrd|grub|motd|thermald|iscsi|blk|dm-|lxd|plymouth|serial-getty|systemd-|NetworkManager|networking|avahi|bluetooth|rpi|raspi|hciuart|dphys|triggerhappy)' | head -20
crontab -l 2>/dev/null | grep -v '^#' || echo "(no crontab)"

section "logs from earlier runs"
for d in ~/landing_logs ~/.ros/log; do [ -d "$d" ] && { echo "-- $d (newest 5):"; ls -t "$d" | head -5; }; done

section "network"
ip -br addr | grep -v '^lo'
echo; echo "== survey done (nothing was changed) =="
