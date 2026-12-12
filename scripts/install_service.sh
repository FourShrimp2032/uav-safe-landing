#!/usr/bin/env bash
# Runs ON the Raspberry Pi (needs sudo once). Starts the safe-landing stack at every boot:
# MAVROS + landing node + camera + rangefinder + fc_failsafe (ardupilot.launch.py).
#   bash install_service.sh            install, enable and start
#   bash install_service.sh remove     stop and remove
# Afterwards: systemctl status safe-landing / journalctl -u safe-landing -f
set -euo pipefail
NAME=safe-landing
UNIT=/etc/systemd/system/$NAME.service
if [ "${1:-}" = remove ]; then
    sudo systemctl disable --now $NAME || true
    sudo rm -f $UNIT && sudo systemctl daemon-reload
    echo "removed"; exit 0
fi
WS="$HOME/ros2_ws"
[ -f "$WS/install/setup.bash" ] || { echo "no $WS/install/setup.bash: deploy first"; exit 1; }
sudo tee $UNIT >/dev/null <<UNIT
[Unit]
Description=Safe landing: MAVROS, landing node, camera, rangefinder, FC failsafe params
After=network.target

[Service]
User=$(id -un)
Group=$(id -gn)
# Wait up to 60 s for the flight controller's USB port.
ExecStartPre=/bin/bash -c 'for i in \$(seq 60); do [ -e /dev/ttyACM0 ] && exit 0; sleep 1; done; exit 0'
ExecStart=/bin/bash -c 'source /opt/ros/jazzy/setup.bash && source $WS/install/setup.bash && exec ros2 launch safe_landing ardupilot.launch.py'
Restart=always
RestartSec=3
KillSignal=SIGINT
TimeoutStopSec=20

[Install]
WantedBy=multi-user.target
UNIT
sudo systemctl daemon-reload
sudo systemctl enable $NAME
sudo systemctl restart $NAME
sleep 20
systemctl --no-pager status $NAME | head -5
echo "---- last log lines ----"
journalctl -u $NAME --no-pager -n 400 | grep -E "fc_failsafe|safe_landing ready|LINK|ERROR|error|ultrasonic|camera" | tail -25
echo "SERVICE INSTALLED"
