#!/usr/bin/env bash
# Runs ON the Raspberry Pi (needs sudo once). Starts the safe-landing stack at every boot:
# MAVROS + landing node + camera + rangefinder + fc_failsafe (ardupilot.launch.py).
#   bash install_service.sh            install, enable and start
#   bash install_service.sh fc_gcs_failsafe:=false   same, with launch arguments
#        (fc_gcs_failsafe:=false: the flight controller cannot hear the ground station,
#         so its ground-station failsafe is turned off; radio loss still lands)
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
LAUNCH_ARGS="$*"
[ -f "$WS/install/setup.bash" ] || { echo "no $WS/install/setup.bash: deploy first"; exit 1; }
sudo tee $UNIT >/dev/null <<UNIT
[Unit]
Description=Safe landing: MAVROS, landing node, camera, rangefinder, FC failsafe params
After=network.target
StartLimitIntervalSec=0

[Service]
User=$(id -un)
Group=$(id -gn)
# Wait for the flight controller's USB port; without it MAVROS cannot connect and does
# not retry, so fail and let systemd try again until the flight controller is plugged in.
ExecStartPre=/bin/bash -c 'for i in \$\$(seq 30); do [ -e /dev/ttyACM0 ] && exit 0; sleep 1; done; echo "no /dev/ttyACM0: flight controller not plugged in"; exit 1'
ExecStart=/bin/bash -c 'source /opt/ros/jazzy/setup.bash && source $WS/install/setup.bash && exec ros2 launch safe_landing ardupilot.launch.py $LAUNCH_ARGS'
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
echo "waiting 45 s for the flight controller and its parameters..."
sleep 45
systemctl --no-pager status $NAME | head -5
echo "---- last log lines ----"
journalctl -u $NAME --no-pager -n 400 | grep -E "fc_failsafe|safe_landing ready|LINK|ERROR|open failed|ttyACM0|configured with|FCU" | tail -25
echo "SERVICE INSTALLED"
