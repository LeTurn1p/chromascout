#!/bin/bash
# install_hub.sh - makes robot_hub.py start every time the Pi starts (systemd service robot-hub).
# Run once on the Pi:   bash ~/chromascout/robot/install_hub.sh
# Remove again:         sudo systemctl disable --now robot-hub && sudo rm /etc/systemd/system/robot-hub.service
set -e
DIR="$(cd "$(dirname "$0")" && pwd)"
USER_NAME="$(id -un)"
HOME_DIR="$HOME"

if ! id -nG "$USER_NAME" | grep -qw docker; then
    echo "WARNING: $USER_NAME is not in the docker group - the hub could not start the container."
    echo "         Fix: sudo usermod -aG docker $USER_NAME   (then log out and in, or reboot)"
fi
/usr/bin/python3 -c "import yaml, numpy" || { echo "Install first: sudo apt install -y python3-yaml python3-numpy"; exit 1; }
/usr/bin/python3 "$DIR/settings.py"

sudo tee /etc/systemd/system/robot-hub.service >/dev/null <<EOF
[Unit]
Description=Robot dashboard hub (ChromaScout on port 5000, starts/stops robot.sh)
Wants=network-online.target
After=network-online.target docker.service gopigo3-keepalive.service

[Service]
Type=simple
User=$USER_NAME
WorkingDirectory=$DIR
Environment=HOME=$HOME_DIR
Environment=PYTHONUNBUFFERED=1
ExecStart=/usr/bin/python3 $DIR/robot_hub.py
# the hub stops the robot itself before it exits
KillMode=process
TimeoutStopSec=60
Restart=on-failure
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable --now robot-hub
sleep 2
systemctl --no-pager --lines=5 status robot-hub || true
IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
echo
echo "Done. Dashboard: http://${IP:-ROBOT-IP}:$(/usr/bin/python3 -c 'import sys; sys.path.insert(0,"'"$DIR"'"); import settings; print(settings.get("web.port"))')"
echo "Hub log: journalctl -u robot-hub -f      robot.sh output: $DIR/logs/hub-robot.log"
