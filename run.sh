#!/bin/sh
# Runs on the QNX target, as root, from the folder holding plant, controller, aiload, llmload and
# dashboard.html. Starts the robot in the background and returns; the dashboard is on port 8790.
for p in plant controller aiload llmload; do slay -Q "$p" >/dev/null 2>&1; done; true
sleep 1
nohup ./plant > plant.log 2>&1 &
sleep 2
cat plant.log
pidin -F "%a %b %N %p %J" | grep -E "plant|controller|^ +pid"; true
echo "Dashboard: http://<target>:8790 (or localhost:8790 if the port is forwarded)"
