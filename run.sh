#!/bin/sh
# Runs on the QNX target from the folder qMora copied the programs to. Starts the robot in the
# background and returns; open http://localhost:8790 on the Mac for the dashboard.
for p in plant controller aiload; do slay -Q "$p" >/dev/null 2>&1; done; true
sleep 1
nohup ./plant > plant.log 2>&1 &
sleep 2
cat plant.log
pidin -F "%a %b %N %p %J" | grep -E "plant|controller|^ +pid"; true
echo "Dashboard: open http://localhost:8790 on your Mac"
