#!/bin/sh
# Records a scenario for the online demo, on the QNX target beside a running plant (run.sh):
#   rec.sh NAME SECONDS "sec:cmd sec:cmd ..."     e.g.  rec.sh wrong-priority 26 "2:load_on 8:prio_low 15:prio_high"
# Saves the dashboard's /state (and every third poll, /ai as base64) while playing the commands,
# then uploads /tmp/NAME.jsonl to http://10.0.2.2:18791 (the Mac, from QEMU user networking).
# tools/pack_replays.py turns the uploads into docs/replays/.
name=$1; dur=$2; acts=$3; B=http://localhost:8790; out=/tmp/$name.jsonl
rm -f /tmp/rec.stop; : > $out
curl -s "$B/cmd?a=load_off" >/dev/null; curl -s "$B/cmd?a=prio_high" >/dev/null
curl -s "$B/cmd?a=inherit_on" >/dev/null; curl -s "$B/cmd?a=law_nn" >/dev/null
curl -s "$B/cmd?a=goto&x=0&y=0" >/dev/null; curl -s "$B/cmd?a=reset" >/dev/null; sleep 1
( for a in $acts; do
    at=${a%%:*}; c=${a#*:}; sleep $((at - ${last:-0})); last=$at
    curl -s "$B/cmd?a=$c" >/dev/null; echo "C $c" >> $out
  done
  sleep $((dur - ${last:-0})); touch /tmp/rec.stop ) &
n=0
while [ ! -f /tmp/rec.stop ]; do
  echo "S $(curl -s $B/state)" >> $out
  n=$((n+1)); [ $((n % 3)) = 0 ] && echo "A $(curl -s $B/ai | base64 | tr -d '\n')" >> $out
done
curl -s "$B/cmd?a=load_off" >/dev/null; curl -s "$B/cmd?a=prio_high" >/dev/null; curl -s "$B/cmd?a=inherit_on" >/dev/null
wc -l $out; curl -sSf -T $out http://10.0.2.2:18791/$name.jsonl && echo uploaded
