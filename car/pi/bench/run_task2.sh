#!/bin/bash
S=$(dirname $(readlink -f $0))
cd ~/Desktop/auto
rm -f $S/pose.txt
python3 -u $S/course_sim.py > $S/tty.txt 2> $S/sim_err.txt &
SIM=$!
sleep 1
TTY=$(head -1 $S/tty.txt)
( sleep 3; echo start; sleep ${RUN:-95}; echo quit ) | timeout $(( ${RUN:-95} + 15 )) python3 -u task2.py $TTY --web 0 --camera-program $S/fake_camera.py $@ > $S/t2_out.txt 2>&1
kill $SIM
grep -v "^POSE" $S/sim_err.txt
cat $S/t2_out.txt | grep -v "^follow\|^change" 
grep "^POSE" $S/sim_err.txt | tail -1
