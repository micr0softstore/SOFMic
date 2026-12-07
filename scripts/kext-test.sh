#!/bin/bash
# SOFMic step-by-step test. Run: bash ~/mic-test.sh
LOG=/tmp/sofmic-$(date +%Y%m%d-%H%M%S).log
say() { echo; echo "=== $*"; }
sysctl -n debug.sofmic.log >/dev/null 2>&1 || { echo "SOFMic is not loaded"; exit 1; }
sudo -v || exit 1
say "1/4 probe (read-only)"
sudo sysctl -q debug.sofmic.cmd=1
say "2/4 boot DSP firmware"
sudo sysctl -q debug.sofmic.cmd=2 || echo "firmware boot FAILED"
say "3/4 start capture - TALK into the laptop for the next 10 seconds"
if sudo sysctl -q debug.sofmic.cmd=3; then
	for i in 1 2 3 4 5 6 7 8 9 10; do sysctl -n debug.sofmic.levels; sleep 1; done
	echo "--- now silent for 5 seconds (also playing a system sound to test the speakers)"
	afplay /System/Library/Sounds/Glass.aiff &
	for i in 1 2 3 4 5; do sysctl -n debug.sofmic.levels; sleep 1; done
else
	echo "capture start FAILED"
fi
say "4/4 power down"
sudo sysctl -q debug.sofmic.cmd=5
sysctl -n debug.sofmic.log | tee "$LOG"
echo; echo "log saved to $LOG"
