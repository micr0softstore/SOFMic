#!/bin/bash
# Installs the SOFMic CoreAudio plug-in and restarts the audio server.
set -e
SRC="$(cd "$(dirname "$0")/.." && pwd)/build/SOFMic.driver"
sudo rm -rf /Library/Audio/Plug-Ins/HAL/SOFMic.driver
sudo cp -R "$SRC" /Library/Audio/Plug-Ins/HAL/
sudo chown -R root:wheel /Library/Audio/Plug-Ins/HAL/SOFMic.driver
sudo killall coreaudiod || true
sleep 3
system_profiler SPAudioDataType | grep -A6 "DMIC" || echo "device not listed yet"
