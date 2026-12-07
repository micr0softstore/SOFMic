#!/bin/bash
# Collects what the macOS internal-microphone (DMIC via Intel SOF DSP) driver needs.
# Run on Linux, on this laptop, as:   sudo bash mic-collect.sh
# Speak into the laptop when it says RECORDING. Result: ~/mic-linux.tar.gz
# It changes nothing permanent: a temporary modprobe option is removed at the end.
set -u
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
U=${SUDO_USER:-root}; UH=$(getent passwd "$U" | cut -d: -f6)
OUT="$UH/mic-linux"; rm -rf "$OUT"; mkdir -p "$OUT"; cd "$OUT" || exit 1
exec > >(tee "$OUT/collect.log") 2>&1
PCI=0000:00:1f.3
CONF=/etc/modprobe.d/zz-mic-collect.conf

echo "== static info"
uname -a > uname.txt
cat /etc/os-release > os-release.txt 2>/dev/null
lspci -nnvvvk -s 00:1f.3 > lspci.txt 2>&1
lsmod > lsmod-before.txt
cat /sys/module/snd_intel_dspcfg/parameters/dsp_driver > dsp_driver.txt 2>&1
for t in NHLT DSDT; do cp /sys/firmware/acpi/tables/$t "$t.bin" 2>/dev/null || echo "no $t"; done
mkdir -p ssdt; cp /sys/firmware/acpi/tables/SSDT* ssdt/ 2>/dev/null
dmesg > dmesg-boot.txt

echo "== stopping the user's sound server"
systemctl --user -M "$U@" stop pipewire.socket pipewire-pulse.socket pipewire pipewire-pulse wireplumber 2>/dev/null
pkill -u "$U" -x pulseaudio 2>/dev/null
sleep 2
fuser -v /dev/snd/* 2>&1 | tee snd-users.txt

echo "== reloading the SOF driver with IPC payload logging"
{
	echo "options snd_sof sof_debug=0x800 dyndbg=+p"
	for m in snd_sof_intel_hda_common snd_sof_intel_hda_generic snd_sof_intel_hda snd_sof_pci snd_sof_pci_intel_tgl snd_sof_intel_hda_mlink snd_soc_skl_hda_dsp; do
		echo "options $m dyndbg=+p"
	done
} > "$CONF"
for i in 1 2 3 4 5 6 7 8 9 10; do
	mods=$(lsmod | awk 'NR>1 && $1 ~ /^(snd_(sof|soc_sof|soc_skl_hda|soc_intel_sof|soc_intel_hda|soc_acpi_intel)|soundwire_(intel|cadence|generic_allocation))/ {print $1}')
	[ -z "$mods" ] && break
	for m in $mods; do rmmod "$m" 2>/dev/null; done
done
lsmod | grep -E '^(snd_sof|snd_soc_skl|soundwire_intel)' && echo "WARNING: some SOF modules stayed loaded"
dmesg -w > dmesg-trace.txt &
DM=$!
sleep 1
modprobe snd_sof_pci_intel_tgl
echo "module snd_sof +p" > /sys/kernel/debug/dynamic_debug/control 2>/dev/null
echo "sof_debug now: $(cat /sys/module/snd_sof/parameters/sof_debug 2>&1)"
if [ "$(cat /sys/module/snd_sof/parameters/sof_debug 2>/dev/null)" != 2048 ]; then
	echo "!!!!! sof_debug is NOT 2048: payloads will be missing. Reboot with the kernel option"
	echo "!!!!! snd_sof.sof_debug=0x800 (press e in GRUB, append it to the linux line) and run again."
fi
sleep 8
echo "== waiting for the DSP to power down (runtime suspend)"
for i in $(seq 1 30); do
	s=$(cat /sys/bus/pci/devices/$PCI/power/runtime_status 2>/dev/null); echo "runtime_status=$s"
	[ "$s" = suspended ] && break; sleep 1
done
cat /proc/asound/cards > cards.txt; arecord -l > arecord-l.txt 2>&1; cat arecord-l.txt
CARD=$(awk '/DMIC/ && !/16k/ {sub(":","",$2); print $2; exit}' arecord-l.txt)
DEV=$(awk '/DMIC/ && !/16k/ {for(i=1;i<=NF;i++) if($i=="device"){d=$(i+1); sub(":","",d); print d; exit}}' arecord-l.txt)
echo "DMIC = card $CARD device $DEV"
amixer -c "${CARD:-0}" contents > amixer-before.txt 2>&1
echo "MARK-BEFORE-RECORD" > /dev/kmsg
echo; echo "############ RECORDING 6 s - please talk into the laptop ############"
if [ -n "$CARD" ] && [ -n "$DEV" ]; then
	arecord -D hw:$CARD,$DEV -f S32_LE -r 48000 -c 2 -d 6 dmic-2ch.wav 2> arecord-err.txt ||
	arecord -D hw:$CARD,$DEV -f S32_LE -r 48000 -c 4 -d 6 dmic-4ch.wav 2>> arecord-err.txt
	cat arecord-err.txt
	cat /proc/asound/card$CARD/pcm${DEV}c/sub0/hw_params > hw_params.txt 2>/dev/null
else
	echo "no DMIC PCM found"
fi
echo "MARK-AFTER-RECORD" > /dev/kmsg
sleep 4
kill $DM 2>/dev/null
dmesg > dmesg-all.txt

echo "== firmware and topology files"
grep -hoE "intel/sof[^ ,]*\.(ri|tplg)[^ ,]*|sof-[a-z0-9-]+\.(ri|tplg)" dmesg-trace.txt dmesg-all.txt | sort -u > fw-names.txt
cat fw-names.txt
FW=/lib/firmware
files=$(cd $FW && ls -d intel/sof*/sof-adl* intel/sof*/*/sof-adl* intel/sof-tplg/sof-hda-generic* intel/sof*/sof-hda-generic* 2>/dev/null)
(cd $FW && tar czhf "$OUT/firmware.tgz" $files 2>/dev/null)
(cd $FW && find intel -iname '*sof*' | sort > "$OUT/firmware-listing.txt")

echo "== cleanup"
rm -f "$CONF"
systemctl --user -M "$U@" start pipewire.socket pipewire-pulse.socket wireplumber 2>/dev/null
cd "$UH" && tar czf mic-linux.tar.gz mic-linux && chown "$U" mic-linux.tar.gz && chown -R "$U" mic-linux
echo; echo "DONE -> $UH/mic-linux.tar.gz ($(du -h mic-linux.tar.gz | cut -f1))"
echo "Payload lines captured: $(grep -c 'Message payload\|ipc tx' "$OUT/dmesg-trace.txt")"
