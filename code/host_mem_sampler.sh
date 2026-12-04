#!/usr/bin/env bash
# 1 Hz host sampler: wall time, available MiB, swap used MiB, PSI memory some/full avg10,
# PSI cpu some avg10, and the phase label read from a file (so phases can be marked).
# Usage: host_mem_sampler.sh <out_csv> <phase_file>
out="$1"; phase_file="$2"
echo "wall,phase,mem_avail_mib,swap_used_mib,psi_mem_some10,psi_mem_full10,psi_cpu_some10" > "$out"
while true; do
  read -r _ total used free shared cache avail < <(free -m | awk '/^Mem:/{print $1,$2,$3,$4,$5,$6,$7}')
  swap_used=$(free -m | awk '/^Swap:/{print $3}')
  ms=$(awk '/^some/{split($2,a,"=");print a[2]}' /proc/pressure/memory)
  mf=$(awk '/^full/{split($2,a,"=");print a[2]}' /proc/pressure/memory)
  cs=$(awk '/^some/{split($2,a,"=");print a[2]}' /proc/pressure/cpu)
  echo "$(date +%s.%N | cut -c1-14),$(cat "$phase_file" 2>/dev/null),${avail},${swap_used},${ms},${mf},${cs}" >> "$out"
  sleep 1
done
