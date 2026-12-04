#!/usr/bin/env bash
# Tests the launcher's pre-flight host report (code/host_gate.py pre): it must PASS on any power state (laptop on
# mains, laptop on battery, desktop without battery or adapter entry) and log what it found. Uses fake power-supply
# folders (VLA_POWER_SUPPLY_DIR) under a temp dir, then the real /sys/class/power_supply. Changes nothing on the host;
# each case runs the report's 4 s CPU-frequency sample.   Usage: bash setup/test_power_check.sh
set -u
here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
mk() {  # mk <case> <name> <type> [online]
  mkdir -p "$tmp/$1/$2"; echo "$3" > "$tmp/$1/$2/type"
  [ -n "${4:-}" ] && echo "$4" > "$tmp/$1/$2/online"
  [ "$3" = Battery ] && { echo Discharging > "$tmp/$1/$2/status"; echo 80 > "$tmp/$1/$2/capacity"; }
  return 0
}
mk a ACAD Mains 1; mk a BAT1 Battery
mk b ACAD Mains 0; mk b BAT1 Battery
mkdir -p "$tmp/c"
mk d BAT1 Battery
fails=0
run() {  # run <label> <power dir>
  out=$(VLA_POWER_SUPPLY_DIR="$2" python3 -I "$here/code/host_gate.py" pre "$tmp/report.txt"); rc=$?
  verdict=$(grep '^HOST_GATE_PRE' <<<"$out"); power=$(grep -E '^(ac_adapter|battery)' <<<"$out" | tr '\n' ';')
  if [ $rc = 0 ] && grep -q 'HOST_GATE_PRE PASS' <<<"$verdict"; then r=PASS; else r=FAIL; fails=$((fails + 1)); fi
  printf '%-4s %-44s rc=%s %s | %s\n' "$r" "$1" "$rc" "$verdict" "$power"
}
run "a laptop, adapter online=1" "$tmp/a"
run "b laptop, adapter online=0 (on battery)" "$tmp/b"
run "c desktop: no battery, no adapter entry" "$tmp/c"
run "d battery, no adapter entry" "$tmp/d"
run "e this machine (/sys/class/power_supply)" /sys/class/power_supply
echo "failures: $fails"
exit $((fails > 0))
