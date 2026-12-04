# S10 (fix of the s10_gui0 fix): which running container of the dev image is the SIMULATION's.
# Identified by the container's own configuration, not by process names or start order: the sim runner is started
# through container_run.sh with SIM_WORLD_SDF_PATH in its environment (vla_flight.sh sets it for the runner, and
# container_run.sh passes it through); the GUI client (gui_attach.sh) unsets it and carries GZ_GUI_LOG_FILE instead.
# Prints the one name; returns 1 (and prints the counts to stderr) unless exactly one container qualifies.
# (user_s5a_1 abort: the previous check used "docker top <c> -eo args", which docker rejects with
# "Couldn't find PID field in ps output", so no container ever matched.)
sim_container() {
  local n env found=() gui=0
  for n in $(docker ps --filter ancestor=drone-gazebo-dev:latest --format '{{.Names}}'); do
    env=$(docker inspect -f '{{range .Config.Env}}{{println .}}{{end}}' "$n" 2>/dev/null) || continue
    if grep -q '^GZ_GUI_LOG_FILE=' <<<"$env"; then gui=$((gui + 1)); continue; fi
    grep -q '^SIM_WORLD_SDF_PATH=.' <<<"$env" && found+=("$n")
  done
  if [ "${#found[@]}" -eq 1 ]; then echo "${found[0]}"; return 0; fi
  echo "sim_container: ${#found[@]} simulation containers, $gui GUI client containers" >&2
  return 1
}
