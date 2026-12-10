#!/usr/bin/env bash
# Equinox bench mode on the comma 3 (step 1: virtual car + keyboard).
#   bench.sh start   stop normal openpilot, start it with the virtual Equinox (car must be off)
#   bench.sh attach  open the virtual car window (keys); detach with Ctrl-b d
#   bench.sh stop    stop bench mode, restore the car params, reboot into normal openpilot
set -e

OP=/data/openpilot
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORK=/data/equinox_bench
BACKUP=$WORK/params_backup
PARAMS=/data/params/d
SAVED_KEYS="CarParams CarParamsCache CarParamsPersistent CarModel ObdMultiplexingEnabled ObdMultiplexingChanged"

op_env() {
  echo "export VIRTUAL_ENV=/usr/local/venv PATH=/usr/local/venv/bin:\$PATH PYTHONPATH=$OP/frogpilot/third_party:$OP"
}

wait_gone() {
  for _ in $(seq 1 30); do
    pgrep -f "$1" > /dev/null || return 0
    sleep 1
  done
  return 1
}

start() {
  if [ "$(cat $PARAMS/IsOnroad 2>/dev/null)" = "1" ]; then
    echo "openpilot is onroad (car on). Bench mode only runs with the car off."; exit 1
  fi
  if tmux has-session -t bench 2>/dev/null; then
    echo "bench mode is already running (bench.sh attach)"; exit 1
  fi

  mkdir -p "$BACKUP"
  rm -f "$BACKUP"/*
  for k in $SAVED_KEYS; do
    [ -f "$PARAMS/$k" ] && cp -p "$PARAMS/$k" "$BACKUP/$k"
  done
  echo "car params backed up to $BACKUP"

  echo "stopping normal openpilot..."
  tmux send-keys -t comma C-c 2>/dev/null || true
  if ! wait_gone "manager.py"; then
    pkill -f manager.py || true
    wait_gone "manager.py" || { echo "manager did not stop"; exit 1; }
  fi
  wait_gone "pandad" || pkill -f pandad || true

  tmux new-session -d -s bench -n car
  tmux send-keys -t bench:car "$(op_env); cd $OP && python3 $HERE/fake_equinox.py" Enter
  sleep 3
  if ! pgrep -f fake_equinox.py > /dev/null; then
    echo "virtual car did not start:"; tmux capture-pane -p -t bench:car | tail -20
    tmux kill-session -t bench; exit 1
  fi

  tmux new-window -t bench -n op
  tmux send-keys -t bench:op "$(op_env); export NOBOARD=1 SKIP_FW_QUERY=1 SIMULATION=1 FINGERPRINT=CHEVROLET_EQUINOX_CC EQUINOX_BENCH=1; cd $OP/system/manager && ./manager.py" Enter
  echo "bench mode started. Keys: bench.sh attach   Stop: bench.sh stop"
}

attach() {
  tmux select-window -t bench:car
  exec tmux attach -t bench
}

stop() {
  if tmux has-session -t bench 2>/dev/null; then
    tmux send-keys -t bench:op C-c
    wait_gone "manager.py" || pkill -f manager.py || true
    tmux send-keys -t bench:car q
    wait_gone "fake_equinox.py" || pkill -f fake_equinox.py || true
    tmux kill-session -t bench
  fi

  for k in $SAVED_KEYS; do
    if [ -f "$BACKUP/$k" ]; then
      cp -p "$BACKUP/$k" "$PARAMS/$k"
    else
      rm -f "$PARAMS/$k"
    fi
  done
  echo "car params restored. Rebooting into normal openpilot..."
  sync
  sudo reboot
}

case "$1" in
  start) start ;;
  attach) attach ;;
  stop) stop ;;
  *) echo "usage: bench.sh start|attach|stop"; exit 1 ;;
esac
