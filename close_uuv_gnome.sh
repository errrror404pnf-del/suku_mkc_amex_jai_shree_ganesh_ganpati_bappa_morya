#!/bin/bash

PIDFILE="/tmp/uuv_terminals.pids"

if [ -f "$PIDFILE" ]; then
  while read pid; do
    kill "$pid" 2>/dev/null
  done < "$PIDFILE"
  rm "$PIDFILE"
  echo "Closed the 8 UUV GNOME Terminals."
else
  echo "No PID file found. Have you run the launcher script?"
fi

