#!/bin/sh
set -e

args=""
[ -n "$CAMERA" ] && args="$args -camera $CAMERA"
[ -n "$SERIAL" ] && args="$args -serial $SERIAL"
[ "$NO_ROBOT" = "1" ] && args="$args -no-robot"
[ -n "$DAEMON_ARGS" ] && args="$args $DAEMON_ARGS"

echo "starting daemon: reachy-go-daemon$args"
/usr/local/bin/reachy-go-daemon$args &

exec nginx -g 'daemon off;'
