#!/bin/sh
set -e

args=""
[ -n "$CAMERA" ] && args="$args -camera $CAMERA"
[ -n "$SERIAL" ] && args="$args -serial $SERIAL"
[ "$NO_ROBOT" = "1" ] && args="$args -no-robot"
[ -n "$DAEMON_ARGS" ] && args="$args $DAEMON_ARGS"

echo "starting daemon: goreachable-daemon$args"
/usr/local/bin/goreachable-daemon$args &

# The agent only exists when it has a model to talk to. It is supervised so a
# crash costs the assistant and not the robot: nginx stays the foreground process.
if [ -n "$LLM_BASE_URL" ]; then
	# nginx serves this as /logs/, so the worker user has to be able to read it.
	AGENT_LOG_DIR=${AGENT_LOG_DIR:-/var/log/agent}
	export AGENT_LOG_DIR
	mkdir -p "$AGENT_LOG_DIR"
	chmod 755 "$AGENT_LOG_DIR"
	echo "starting agent against $LLM_BASE_URL, turn logs in $AGENT_LOG_DIR"
	(
		while true; do
			/usr/local/bin/goreachable-agent && break
			sleep 5
		done
	) &
fi

sed -i "s/HTTP_PORT/${HTTP_PORT:-80}/" /etc/nginx/nginx.conf

exec nginx -g 'daemon off;'
