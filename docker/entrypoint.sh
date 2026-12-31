#!/bin/sh
set -e

# The daemon's arguments go through "$@": a flag value can hold spaces
# (a whole command line for -tts-cmd) and must survive as one word.
set --
[ -n "$CAMERA" ] && set -- "$@" -camera "$CAMERA"
[ -n "$SERIAL" ] && set -- "$@" -serial "$SERIAL"
[ "$NO_ROBOT" = "1" ] && set -- "$@" -no-robot

# The voice: piper streams raw PCM, aplay plays it. TTS=0 skips the wiring
# entirely, leaving /say to answer that no synthesiser is configured.
if [ "$TTS" != "0" ] && [ -x /opt/piper/bin/python ]; then
	model=${TTS_MODEL:-$(ls /opt/piper/voices/*.onnx 2>/dev/null | head -1)}
	if [ -n "$model" ]; then
		# aplay's "default" is dmix on card 0, which is usually HDMI with no
		# playback device behind it. Pick the first card that has one.
		aplay_dev=""
		if [ -n "$AUDIO_DEVICE" ]; then
			aplay_dev=" -D $AUDIO_DEVICE"
		else
			for d in /dev/snd/pcmC*D0p; do
				[ -e "$d" ] || continue
				c=${d#/dev/snd/pcmC}; c=${c%p}
				aplay_dev=" -D plughw:${c%D*},${c#*D}"
				break
			done
		fi
		set -- "$@" \
			-tts-cmd "/opt/piper/bin/python -m piper_tts --output-raw" \
			-tts-model "$model" -tts-raw -tts-rate "${TTS_RATE:-22050}" \
			-play-cmd "aplay -q$aplay_dev"
	fi
fi
[ "$SOUND_ENABLED" = "0" ] && set -- "$@" -sound-enabled=false
[ -n "$DAEMON_ARGS" ] && set -- "$@" $DAEMON_ARGS

echo "starting daemon: goreachable-daemon $*"
/usr/local/bin/goreachable-daemon "$@" &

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
