# See the "Running with Docker" section in README.md for how to run this image.

FROM golang:1.26-alpine AS build
WORKDIR /src
COPY go.work go.mod go.sum ./
COPY motors/go.mod motors/go.sum ./motors/
RUN go mod download
COPY . ./
ENV CGO_ENABLED=0
RUN go build -trimpath -ldflags="-s -w" -o /out/goreachable-daemon ./cmd/daemon \
 && go build -trimpath -ldflags="-s -w" -o /out/goreachable-agent ./cmd/agent

# Debian, not alpine: piper-tts ships glibc wheels and will not install on musl.
FROM nginx:1.27
# tzdata: the agent's clock tool reports local time. alsa-utils: aplay, the
# default player for /say and /sound.
RUN apt-get update \
 && apt-get install -y --no-install-recommends tzdata alsa-utils python3 python3-venv \
 && rm -rf /var/lib/apt/lists/*

# The voice lives in a venv so pip never touches the system Python.
# Override the baked voice at build time with --build-arg PIPER_VOICE=<name>.
ARG PIPER_VOICE=en_US-lessac-medium
RUN python3 -m venv /opt/piper \
 && /opt/piper/bin/pip install --no-cache-dir piper-tts \
 && /opt/piper/bin/python -m piper_tts.download_voices "$PIPER_VOICE" --data-dir /opt/piper/voices
COPY --from=build /out/goreachable-daemon /usr/local/bin/goreachable-daemon
COPY --from=build /out/goreachable-agent /usr/local/bin/goreachable-agent
COPY ui/ /usr/share/nginx/html/
COPY docker/nginx.conf /etc/nginx/nginx.conf
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
EXPOSE 80
ENTRYPOINT ["/entrypoint.sh"]
