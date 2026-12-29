# Reachy Mini Go daemon + control UI in one container.
#
# nginx serves the UI and reverse-proxies /api/ to the daemon on 127.0.0.1:8080.
# The daemon needs the motor bus and camera passed through at run time:
#
#   docker build -t reachy-mini .
#   docker run --rm -p 8080:80 \
#     --device=/dev/ttyACM0 --device=/dev/video4 \
#     -e CAMERA=/dev/video4 \
#     reachy-mini
#
# Then open http://localhost:8080/ . Add -e NO_ROBOT=1 to run without hardware.
#
# The agent (an LLM that watches the robot and writes to the UI) starts only when
# LLM_BASE_URL names an OpenAI-compatible endpoint. Note that `ssh -L` binds
# 127.0.0.1 on the host, which a bridge-network container cannot reach: forward it
# as `-L 0.0.0.0:11436:...` and add --add-host, or use --network host.
#
#   docker run --rm -p 8080:80 --add-host=host.docker.internal:host-gateway \
#     --device=/dev/ttyACM0 --device=/dev/video4 -e CAMERA=/dev/video4 \
#     -e LLM_BASE_URL=http://host.docker.internal:11436/v1 \
#     reachy-mini
#
# Also read by the agent: LLM_MODEL (defaults to the endpoint's first model),
# AGENT_ARMED=0 to start silent, AGENT_DAEMON, AGENT_PORT, TZ (the clock tool's
# zone), AGENT_EXPLORE_AFTER_S (room sweep, default 300, 0 off),
# AGENT_MEMORY_SLOTS (default 10), AGENT_IDLE_AFTER_S, AGENT_TURN_BUDGET_S (how long
# one turn may run before it is asked to wrap up, default 60), AGENT_MAX_TOOL_CALLS
# (rounds per turn, a runaway guard rather than a limit, default 24).
#
# Every model turn is written to AGENT_LOG_DIR (/var/log/agent in the container)
# as one HTML page plus the frames the model was shown, served at /logs/ :
#
#   docker run ... -v $PWD/agent-log:/var/log/agent ...
#   open http://localhost:8080/logs/

FROM golang:1.26-alpine AS build
WORKDIR /src
COPY go.mod go.sum ./
RUN go mod download
COPY cmd ./cmd
COPY internal ./internal
RUN CGO_ENABLED=0 go build -trimpath -ldflags="-s -w" -o /out/reachy-go-daemon ./cmd/daemon \
 && CGO_ENABLED=0 go build -trimpath -ldflags="-s -w" -o /out/reachy-go-agent ./cmd/agent

FROM nginx:1.27-alpine
# The agent's clock tool reports local time, which needs the zone database.
RUN apk add --no-cache tzdata
COPY --from=build /out/reachy-go-daemon /usr/local/bin/reachy-go-daemon
COPY --from=build /out/reachy-go-agent /usr/local/bin/reachy-go-agent
COPY ui/ /usr/share/nginx/html/
COPY docker/nginx.conf /etc/nginx/nginx.conf
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
EXPOSE 80
ENTRYPOINT ["/entrypoint.sh"]
