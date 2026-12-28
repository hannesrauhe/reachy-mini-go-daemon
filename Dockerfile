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

FROM golang:1.25-alpine AS build
WORKDIR /src
COPY go.mod go.sum ./
RUN go mod download
COPY cmd ./cmd
COPY internal ./internal
RUN CGO_ENABLED=0 go build -trimpath -ldflags="-s -w" -o /out/reachy-go-daemon ./cmd/daemon

FROM nginx:1.27-alpine
COPY --from=build /out/reachy-go-daemon /usr/local/bin/reachy-go-daemon
COPY ui/ /usr/share/nginx/html/
COPY docker/nginx.conf /etc/nginx/nginx.conf
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
EXPOSE 80
ENTRYPOINT ["/entrypoint.sh"]
