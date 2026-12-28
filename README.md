# reachy-mini-go-daemon

A small Go daemon that drives the head of a [Reachy Mini](https://pollen-robotics.com/reachy-mini/)
over its motor bus, without the official Python stack. It talks DXL directly on the serial port and
exposes a minimal JSON HTTP API to move the neck (pitch/yaw), wake the robot (`/home`) or fold it
into its rest pose (`/sleep`), plus an MJPEG camera stream and snapshot served straight from a
V4L2 device. The camera device is opened per request and released when the client leaves, so an
external media server can still hold it while this daemon only moves motors. One stream at a time;
while it runs, a snapshot answers from its newest frame instead of being refused. A snapshot can be
resized and re-encoded with `?width=&height=&quality=`, which is what keeps a frame handed to an LLM
small. A dependency-free Alpine.js control UI (arrow-key head control plus live camera) is included
in `ui/`.

## Running natively

Build and start the daemon — it needs the robot powered on and the official daemon stopped, since
both compete for the serial port:

```sh
go build -o reachy-go-daemon ./cmd/daemon
./reachy-go-daemon -camera /dev/video4
```

The API then listens on `:8080` (`-port` to change, `-serial` for a bus other than `/dev/ttyACM0`,
`-no-robot` to serve without hardware, `-camera ""` to disable the camera routes). To try the UI
without Docker, serve the static files from a second process — `python3 -m http.server 8000 -d ui` —
and open `http://localhost:8000/`, then switch the daemon field to `http://localhost:8080` from its
datalist so the UI talks to the daemon cross-origin (the daemon replies with
`Access-Control-Allow-Origin: *`).

## Running with Docker

The `Dockerfile` packages the daemon and the UI in one image: nginx serves the UI and
reverse-proxies `/api/` to the daemon inside the container, so the UI needs no configuration.
Pass the robot's devices through at run time:

```sh
docker build -t reachy-mini .
docker run --rm -p 8080:80 \
  --device=/dev/ttyACM0 --device=/dev/video4 \
  -e CAMERA=/dev/video4 \
  reachy-mini
```

Then open `http://localhost:8080/`. Configure the daemon with the environment variables `CAMERA`,
`SERIAL` and `NO_ROBOT=1`, or pass any other flag through `DAEMON_ARGS`.
