# goreachable

> **Note:** this is an experimental **SHA-256** Git repository (GitHub public preview). Use a recent
> Git (2.45+); older versions break some commands here — e.g. `git stash` fails on 2.43.

The main goal of this repostiory is to provide a stand-alone program with minimal dependencies to
control the [Reachy Mini Robot](https://pollen-robotics.com/reachy-mini/).

The  parts:
1. A small go library that drives the robot over its motor bus, without the official Python stack.
  It talks DXL directly on the serial port
2. A minimal daemon that exposes the functions of the robot (motor and camera) via http
3. A separate sloppy agent program that gives an LLM control over the robot
  (Fun and completely optional, adds no new dependencies, can be skipped or even removed)

...and a Dockerfile that packages all of this.

## Using it as a library

The robot control lives in its own module, `github.com/hannesrauhe/goreachable/motors`,
independent of the daemon, camera and agent:

- `motors/robot` — motor bus: open the serial port, move joints, read state (`robot.Open("/dev/ttyACM0")`)
- `motors/dxl` — low-level Dynamixel protocol master
- `motors/kin` — head Stewart-platform kinematics (IK/FK)

```go
import "github.com/hannesrauhe/goreachable/motors/robot"

r, err := robot.Open("/dev/ttyACM0")
if err != nil {
	panic(err)
}
defer r.Close()
if _, err := r.MoveRad(10, 0.2, 2*time.Second); err != nil { // body yaw, 0.2 rad in 2 s
	panic(err)
}
```


## Running the daemon natively

Build and start the daemon — it needs the robot powered on and the official daemon stopped, since
both compete for the serial port:

```sh
go run ./cmd/daemon -camera /dev/video4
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
docker build -t goreachable .
docker run --rm -p 8080:80 \
  --device=/dev/ttyACM0 --device=/dev/video4 --device=/dev/snd \
  -e CAMERA=/dev/video4 \
  goreachable
```

Then open `http://localhost:8080/`. Configure the daemon with the environment variables `CAMERA`,
`SERIAL` and `NO_ROBOT=1`, or pass any other flag through `DAEMON_ARGS`.

### The agent in Docker

The agent (an LLM that watches the robot and writes to the UI) starts only when `LLM_BASE_URL`
names an OpenAI-compatible endpoint:

```sh
docker run --rm -p 8080:80 \
  --device=/dev/ttyACM0 --device=/dev/video4 -e CAMERA=/dev/video4 \
  -e LLM_BASE_URL=http://<llm-host>:<port>/v1 \
  goreachable
```

Also read by the agent: `LLM_MODEL` (defaults to the endpoint's first model),
`AGENT_ARMED=0` to start silent, `AGENT_DAEMON`, `AGENT_PORT`, `TZ` (the clock tool's
zone), `AGENT_EXPLORE_AFTER_S` (room sweep, default 300, 0 off),
`AGENT_MEMORY_SLOTS` (default 10), `AGENT_IDLE_AFTER_S`, `AGENT_TURN_BUDGET_S` (how long
one turn may run before it is asked to wrap up, default 60), `AGENT_MAX_TOOL_CALLS`
(rounds per turn, a runaway guard rather than a limit, default 24).

Every model turn is written to `AGENT_LOG_DIR` (`/var/log/agent` in the container)
as one HTML page plus the frames the model was shown, served at `http://localhost:8080/logs/`.
