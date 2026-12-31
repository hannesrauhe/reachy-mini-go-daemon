# See the "Running with Docker" section in README.md for how to run this image.

FROM golang:1.26-alpine AS build
WORKDIR /src
COPY go.mod go.sum ./
RUN go mod download
COPY . ./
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
