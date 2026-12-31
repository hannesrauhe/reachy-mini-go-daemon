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

FROM nginx:1.27-alpine
# The agent's clock tool reports local time, which needs the zone database.
RUN apk add --no-cache tzdata
COPY --from=build /out/goreachable-daemon /usr/local/bin/goreachable-daemon
COPY --from=build /out/goreachable-agent /usr/local/bin/goreachable-agent
COPY ui/ /usr/share/nginx/html/
COPY docker/nginx.conf /etc/nginx/nginx.conf
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
EXPOSE 80
ENTRYPOINT ["/entrypoint.sh"]
