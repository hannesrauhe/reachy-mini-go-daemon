module github.com/hannesrauhe/goreachable

go 1.26.0

require (
	github.com/blackjack/webcam v0.6.2
	golang.org/x/image v0.49.0
)

require go.bug.st/serial v1.8.0 // indirect

require (
	github.com/hannesrauhe/goreachable/motors v0.0.0
	golang.org/x/sys v0.51.0 // indirect
)

replace github.com/hannesrauhe/goreachable/motors => ./motors
