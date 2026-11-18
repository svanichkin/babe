//go:build !darwin || !cgo

package main

import "fmt"

func main() { fmt.Println("BabeCam requires macOS with CGO_ENABLED=1") }
