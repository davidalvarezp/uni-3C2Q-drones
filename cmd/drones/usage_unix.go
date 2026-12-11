//go:build unix

package main

import (
	"runtime"
	"syscall"
)

// cpuAndRSS devuelve el tiempo de CPU consumido por el proceso hasta ahora
// (usuario + sistema, en ms, incluyendo los hilos del recolector de basura de
// Go) y el maxrss de getrusage (KB). Lo mide el sistema operativo.
func cpuAndRSS() (cpuMs float64, maxRSSKB int64) {
	var ru syscall.Rusage
	if err := syscall.Getrusage(syscall.RUSAGE_SELF, &ru); err != nil {
		return 0, 0
	}
	cpu := float64(ru.Utime.Sec+ru.Stime.Sec)*1000 + float64(ru.Utime.Usec+ru.Stime.Usec)/1000
	return cpu, rssKB(ru.Maxrss)
}

// En Linux maxrss viene en KB y en macOS en bytes.
func rssKB(v int64) int64 {
	if runtime.GOOS == "darwin" {
		return v / 1024
	}
	return v
}
