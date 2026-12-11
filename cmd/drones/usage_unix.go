//go:build unix

package main

import (
	"bufio"
	"os"
	"runtime"
	"strconv"
	"strings"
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

// peakRSS devuelve la memoria residente pico (KB) del proceso.
//
// En Linux leo VmHWM de /proc/self/status. No uso el maxrss de getrusage
// porque lo descubrí midiendo: al lanzar el hijo, Linux le arrastra el pico
// del proceso padre (el que hace el fork), y las ejecuciones pequeñas salían
// con la memoria del programa de medición. VmHWM solo cuenta la memoria del
// programa ya cargado. En otros sistemas uso getrusage como aproximación.
func peakRSS() int64 {
	if f, err := os.Open("/proc/self/status"); err == nil {
		defer f.Close()
		sc := bufio.NewScanner(f)
		for sc.Scan() {
			if line := sc.Text(); strings.HasPrefix(line, "VmHWM:") {
				fields := strings.Fields(line)
				if v, err := strconv.ParseInt(fields[1], 10, 64); err == nil {
					return v
				}
			}
		}
	}
	_, kb := cpuAndRSS()
	return kb
}
