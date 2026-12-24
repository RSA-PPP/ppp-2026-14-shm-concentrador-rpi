#!/usr/bin/env python3
"""Fase 1: tramas de 8 bytes por SPI + aviso RP1 (libgpiod v2)."""
import argparse
import random
import sys
import time

import gpiod
import spidev
from gpiod.line import Bias, Direction, Edge

CHIP, RP1_GPIO = "/dev/gpiochip0", 17
INI, FIN = 0xAA, 0x55
ESTADO, TIMESTAMP, ECO = 0x01, 0x02, 0x03


class ErrorEnlace(Exception):
    pass


def xor(datos):
    r = 0
    for b in datos:
        r ^= b
    return r


class Concentrador:
    def __init__(self, hz, gap_us):
        self.gap = gap_us / 1e6
        self.flancos = 0
        self.spi = spidev.SpiDev()
        self.spi.open(0, 0)
        self.spi.mode = 0b11
        self.spi.max_speed_hz = hz
        self.rp1 = gpiod.request_lines(
            CHIP,
            consumer="spi_fase1",
            config={RP1_GPIO: gpiod.LineSettings(
                direction=Direction.INPUT,
                edge_detection=Edge.RISING,
                bias=Bias.PULL_DOWN)},
        )

    def cerrar(self):
        self.rp1.release()
        self.spi.close()

    def _transferir(self, datos):
        # Byte a byte con pausa: da tiempo a la ISR del dsPIC a cargar SPI1BUF
        rx = []
        for b in datos:
            rx += self.spi.xfer2([b])
            time.sleep(self.gap)
        return rx

    def _vaciar_flancos(self):
        while self.rp1.wait_edge_events(0):
            self.rp1.read_edge_events()

    def resincronizar(self):
        self._transferir([0x00] * 16)
        time.sleep(0.01)
        self._vaciar_flancos()

    def comando(self, cmd, payload=bytes(4), timeout=0.1):
        cuerpo = [cmd, *payload]
        self._vaciar_flancos()
        self._transferir([INI, *cuerpo, xor(cuerpo), FIN])
        if not self.rp1.wait_edge_events(timeout):
            raise ErrorEnlace("sin flanco RP1")
        self.flancos += len(self.rp1.read_edge_events())
        r = self._transferir([0x00] * 8)
        if (r[0] != INI or r[7] != FIN or r[1] != (cmd | 0x80)
                or r[6] != xor(r[1:6])):
            raise ErrorEnlace("respuesta corrupta: " + bytes(r).hex(" "))
        return bytes(r[2:6])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-n", type=int, default=1000)
    ap.add_argument("--hz", type=int, default=500_000)
    ap.add_argument("--gap-us", type=int, default=50)
    args = ap.parse_args()

    c = Concentrador(args.hz, args.gap_us)
    fallos = 0
    try:
        c.resincronizar()
        est = c.comando(ESTADO)
        print(f"FW={est[0]} errores={est[1]} tramas={int.from_bytes(est[2:], 'little')}")
        c.flancos = 0
        t0 = time.monotonic()

        for i in range(args.n):
            cmd = (ECO, ESTADO, TIMESTAMP)[i % 3]
            payload = random.randbytes(4) if cmd == ECO else bytes(4)
            try:
                r = c.comando(cmd, payload)
                if cmd == ECO and r != payload:
                    raise ErrorEnlace(f"eco {payload.hex()} != {r.hex()}")
                if cmd == ESTADO and r[0] != 1:
                    raise ErrorEnlace(f"version inesperada: {r[0]}")
            except ErrorEnlace as e:
                fallos += 1
                print(f"[{i}] {e}")
                c.resincronizar()

        dt = time.monotonic() - t0
        ts = int.from_bytes(c.comando(TIMESTAMP), "little")
        print(f"\nTransacciones: {args.n}  fallos: {fallos}  "
              f"flancos RP1: {c.flancos - 1}")
        print(f"Tiempo: {dt:.2f} s ({dt / args.n * 1000:.2f} ms/trama)  "
              f"timestamp_global: {ts}")
        print("RESULTADO:", "APROBADO" if fallos == 0 else "REPROBADO")
    except ErrorEnlace as e:
        print("Sin enlace con el Concentrador:", e)
        fallos += 1
    finally:
        c.cerrar()
    sys.exit(1 if fallos else 0)


if __name__ == "__main__":
    main()
