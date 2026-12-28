#!/usr/bin/env python3
"""Prueba de validacion CP 1.1: spidev (Modo 3) + libgpiod v2 (flanco RISING en RP1 / GPIO17)."""

import time
import spidev
import gpiod
from gpiod.line import Direction, Edge, Bias

GPIO_CHIP = "/dev/gpiochip0"
PIN_RP1 = 17  # Pin fisico 11 (wiringPi 0)

SPI_BUS = 0
SPI_DEV = 0
SPI_SPEED_HZ = 500_000  # 500 kHz (calibrable hasta 1 MHz en CP 1.3)
SPI_MODE = 3            # CPOL=1, CPHA=1 (coincide con Concentrador.c)


def main():
    # 1. Inicializar SPI0
    spi = spidev.SpiDev()
    spi.open(SPI_BUS, SPI_DEV)
    spi.mode = SPI_MODE
    spi.max_speed_hz = SPI_SPEED_HZ
    spi.bits_per_word = 8
    print(f"[OK] /dev/spidev{SPI_BUS}.{SPI_DEV} abierto (Modo {spi.mode}, {spi.max_speed_hz} Hz)")

    # 2. Configurar GPIO 17 (RP1) para detectar flancos de subida
    line_config = {
        PIN_RP1: gpiod.LineSettings(
            direction=Direction.INPUT,
            edge_detection=Edge.RISING,
            bias=Bias.PULL_DOWN,
        )
    }

    with gpiod.request_lines(
        GPIO_CHIP,
        consumer="shm-rp1-test",
        config=line_config,
    ) as request:
        print(f"[OK] Escuchando flancos RISING en RP1 (GPIO {PIN_RP1}, pin fisico 11)...")
        print("Presiona Ctrl+C para salir.\n")

        try:
            while True:
                # Espera hasta 1 segundo por un flanco en RP1
                if request.wait_edge_events(timeout=1.0):
                    events = request.read_edge_events()
                    for ev in events:
                        ts = time.strftime("%H:%M:%S")
                        print(f"[{ts}] Flanco RISING detectado en RP1 (seq={ev.line_seqno})")

                        # Transaccion de prueba por bloque (4 bytes dummy)
                        rx = spi.xfer2([0xA0, 0x00, 0x00, 0xF0])
                        print(f"       SPI RX -> {[hex(b) for b in rx]}")
        except KeyboardInterrupt:
            print("\nFinalizado por el usuario.")
        finally:
            spi.close()


if __name__ == "__main__":
    main()
