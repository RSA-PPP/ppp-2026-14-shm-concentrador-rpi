# Material de Referencia Histórica (`SaludEstructuralCS`)

> [!WARNING]
> **Carpeta de solo lectura / consulta arquitectónica.**  
> Los archivos C de esta carpeta provienen de la versión anterior del sistema SHM (`SaludEstructuralCS`, 2020) y **NO deben compilarse ni mezclarse directamente** con el firmware moderno de `firmware/` ni con el nuevo software en Python de `python/rpi/`.

---

## Mapa de Consulta por Fase

| Archivo | Fases donde aporta | Qué consultar | Qué **NO** copiar |
| :--- | :---: | :--- | :--- |
| [protocolo_referencia.md](protocolo_referencia.md) | Fases 1–5 | Tablas verificadas de comandos SPI (`0xA0..0xAA`), pulso `RP1`, tramas RS-485 (`0xF1..0xF3`) y errores `0xE1..0xE4`. | No replicar transferencias SPI byte a byte con retardos de 10 µs ni omitir `CRC16`. |
| `firmware/Master.c` | Fases 1, 2, 4 | Configuración de `SPI1` esclavo, generación del pulso `RP1` (`InterrupcionP1`), conmutación `MSRS485`, puente RS-485→SPI y timeout `Timer2Int` (`0xE4`). | Lógica de GPS (`UART1`), RTC `DS3234` y líneas `INT_SINC1..4` a 1 Hz. |
| `firmware/NodoAcelerometro.c` | Fases 2, 3, 4 | Recepción de comandos RS-485 (`urx_1`), persistencia de punteros (`GuardarInfoSector`, `UbicarPrimerSectorEscrito`), `InformacionSectores`, `InspeccionarSector` y `RecuperarTramaAceleracion` con muestreo detenido. | Formato viejo de trama de 2512 bytes (5 sectores/s) y guardado sin doble búfer; conservar siempre los bloques de 512 bytes + doble búfer + `CRC16` de `Main_SD.c`. |
| `software_rpi_c/Muestrear.c` | Fase 2 | Secuencia mínima de inicio/parada de muestreo RPi → Concentrador → Nodos. | Dependencias obsoletas `bcm2835` y `wiringPi`. |
| `software_rpi_c/LeerAceleracion_V40.c` | Fases 3, 4 | Flujo completo de consulta de punteros, inspección, cálculo de sector, descarga secuencial con reintentos/timeouts y cálculo de velocidad. | Dependencias `bcm2835`/`wiringPi` y decodificación de tramas de 2513 bytes. |
| `software_rpi_c/SincronizarTiempoSistema.c` | Fases 1, 5 | Rutina `EnviarTiempoLocal` para entregar la hora de la RPi al arrancar y manejo de interrupción en `RP1`. | Dependencias `bcm2835`/`wiringPi` y ramas GPS/RTC. |
