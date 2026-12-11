# Guía de Referencia y Transición Técnica
## Proyecto Precedente: Validación Integral de Nodos Sensores para Red SHM (`RSA-PPP-2026-11`)

Este documento establece el puente formal de continuidad técnica entre el proyecto precedente desarrollado por **Geovanny Cullquicondo** (`RSA-PPP-2026-11`) y la fase actual ejecutada por **Geovanny Cullquicondo** (`RSA-PPP-2026-14`).

---

## 📌 Datos del Proyecto Base (Precedente)

| Parámetro | Detalle |
| :--- | :--- |
| **Código Institucional** | `RSA-PPP-2026-11` |
| **Nombre del Proyecto** | Validación Integral de Nodos Sensores para Red de Monitorización de Salud Estructural (Serie Acelerógrafo V1.4 - Nodos Sensores) |
| **Pasante Autor** | Geovanny Cullquicondo (`geovanny.cullquicondo@ucuenca.edu.ec`) |
| **Tutor Institucional** | Ing. Milton Muñoz (`milton.munozc@ucuenca.edu.ec`) — RSA |
| **Repositorio Oficial** | [`RSA-PPP/ppp-2026-11-shm-nodos-sensores`](https://github.com/RSA-PPP/ppp-2026-11-shm-nodos-sensores) |
| **Estado** | Culminado / En cierre final (Diciembre 2026, tags `v0.1.0-fase1` a `v0.7.0`) |

---

## 🔍 Resumen de Logros Heredados (Qué está 100 % probado y operativo)

> [!NOTE]
> Esta sección describe el punto de partida funcional. No es necesario re-probar desde cero lo que ya fue validado en la etapa anterior a menos que se modifique el subsistema correspondiente.

1. **Hardware de Nodos Sensores y MicroSD con *Card-Detect*:**
   * 2 placas de Nodos Sensores (ID 1 y ID 2) con zócalos MicroSD retrabajados con detección mecánica física y perfil eléctrico caracterizado.
   * Inicialización robusta `SPISD_Init` (conmutación lenta/rápida) y escritura determinista de bloques de 512 bytes validada en tarjetas Kingston y SanDisk.
2. **Adquisición Sincronizada y Doble Búfer (Ping-Pong) en `Main_SD.c`:**
   * Lectura del acelerómetro triaxial `ADXL355` (±2 g, ODR 250 Hz) sincronizada por pulso físico `INT1` a `PULSOS_POR_SEG = 125` Hz.
   * Doble búfer `Buffer_A[512]` / `Buffer_B[512]` desacoplando `INT1` de `SD_Write_Block()`, con formato de trama estructurada (54 ternas/sector + metadatos + `CRC16-CCITT-FALSE` + sector de diagnóstico `DIAG`).
3. **Difusión Temporal RS485 y Validación por Co-localización (`Concentrador.c` + Python):**
   * Enlace RS485 estable a `500000` bps (`MAX485`) con trama temporal de 8 bytes (`0x3A`, `0xFF`, `0x54`, `timestamp uint32`, `checksum`).
   * Suite Python (`fase6_completo.py`) validando alineación de fase y ausencia de deriva entre ambos nodos mediante co-localización mecánica.

---

## ⚠️ Cuellos de Botella, Limitaciones o Incidencias Heredadas (¡Leer con Atención!)

> [!WARNING]
> En esta sección se documentan las limitaciones funcionales de `RSA-PPP-2026-11` que motivan y definen el alcance de `RSA-PPP-2026-14`.

### Diagnóstico de Limitaciones Actuales:
* **Sin interfaz activa Raspberry Pi ↔ Concentrador:** En `Concentrador.c` solo existen declaraciones preliminares del protocolo SPI (`RP1`, `banSPI0..A`, `tramaSolicitudSPI`), sin ISR de `SPI1` esclavo operativa ni software moderno en Raspberry Pi OS (el software legado de `SaludEstructuralCS` usaba `bcm2835` y `wiringPi`, hoy obsoletos).
* **Bus RS485 unidireccional y tren finito:** `Concentrador.c` mantiene `MSRS485 = 1` en transmisión fija y ejecuta un tren finito (`NUM_PULSOS_TREN`), impidiendo consultar estado o recuperar sectores desde los nodos por RS485.
* **Almacenamiento lineal sin índice persistente ni rotación circular:** `Main_SD.c` sobrescribe siempre desde `SECTOR_INICIAL = 8192UL` sin superbloque de punteros ni envoltura circular para operación continua 24/7.
* **Reloj relativo sin referencia UTC:** El Concentrador usa contador de pulsos sobre `FRC+PLL` sin vínculo automático con la hora UTC/local del sistema ni compensación de deriva.

### Estrategia de Solución para el Proyecto Actual (`RSA-PPP-2026-14`):
1. **Fase 1 (RPi OS + SPI1/RP1):** Habilitar `spidev` y `python3-libgpiod` en la última versión de Raspberry Pi OS e implementar `SPI1` esclavo + handshake `RP1` en `Concentrador.c`.
2. **Fase 2 (RS485 Bidireccional):** Implementar conmutación half-duplex (`MSRS485`) y comandos remotos de estado, inicio continuo (`NUM_PULSOS_TREN = 0`) y parada ordenada desde Python.
3. **Fases 3 y 4 (Circular + Extracción Remota):** Agregar superbloque persistente, escritura circular, inspección de cabeceras y descarga remota de ventanas por búsqueda binaria (RS485 → SPI → Python) validada byte a byte con `CRC16`.
4. **Fases 5 y 6 (Correlación UTC + Relevo):** Registrar correlación periódica `(UTC_RPi ↔ timestamp)`, habilitar CLI `fecha/hora + duración`, validar co-localización remota y documentar el contrato de API Python para futura integración multi-piso / MQTT.

---

## 🗺️ Mapa de Navegación del Repositorio Anterior

Para consultar el historial completo de pruebas de `RSA-PPP-2026-11` en [`ppp-2026-11-shm-nodos-sensores`](https://github.com/RSA-PPP/ppp-2026-11-shm-nodos-sensores):

| Carpeta en Repo Anterior | ¿Qué contiene? | ¿Cómo utilizarlo en este proyecto? |
| :--- | :--- | :--- |
| `firmware/concentrador/` | `Concentrador.c` (Fase 5, 125 Hz, 500 kbps) | **Línea base:** Punto de partida para implementar `SPI1` esclavo, `RP1` y RS485 half-duplex. |
| `firmware/nodo_sensor/` | `Main_SD.c`, `ADXL355_SPI.*`, `sdcard.*`, `spiSD.*` | **Línea base:** Punto de partida para superbloque, escritura circular y lectura de sectores por RS485. *(Nota: unificar `sdcard.h` tomando la versión validada de `nodo_sensor/`).* |
| `firmware/drivers/` | `rs485.c`, drivers SD | **Librería base:** `rs485.c` se amplía para comandos bidireccionales. |
| `firmware/tests/` | Pruebas iniciales de *card-detect* (Fase 1) | **Solo lectura / Histórico:** No migrar al flujo principal. |
| `python/scripts/` | `fase6_completo.py` y scripts de fases 3–5 | **Referencia activa:** Reutilizar la decodificación de 512 B, `CRC16` y co-localización de `fase6_completo.py`. |
| `docs/` | `troubleshooting.md`, informe final, capturas de osciloscopio | **Consulta obligatoria:** Revisar tiempos de escritura SD y ajuste `OSC_TUN` antes de modificar temporizaciones. |

---

## 📦 Elementos Migrados al Repositorio Actual

Para arrancar de forma ordenada sin duplicar esfuerzos ni arrastrar código de pruebas preliminares:

1. **Línea base activa migrada desde `ppp-2026-11-shm-nodos-sensores`:**
   * `firmware/concentrador/`: `Concentrador.c`, `Concentrador.cfg`, `Concentrador.mcpds`.
   * `firmware/nodo_sensor/`: `Main_SD.c`, `Nodo.cfg`, `Nodo.mcpds`.
   * `firmware/drivers/`: `rs485.c`, `ADXL355_SPI.c/.h`, `sdcard.c/.h` *(copia UTF-8 limpia unificada)*, `spiSD.c/.h`.
   * `python/`: `requirements.txt` y `python/scripts/fase6_completo.py` (decodificador de 512 B + `CRC16` + co-localización).
   * `docs/troubleshooting/troubleshooting.md`: bitácora base de incidencias resueltas.
2. **Documentación de hardware y referencias curadas desde `SaludEstructuralCS` (solo lectura):**
   * `docs/hardware/`: `GPIO.png`, `MasterV1.4.pdf`, `Nodo.pdf`.
   * `docs/referencia_legacy/`: `protocolo_referencia.md` *(versión auditada contra código real, reemplazando `Protocolo.docx`)*, `README.md`, `firmware/` (`Master.c`, `NodoAcelerometro.c`) y `software_rpi_c/` (`Muestrear.c`, `SincronizarTiempoSistema.c`, `LeerAceleracion_V40.c`).

---

## 🧭 Recomendaciones para el Desarrollo

1. **Preservar el determinismo de `INT1`:** Toda nueva lógica de RS485 o escritura de superbloque en `Main_SD.c` debe respetar el desacoplamiento del doble búfer Ping-Pong sin bloquear la interrupción de muestreo.
2. **Validar un eslabón por fase:** Mantener pruebas unitarias independientes (`SPI1` aislado $\rightarrow$ `RS485` half-duplex $\rightarrow$ vuelta circular con `SECTOR_MAX` reducido $\rightarrow$ comparación byte a byte de descarga remota).
3. **Consultar `docs/troubleshooting/`:** Actualizar la bitácora cada vez que se resuelva una incidencia de latencia `spidev`/`libgpiod`, conmutación `MSRS485` o deriva `FRC`.
