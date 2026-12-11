# Protocolo de Comunicación de Referencia (Sistema Legado `SaludEstructuralCS`)

> [!IMPORTANT]
> Este documento sustituye al borrador histórico `Protocolo.docx` (que contenía códigos de función invertidos, longitudes de cabecera desactualizadas y endianness incorrecto). **Toda la información de esta guía ha sido auditada directamente contra el código fuente real** de `Master.c`, `NodoAcelerometro.c`, `RS485.c`, `Muestrear.c`, `SincronizarTiempoSistema.c` y `LeerAceleracion_V40.c`.
>
> **Uso en `RSA-PPP-2026-14`:** Sirve como **guía arquitectónica** para las Fases 1 a 5. No es obligatorio replicar sus limitaciones (como la transferencia SPI byte a byte con pausas de 10 µs o el formato viejo de tramas de 2512 bytes); el nuevo diseño en Python (`spidev` + `libgpiod`) y los nodos (`Main_SD.c`, bloques de 512 bytes + `CRC16`) deben aprovechar la arquitectura mejorada.

---

## 1. Visión General de Capas y Pines

```mermaid
sequenceDiagram
    participant RPi as Raspberry Pi (SPI Maestro + GPIO RP1)
    participant Master as Concentrador / Master (dsPIC33EP)
    participant Nodo as Nodo Sensor (dsPIC33EP + MicroSD)

    Note over RPi,Master: SPI1 Esclavo (Modo 3, MSB first) + Interrupción externa RP1 (RA4)
    Note over Master,Nodo: Bus RS485 Half-Duplex (MAX485, MSRS485) + Pulso físico INT1

    RPi->>Master: Comando SPI (0xA1..0xA8 ... 0xF1..0xF8)
    Master->>Nodo: Trama RS485 [0x3A, Dir, Func, LenLSB, LenMSB, Payload, 0x0D, 0x0A, 0x00]
    Nodo-->>Master: Respuesta RS485 (si aplica)
    Master-->>RPi: Pulso RP1 = HIGH (100 µs) -> Interrupción en RPi
    RPi->>Master: Consulta operación (0xA0 -> [Func, SubFunc, LenLSB, LenMSB] -> 0xF0)
    RPi->>Master: Lectura de payload (0xAA -> N bytes -> 0xFA)
```

### Parámetros de Enlace en el Sistema de Referencia

| Enlace | Periférico en `dsPIC33EP` | Configuración en Referencia | Nota de Adaptación para `RSA-PPP-2026-14` |
| :--- | :--- | :--- | :--- |
| **RPi ↔ Concentrador** | `SPI1` (Esclavo) + `RP1` (`LATA4`) | SPI Modo 3 (`CPOL=1, CPHA=1`), MSB first, 2 MHz en C con pausas de 10 µs/byte | En Python (`spidev` + `python3-libgpiod`), preferir **transacciones por bloques** a 500 kHz–1 MHz con handshake `RP1`. |
| **Concentrador ↔ Nodos** | `UART2` (Master) / `UART1` (Nodo) + `MAX485` | 8N1, **2 Mbps** en sistema legado, half-duplex controlado por `MSRS485` | En `ppp-2026-11` / `ppp-2026-14` el bus está validado a **500 kbps** (`BAUD_RS485 = 500000`). |
| **Timeout RS485** | `Timer2` en `Master.c` | **300 ms** sin respuesta del nodo → error `0xE4` hacia la RPi | Mantener timeout configurable y limpieza de banderas en el Concentrador. |

---

## 2. Protocolo SPI (Raspberry Pi ↔ Concentrador)

En el sistema legado, cada transacción SPI se delimitaba por un byte de inicio **`0xAx`** y un byte de cierre **`0xFx`**. Cuando el Concentrador tenía una respuesta lista para la RPi, generaba un pulso en alto de `100 µs` en el pin **`RP1`** (`LATA4`), disparando la interrupción en la RPi para que esta ejecutara `0xA0/0xF0` y descubriera qué operación y cuántos bytes debía leer.

### Tabla de Comandos SPI (`RPi → Concentrador`)

| Delimitadores | Dirección de Datos | Payload enviado por RPi | Respuesta / Acción del Concentrador |
| :---: | :---: | :--- | :--- |
| `0xA0` … `0xF0` | RPi ← Master | 4 bytes dummy (`0x00`) | Devuelve cabecera de evento listo: `[funcionSPI, subFuncionSPI, numBytesLSB, numBytesMSB]`. |
| `0xA1` … `0xF1` | RPi → Master | `[dirNodo, sobrescribirSD]` | Reenvía por RS485 comando **Iniciar muestreo** (`Func=0xF2, Sub=0xD1, sobrescribirSD`). |
| `0xA2` … `0xF2` | RPi → Master | `[dirNodo]` | Reenvía por RS485 comando **Detener muestreo** (`Func=0xF2, Sub=0xD2`). |
| `0xA4` … `0xF4` | RPi → Master | `[aa, mm, dd, hh, mm, ss]` *(6 B)* | Fija hora local de la RPi en el Master, difunde `0xF1/0xD1` por RS485 (broadcast `255`) y dispara `RP1` (`0xB1, 0xD1, 8`). |
| `0xA5` … `0xF5` | RPi ← Master | 7 bytes dummy (`0x00`) | Devuelve `[fuenteReloj, aa, mm, dd, hh, mm, ss]`. |
| `0xA6` … `0xF6` | RPi → Master | `[refTiempo]` (`1=GPS, 2=RTC`) | *(Fuera de alcance en 90 h; en `ppp-2026-14` la referencia viene de la RPi).* |
| `0xA7` … `0xF7` | RPi → Master | `[dirNodo]` | Solicita hora local al nodo vía RS485 (`Func=0xF1, Sub=0xD2`). |
| `0xA8` … `0xF8` | RPi → Master | `[0x3A, dirNodo, Func, numDatos, payload...]` | **Puente transparente:** reenvía el comando al nodo por RS485 y activa `Timer2` (timeout 300 ms). |
| `0xAA` … `0xFA` | RPi ← Master | `numBytesSPI` bytes dummy | Entrega a la RPi el buffer `inputPyloadRS485[0..numBytesSPI-1]` recibido desde el nodo. |

### Códigos de Notificación por Pulso `RP1` (`funcionSPI`)

| Código `funcionSPI` | Significado | `subFuncionSPI` posibles | Acción esperada en la RPi |
| :---: | :--- | :---: | :--- |
| **`0xB1`** | Respuesta de Tiempo | `0xD1` (Master), `0xD2` (Nodo) | Leer tiempo del Master (`0xA5/0xF5`) o payload del Nodo (`0xAA/0xFA`). |
| **`0xB3`** | Respuesta de Lectura / Análisis SD | `0xD1`, `0xD2`, `0xD3` | Leer `numBytesSPI` bytes mediante `0xAA/0xFA` y verificar si hay código de error `0xEE`. |

---

## 3. Protocolo RS-485 (Concentrador ↔ Nodos)

### Formato Real de la Trama RS-485 (`RS485.c`, `Master.c`, `NodoAcelerometro.c`)

```text
+------+-----------+---------+-------------+-------------+--------------------+------+------+------+
| 0x3A | Direccion | Funcion | numDatosLSB | numDatosMSB |   Payload (N B)    | 0x0D | 0x0A | 0x00 |
+------+-----------+---------+-------------+-------------+--------------------+------+------+------+
  1 B      1 B        1 B         1 B           1 B             N bytes         1 B    1 B    1 B
|<------------------ Cabecera (5 bytes) ---------------->|                      |<-- Fin (3 B) -->|
```

* **`Direccion`:** `1..254` para nodo específico; **`255` (`0xFF`)** para broadcast a todos los nodos.
* **`numDatos`:** entero sin signo de **16 bits en little-endian** (`LSB` primero, `MSB` después), permitiendo payloads de hasta varios KB (en el sistema legado, 2513 bytes; en `ppp-2026-14`, bloques de 512 bytes + metadatos).
* **Subfunción:** siempre viaja como **`payload[0]`** (`0xD1`, `0xD2`, `0xD3`).
* **Nota de robustez para `ppp-2026-14`:** El protocolo legado no incluía checksum/CRC en la trama RS-485 (solo delimitadores). Se recomienda conservar un **checksum o `CRC16`** al final de cada trama RS-485, tal como ya hace la trama de tiempo `0x54` de `ppp-2026-11`.

### Tabla Verificada de Funciones RS-485

| Función | Subfunción | Nombre | Request (`Master → Nodo`) | Response (`Nodo → Master`) |
| :---: | :---: | :--- | :--- | :--- |
| **`0xF1`** | `0xD1` | Establecer tiempo | `8 B`: `[0xD1, aa, mm, dd, hh, mm, ss, fuenteReloj]` *(broadcast 255)* | *(Sin respuesta)* |
| **`0xF1`** | `0xD2` | Leer tiempo del nodo | `1 B`: `[0xD2]` | `8 B`: `[0xD2, aa, mm, dd, hh, mm, ss, fuenteReloj]` |
| **`0xF2`** | `0xD1` | Iniciar muestreo | `2 B`: `[0xD1, sobrescribir (0\|1)]` | *(Sin respuesta en legado; recomendable `ACK` en `ppp-2026-14`)* |
| **`0xF2`** | `0xD2` | Detener muestreo | `1 B`: `[0xD2]` | *(Sin respuesta en legado; recomendable `ACK` tras cerrar `DIAG`)* |
| **`0xF3`** | `0xD1` | Información de sectores | `1 B`: `[0xD1]` | `17 B`: `[0xD1, PSF(4B LE), PSE(4B LE), PSEC(4B LE), USE(4B LE)]` |
| **`0xF3`** | `0xD2` | Inspeccionar sector | `5 B`: `[0xD2, sectorReq (4B LE)]` | `15 B`: `[0xD2, primeros 14 B del sector]` *(o `3 B` de error `0xEE`)* |
| **`0xF3`** | `0xD3` | Recuperar datos de sector | `5 B`: `[0xD3, sectorReq (4B LE)]` *(solo si `banInicioMuestreo == 0`)* | `2513 B`: `[0xD3, cab(6B), acel(2500B), tiempo(6B)]` *(o `3 B` error `0xEE`)* |

> **Endianness verificado:** Todos los enteros de 32 bits (`PSF`, `PSE`, `PSEC`, `USE`, `sectorReq`) en `Master.c`, `NodoAcelerometro.c` y `LeerAceleracion_V40.c` viajan en **little-endian** (`LSB` en el índice más bajo). En contraste, el contenido interno de los sectores de 512 bytes de `Main_SD.c` (`ppp-2026-11`) está en **big-endian**.

---

## 4. Códigos de Error y Fuentes de Reloj

### Códigos de Error (`payload = [subFuncion, 0xEE, codigoError]`)

| Código | Origen | Significado |
| :---: | :---: | :--- |
| **`0xE1`** | Nodo (`InspeccionarSector`) | Sector solicitado fuera de rango (`sectorReq < PSE` o `sectorReq >= USF`). |
| **`0xE2`** | Nodo (`InspeccionarSector`) | Sector vacío / aún no escrito (`sectorReq >= USE`). |
| **`0xE3`** | Nodo (`InspeccionarSector` / `RecuperarTramaAceleracion`) | Error de lectura en MicroSD tras 5 reintentos (`SD_Read_Block`). |
| **`0xE4`** | Master (`Timer2Int`) | Timeout de 300 ms esperando respuesta del nodo por RS-485. |

### Códigos de `fuenteReloj` (Referencia Histórica)

| Valor | Significado |
| :---: | :--- |
| `0` | Hora de red entregada por la Raspberry Pi *(modo utilizado en `RSA-PPP-2026-14`)* |
| `1` | GPS válido (`GPRMC` con estado `'A'`) |
| `2` | RTC local (`DS3234`) |
| `5`, `6`, `7` | Fallos de trama GPS / GPS inválido / timeout GPS con respaldo RTC |

---

## 5. Flujo de Extracción de Eventos (`LeerAceleracion_V40.c`)

```mermaid
flowchart LR
    A["1. Detener muestreo<br/>(0xF2 / 0xD2)"] --> B["2. Consultar punteros SD<br/>(0xF3 / 0xD1: PSF, PSE, PSEC, USE)"]
    B --> C["3. Inspeccionar sectores clave<br/>(0xF3 / 0xD2)"]
    C --> D["4. Calcular / buscar sector inicial<br/>(En ppp-2026-14: búsqueda binaria por timestamp)"]
    D --> E["5. Descargar rango de sectores<br/>(0xF3 / 0xD3 -> RS485 -> SPI -> RPi)"]
    E --> F["6. Validar CRC16 y exportar<br/>(Reanudar muestreo 0xF2 / 0xD1)"]
```

---

## 6. Discrepancias Corregidas Respecto al Borrador `Protocolo.docx`

Para evitar confusiones si en algún momento se consulta el archivo original `SaludEstructuralCS/Documentacion/Protocolo.docx`:

| Aspecto | Qué decía `Protocolo.docx` (Incorrecto / Borrador) | Qué hace el código real (Verificado) |
| :--- | :--- | :--- |
| **Códigos `0xF1` y `0xF2`** | Invertidos en la sección inicial (`0xF1=Muestreo`, `0xF2=Tiempo`) | **`0xF1 = Tiempo`**, **`0xF2 = Muestreo`**, **`0xF3 = Lectura/Análisis SD`** |
| **Cabecera RS-485** | 4 bytes (`#datos` de 1 byte) y fin `[0x0D, 0x0A]` | **5 bytes** (`numDatosLSB`, `numDatosMSB` de 2 bytes LE) y fin `[0x0D, 0x0A, 0x00]` |
| **Byte `fuenteReloj`** | Omitido (`0xF1/0xD1` de 7 B y `0xD2` de 6 B) | Incluido al final (**8 bytes** en ambos sentidos) |
| **Orden de `sectorReq`** | Big-endian (`SMSB, S2, S1, SLSB`) | **Little-endian** (`LSB .. MSB`) |
| **Comandos SPI y errores** | Incompletos / no tabulados | Tabla completa `0xA0..0xAA` + `RP1` (`0xB1`/`0xB3`) + errores `0xE1..0xE4` |
