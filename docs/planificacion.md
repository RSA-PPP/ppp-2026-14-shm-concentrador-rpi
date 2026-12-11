---
titulo: "Plan de Trabajo de Prácticas Preprofesionales: Integración Raspberry Pi–Concentrador y Extracción Remota Bajo Demanda para Estación SHM de Un Piso"
proyecto: "Adaptación e Integración de Estación SHM de Piso Único sobre Raspberry Pi OS Actual, Bus SPI/RS485 y Nodos dsPIC33EP (Continuación de Nodos Sensores SHM)"
codigo_proyecto: "RSA-PPP-2026-14"
proyecto_precedente:
  codigo: "RSA-PPP-2026-11"
  url: "https://github.com/RSA-PPP/ppp-2026-11-shm-nodos-sensores"
area_tematica: "Sistemas Embebidos, Instrumentación Sísmica, Comunicaciones SPI/RS485, Linux Embebido (Raspberry Pi OS) y Software en Python"
estado: "Borrador"
version: "1.0"
fecha_creacion: "2026-12-09"
fecha_actualizacion: "2026-12-09"

practicante:
  nombre: "Geovanny Cullquicondo"
  cedula: "N/D"
  correo: "geovanny.cullquicondo@ucuenca.edu.ec"
  carrera: "Ingeniería en Telecomunicaciones"
  institucion: "Universidad de Cuenca"

tutoria:
  tutor_institucional: "Ing. Milton Muñoz (Red Sísmica del Austro - RSA)"
  correo_tutor_institucional: "milton.munozc@ucuenca.edu.ec"

cronograma:
  duracion_total_horas: 90
  dedicacion_semanal_horas: 15
  duracion_semanas: 6
  fecha_inicio: "Por definir"
  fecha_fin_estimada: "Por definir"
  modalidad: "Presencial"

tecnologias:
  - "Microcontrolador y Arquitectura: Microchip dsPIC33EP256MC202 (Concentrador y Nodos Sensores, 80 MHz FRCPLL, Fcy = 40 MHz)"
  - "Computadora de Placa Reducida (SBC): Raspberry Pi con última versión de Raspberry Pi OS (interfaces estándar spidev y libgpiod)"
  - "Lenguajes de Programación: C (MikroC PRO for dsPIC) y Python 3 (spidev, python3-libgpiod, struct, NumPy, Matplotlib)"
  - "Entornos de Desarrollo y Grabación: MikroC PRO for dsPIC, MPLAB IPE v6.20, PICkit 3 y SSH/VS Code en Raspberry Pi"
  - "Sensores y Almacenamiento: Acelerómetro triaxial ADXL355 (±2g, 125 Hz sincronizados) y tarjetas MicroSD SDHC en bloques crudos de 512 bytes con CRC16"
  - "Protocolos y Buses: Bus SPI1 esclavo + GPIO RP1 (RPi–Concentrador) y bus RS485 half-duplex a 500 kbps (Concentrador–Nodos MAX485)"
  - "Instrumental y Verificación: Osciloscopio digital, editor hexadecimal HxD y utilidades de validación de sincronismo en Python"

repositorio:
  url: "https://github.com/RSA-PPP/ppp-2026-14-shm-concentrador-rpi"
  rama_base: "main"

topics:
  - rsa-ppp
  - ucuenca
  - shm
  - dspic33
  - raspberry-pi
  - adxl355
  - microsd
  - rs485
  - spi
  - python
---

---

## 1. Antecedentes y Justificación Técnica

### 1.1. Contexto del Sistema y Estado Inicial del Artefacto
La Red Sísmica del Austro (RSA) desarrolló anteriormente un sistema completo de Monitorización de Salud Estructural (SHM) para edificios (`SaludEstructuralCS`), compuesto por estaciones basadas en **Raspberry Pi + Concentrador (`Master`) por bus SPI1 esclavo + GPIO `RP1`**, conectadas por bus RS485 a nodos acelerométricos con almacenamiento continuo en MicroSD y extracción selectiva de eventos sísmicos. Sin embargo, dicho software de host dependía de binarios en C compilados sobre librerías hoy obsoletas en kernels recientes de Raspberry Pi OS (`bcm2835` y `wiringPi`), además de un firmware legado en MikroC con limitaciones en gestión de búferes y formato de tramas.

Como primera etapa de modernización, en el proyecto precedente **`RSA-PPP-2026-11`** (`ppp-2026-11-shm-nodos-sensores`, ejecutado por Geovanny Cullquicondo; documento puente en `docs/referencia_proyecto_anterior.md`), se consolidó y validó la capa física y de adquisición embebida:
* **Nodos Sensores (`Main_SD.c`):** adquisición triaxial con ADXL355 (±2 g) sincronizada por pulso físico `INT1` a `125` Hz, arquitectura de doble búfer (*Ping-Pong*) en RAM, escritura determinista en bloques crudos de 512 bytes (54 ternas/sector + metadatos + `CRC16-CCITT-FALSE` + sector `DIAG`) en tarjetas MicroSD Kingston y SanDisk.
* **Concentrador (`Concentrador.c`):** generación de base temporal, pulso de sincronización y difusión de trama de tiempo de 8 bytes (`0x54`) por RS485 a `500000` bps, verificado en banco mediante pruebas de co-localización física en Python.

### 1.2. Limitaciones Críticas o Cuellos de Botella Identificados
Pese a que los nodos sensores y el sincronismo básico quedaron validados, el sistema aún opera como un experimento autónomo de tren finito (`NUM_PULSOS_TREN`) que requiere extraer manualmente las tarjetas MicroSD para analizar los datos en PC:
1. **Enlace RPi–Concentrador incompleto y librerías obsoletas:** En `Concentrador.c` solo existen declaraciones preliminares del protocolo SPI (`RP1`, `banSPI0..A`, `tramaSolicitudSPI`) sin ISR operativa de `SPI1` esclavo ni actualización hacia una Raspberry Pi con la última versión de Raspberry Pi OS y drivers estándar actuales (`spidev` y `libgpiod`).
2. **Bus RS485 unidireccional:** Actualmente el Concentrador mantiene `MSRS485 = 1` en transmisión permanente, lo que impide consultar el estado de los nodos o recuperar sectores grabados desde las MicroSD hacia la RPi.
3. **Almacenamiento lineal sin índice persistente ni rotación circular:** `Main_SD.c` comienza siempre en `SECTOR_INICIAL = 8192UL` sin almacenar punteros persistentes de ciclo ni soportar sobrescritura circular para operación continua 24/7.
4. **Ausencia de referencia horaria UTC y compensación de deriva:** El reloj del Concentrador es un contador relativo de pulsos (`timestamp_global`) basado en oscilador interno `FRC+PLL`, sin vínculo automático con la hora UTC/local del sistema ni compensación frente al reloj de la Raspberry Pi.

### 1.3. Desacoplamiento del Alcance y Propuesta de Solución
Considerando que el estudiante ya conoce el hardware, MikroC, el formato binario de sectores de 512 bytes y la suite Python del proyecto previo, esta pasantía de **90 horas** se estructura en pasos incrementales y verificables (calibrados al nivel de complejidad de las Fases 5 y 6 de `RSA-PPP-2026-11`) para cerrar por completo la **estación de un solo piso**:
* **Dentro del alcance (90 h):**
  1. Comunicación moderna **100 % en Python** sobre la última versión de Raspberry Pi OS (`spidev` + `libgpiod`) ↔ `SPI1` esclavo + `RP1` del Concentrador (respetando el hardware existente).
  2. Referencia horaria UTC/local inicial entregada por la RPi al Concentrador por SPI al arrancar, más registro periódico de pares `(hora_UTC_RPi, timestamp)` para corregir deriva sin requerir GPS/RTC en esta etapa.
  3. Bus RS485 half-duplex bidireccional, grabación continua/circular 24/7 en MicroSD de los nodos y **extracción remota bajo demanda (`fecha/hora + duración`)** mediante búsqueda binaria por `timestamp` y transferencia RS485 → SPI → Python (pausando brevemente el muestreo durante la descarga).
* **Fuera del alcance (preparado para una segunda fase con otro estudiante):**
  * Extensión multi-piso mediante red WiFi ad-hoc / LAN.
  * Publicación y disparo automático de eventos vía **MQTT** y detector STA/LTA en tiempo real.
  * Integración física de GPS/RTC autónomo en el Concentrador y análisis modal operacional (OMA).

---

## 2. Objetivos del Plan de Trabajo

### 2.1. Objetivo General
Integrar y validar experimentalmente una estación SHM operativa para un solo piso basada en Raspberry Pi (última versión de Raspberry Pi OS y software en Python con `spidev`/`libgpiod`), Concentrador dsPIC33EP y nodos sensores RS485 con grabación continua circular en MicroSD, habilitando el control remoto del muestreo, la referenciación temporal UTC y la extracción bajo demanda de ventanas acelerométricas sincronizadas (`fecha/hora + duración`), con contrato técnico documentado para su posterior escalamiento multi-piso vía MQTT.

### 2.2. Objetivos Específicos
1. **[Entorno RPi OS y Enlace SPI1/RP1 - 16 h]:** Configurar el entorno moderno en Raspberry Pi OS (`spidev` y `libgpiod`) e implementar el protocolo esclavo `SPI1` con señalización `RP1` en `Concentrador.c`, validando transferencia de bloques sin errores desde Python.
2. **[RS485 Bidireccional y Control Remoto - 16 h]:** Habilitar la conmutación half-duplex (`MSRS485`) en Concentrador y Nodos para ejecutar comandos remotos desde Python (estado/ping, inicio continuo `NUM_PULSOS_TREN = 0` y parada ordenada con cierre de sector y diagnóstico).
3. **[Almacenamiento Circular e Inspección de Sectores - 16 h]:** Implementar en el firmware de los nodos un sector índice persistente (superbloque), lógica de escritura circular 24/7 en MicroSD y consulta remota de metadatos/timestamps por número de sector.
4. **[Extracción Remota de Ventanas por Timestamp - 18 h]:** Desarrollar la búsqueda binaria por `timestamp` y la descarga de sectores crudos de 512 bytes (RS485 → SPI → RPi) durante una pausa controlada del muestreo, verificando integridad total frente a `CRC16` y lectura directa en PC.
5. **[Correlación UTC, CLI Bajo Demanda y Ensayo Integral - 14 h]:** Implementar en Python el envío de hora UTC inicial, la tabla de correlación periódica `(UTC_RPi ↔ timestamp)` para compensar deriva, la CLI de extracción por `fecha/hora + duración` y ejecutar un ensayo prolongado con validación de co-localización remota entre nodos.
6. **[Documentación Técnica y Contrato de Relevo - 10 h]:** Consolidar la guía de *troubleshooting*, métricas reales de descarga, el Informe Técnico Final y la especificación de la API Python para el futuro módulo multi-piso / MQTT.

---

## 3. Plan de Trabajo Detallado y Checkpoints Cuantificables

### Fase 1: Entorno Raspberry Pi OS Actual y Enlace SPI + GPIO (`RP1`) RPi ↔ Concentrador
* **Duración:** 16 horas (Semana 1)
* **Objetivo:** Establecer comunicación bidireccional determinista por bloques entre Python en Raspberry Pi OS actual y el módulo `SPI1` esclavo del Concentrador usando `RP1` como señal de interrupción.
* **Actividades técnicas:**
  1. Instalar y configurar la última versión de Raspberry Pi OS; habilitar interfaz SPI (`/dev/spidev0.0`) y preparar entorno Python 3 con `spidev` y `python3-libgpiod` (eliminando dependencias legadas de `bcm2835` y `wiringPi`).
  2. Implementar en `Concentrador.c` la ISR de `SPI1` esclavo, la máquina de estados por bloques de comando/respuesta y la activación del pin `RP1` (`LATA4`) cuando existan datos listos para la RPi.
  3. Definir la trama SPI de control y pruebas (consulta de estado, lectura de `timestamp_global`, eco de bloque de prueba).
  4. Escribir un script de validación en Python que escuche flancos de `RP1` vía `libgpiod`, intercambie tramas con el Concentrador y ejecute pruebas de estabilidad a velocidad calibrada (ej. 500 kHz–1 MHz).
* **Checkpoints medibles para revisión:**
  - [ ] **CP 1.1:** Raspberry Pi OS actual operativo con `spidev` y `libgpiod` detectando flancos reales de `RP1` desde Python sin librerías obsoletas.
  - [ ] **CP 1.2:** Firmware del Concentrador compilado en MikroC con ISR `SPI1` esclavo operativa y verificada en osciloscopio/analizador lógico.
  - [ ] **CP 1.3:** Prueba de estrés SPI aprobada: al menos 1000 transacciones consecutivas comando–respuesta desde Python con 0 % de corrupción de bytes.

---

### Fase 2: Bus RS485 Bidireccional y Control Remoto de Muestreo desde Python
* **Duración:** 16 horas (Semana 2)
* **Objetivo:** Convertir el enlace RS485 (500 kbps) en un bus half-duplex bidireccional comandado desde Python vía Concentrador para controlar el ciclo de adquisición de los nodos sensores.
* **Actividades técnicas:**
  1. Modificar la gestión de `MSRS485` en `Concentrador.c` y `Main_SD.c` para conmutar limpiamente entre transmisión y recepción con retardos de guarda adecuados, evitando colisiones en el bus durante pausas del tren de pulsos.
  2. Definir comandos RS485 punto-a-punto y broadcast sobre el formato existente (`0x3A`): `PING/ESTADO` (devuelve ID, estado de muestreo, `timestamp_local`, `sector_actual`, errores SD/UART), `INICIAR_MUESTREO` (modo continuo `NUM_PULSOS_TREN = 0`) y `DETENER_MUESTREO` (cierra sector parcial y escribe sector `DIAG`).
  3. Implementar el puente completo en el Concentrador para reenviar comandos de la RPi hacia los nodos y devolver sus respuestas por SPI (`RP1`).
  4. Crear utilidades CLI en Python para consultar estado individual de Nodo 1 y Nodo 2, iniciar adquisición sincronizada y detenerla de forma limpia.
* **Checkpoints medibles para revisión:**
  - [ ] **CP 2.1:** Conmutación half-duplex `MSRS485` validada sin colisiones ni corrupción UART entre Concentrador y dos nodos en cadena *Daisy Chain*.
  - [ ] **CP 2.2:** Comandos de consulta de estado (`ACK` + diagnóstico), arranque continuo y parada ordenada ejecutados exitosamente sobre Nodo 1 y Nodo 2 desde Python.
  - [ ] **CP 2.3:** Verificación en HxD / lector Python de que tras una orden remota de parada ambos nodos grabaron correctamente su sector parcial y el sector `DIAG`.

---

### Fase 3: Almacenamiento Circular e Inspección Remota de Sectores en MicroSD
* **Duración:** 16 horas (Semana 3)
* **Objetivo:** Habilitar grabación continua 24/7 mediante escritura circular y superbloque persistente en los nodos, junto con inspección remota de metadatos de cualquier sector por RS485.
* **Actividades técnicas:**
  1. Definir un sector de índice/superbloque persistente en zona reservada previa a `SECTOR_INICIAL` (`8192UL`) que almacene `sector_inicio_ciclo`, `sector_actual`, `ts_inicial`, `ts_ultimo` y bandera de envoltura (*wrap-around*), actualizándolo periódicamente y al detener el muestreo.
  2. Implementar lógica de **escritura circular** dentro de un rango configurable `[SECTOR_INICIAL, SECTOR_MAX]` en `Main_SD.c` (reutilizando el doble búfer ping-pong existente sin afectar la atención a `INT1`).
  3. Implementar el comando RS485 `INSPECCIONAR_SECTOR(idNodo, numSector)` para leer rápidamente los primeros 22 bytes de cabecera/metadatos y verificar `CRC16` sin transferir toda la carga útil.
  4. Validar la envoltura circular fijando temporalmente un `SECTOR_MAX` reducido (ej. ~500 sectores) para provocar el desbordamiento en pocos minutos de prueba y comprobar la integridad de punteros.
* **Checkpoints medibles para revisión:**
  - [ ] **CP 3.1:** Superbloque persistente y escritura circular operativos en `Main_SD.c`, preservando el determinismo de `INT1` sin incrementos de `overflowBuf`.
  - [ ] **CP 3.2:** Prueba de vuelta circular (*wrap-around*) con límite reducido verificada mediante lectura directa de MicroSD en PC y visor HxD.
  - [ ] **CP 3.3:** Script en Python consultando vía RS485 el rango de sectores disponibles y los timestamps `(tsIniSec, tsUltSec)` de sectores arbitrarios en ambos nodos.

---

### Fase 4: Extracción Remota de Ventanas por `timestamp` vía RS485 → SPI → Python
* **Duración:** 18 horas (Semanas 4 y 5)
* **Objetivo:** Implementar la descarga selectiva de rangos de sectores crudos de 512 bytes desde las MicroSD de los nodos hasta la Raspberry Pi, garantizando integridad al 100 % respecto al lector directo en PC.
* **Actividades técnicas:**
  1. Implementar en `Main_SD.c` el comando RS485 `LEER_SECTOR(idNodo, numSector)` (ejecutable con muestreo detenido) que lea el bloque de 512 bytes de la SD y lo envíe con validación de checksum hacia el Concentrador.
  2. Implementar en `Concentrador.c` la recepción del bloque de 512 bytes por RS485 y su entrega completa por bloques SPI hacia la RPi mediante handshake `RP1`.
  3. Desarrollar en Python el algoritmo de **búsqueda binaria por `timestamp`** (considerando el caso circular) sobre `INSPECCIONAR_SECTOR`, seguido de la descarga secuencial del rango `[ts_ini, ts_fin]` para Nodo 1 y Nodo 2 con reintentos automáticos ante falla de `CRC16`.
  4. Integrar el flujo completo de extracción (detener muestreo → descargar ventana de ambos nodos → verificar `CRC16` → reanudar muestreo) y medir la velocidad efectiva de descarga (s de transferencia / min de datos).
* **Checkpoints medibles para revisión:**
  - [ ] **CP 4.1:** Transferencia de sectores completos de 512 bytes (Nodo → Concentrador → RPi) operativa con verificación de `CRC16-CCITT-FALSE` en Python.
  - [ ] **CP 4.2:** Validación forense: comparación byte a byte de una ventana multi-minuto descargada remotamente por Python contra la extracción física por USB con el script de `RSA-PPP-2026-11`, logrando **100 % de coincidencia**.
  - [ ] **CP 4.3:** Búsqueda binaria operando en ≤ 20 consultas por nodo y tabla documentada de tiempos reales de pausa/descarga para ventanas de 30 s, 60 s y 120 s.

---

### Fase 5: Correlación UTC↔`timestamp`, CLI Bajo Demanda y Validación Integral
* **Duración:** 14 horas (Semanas 5 y 6)
* **Objetivo:** Vincular el tiempo relativo del Concentrador con la hora UTC/local de la Raspberry Pi, implementar la interfaz de extracción por `fecha/hora + duración` y certificar la estación completa mediante ensayo prolongado.
* **Actividades técnicas:**
  1. Implementar el módulo/servicio en Python que al arrancar entregue la hora UTC inicial al flujo de registro, lance el muestreo continuo y consulte periódicamente al Concentrador pares `(hora_UTC_RPi, timestamp_global)` para construir una tabla de calibración temporal (compensando deriva del oscilador `FRC` y saltos por pausas de extracción).
  2. Construir el comando principal en Python `extraer_ventana(fecha_hora_inicio, duracion_seg, nodos)` que traduzca la solicitud UTC a rangos de `timestamp` por ciclo, ejecute la descarga y exporte archivos estructurados listos para análisis (CSV/binario + archivo de metadatos JSON con `t_utc_real`, `f_muestreo`, `crc_errores` y estadísticas).
  3. Ejecutar un **ensayo prolongado en banco** (mínimo 4–6 horas continuas con ambos nodos co-localizados), aplicando perturbaciones mecánicas con hora anotada antes y después de una descarga intermedia para forzar reinicio de segmento temporal.
  4. Procesar las ventanas extraídas remotamente por `fecha/hora + duración` con las herramientas de graficación/correlación de Fase 6 previa, midiendo coherencia de fase entre Nodo 1 y Nodo 2 y error horario respecto al reloj de la RPi.
* **Checkpoints medibles para revisión:**
  - [ ] **CP 5.1:** Servicio/módulo Python operativo registrando correlación periódica `(UTC_RPi ↔ timestamp)` y respondiendo a solicitudes por `fecha/hora + duración`.
  - [ ] **CP 5.2:** Ensayo prolongado aprobado: descarga exitosa bajo demanda de al menos 2 ventanas separadas temporalmente sin pérdida de continuidad operativa al reanudar.
  - [ ] **CP 5.3:** Gráficas de **co-localización remota** demostrando alineación de picos entre Nodo 1 y Nodo 2 (desfase nulo por muestra) y mapeo temporal UTC documentado con error cuantificado.

---

### Fase 6: Documentación Técnica, *Troubleshooting* y Contrato de Relevo
* **Duración:** 10 horas (Semana 6)
* **Objetivo:** Consolidar la documentación de ingeniería, la guía de resolución de incidencias y el contrato de interfaz para el futuro pasante que implementará la red multi-piso y MQTT.
* **Actividades técnicas:**
  1. Redactar `docs/referencia_proyecto_anterior.md` al inicio/cierre y actualizar `docs/troubleshooting/troubleshooting.md` con hallazgos reales de integración (`spidev`, permisos/flancos en `libgpiod`, conmutación half-duplex `MSRS485`, búsqueda binaria en buffer circular y deriva `FRC`).
  2. Documentar en un apartado específico del repositorio el **contrato de interfaz Python** (funciones públicas, formato de metadatos JSON y esquema de invocación segura ante concurrencia) para acoplar directamente un futuro cliente MQTT `EventDetected` y enlace WiFi ad-hoc multi-piso.
  3. Compilar gráficas de co-localización remota, métricas de tasa de descarga RS485/SPI y redactar el Informe Técnico Final de la pasantía de 90 horas.
* **Checkpoints medibles para revisión:**
  - [ ] **CP 6.1:** Contrato de API Python y guía de *troubleshooting* documentados y reproducibles desde cero en la Raspberry Pi.
  - [ ] **CP 6.2:** Borrador completo del Informe Técnico Final aprobado por el tutor y repositorio limpio en rama `main`.

---

## 4. Resumen de Fases y Cronograma Semanal (90 Horas)

El trabajo se organiza en bloques semanales promedio de **15 horas** durante **6 semanas**, manteniendo validaciones unitarias al cierre de cada fase:

| Fase | Semanas | Horas | Enfoque Principal |
| :---: | :---: | :---: | :--- |
| **Fase 1** | Semana 1 | **16 h** | Entorno Raspberry Pi OS actual (`spidev`/`libgpiod`) y enlace `SPI1` + `RP1` con Concentrador. |
| **Fase 2** | Semana 2 | **16 h** | Bus RS485 half-duplex bidireccional y control remoto de muestreo desde Python. |
| **Fase 3** | Semana 3 | **16 h** | Escritura circular, superbloque persistente e inspección de sectores en MicroSD. |
| **Fase 4** | Semanas 4–5 | **18 h** | Búsqueda binaria y descarga remota de ventanas (RS485 → SPI → RPi) con verificación byte a byte. |
| **Fase 5** | Semanas 5–6 | **14 h** | Correlación UTC↔`timestamp`, CLI por `fecha/hora + duración` y ensayo integral de co-localización. |
| **Fase 6** | Semana 6 | **10 h** | Guía de *troubleshooting*, contrato de relevo multi-piso/MQTT e Informe Técnico Final. |
| **Total** | **6 Semanas** | **90 h** | **Planificación Global de Continuación PPP (Estación de Un Piso)** |

---

## 5. Entregables y Criterios de Éxito de la Práctica Preprofesional

1. **Firmware Evolucionado en MikroC (Concentrador y Nodos):**
   * `Concentrador`: controlador `SPI1` esclavo con señalización `RP1`, puente bidireccional RS485 half-duplex (`MSRS485`) y soporte de muestreo continuo/pausable.
   * `Nodos`: almacenamiento circular con superbloque persistente, inspección rápida de cabeceras de sector y lectura/envío remoto de bloques de 512 bytes por RS485.
2. **Suite de Software en Python (Raspberry Pi OS Actual):**
   * Driver nativo moderno sobre `spidev` y `python3-libgpiod` (cero dependencias de `bcm2835` ni `wiringPi`).
   * Servicio de seguimiento temporal `(hora_UTC ↔ timestamp)` y CLI/API de extracción bajo demanda `fecha/hora + duración` con verificación `CRC16` y exportación estructurada.
3. **Evidencia Experimental y Validación:**
   * Prueba de estabilidad de 1000 transacciones SPI y conmutación RS485 sin colisiones.
   * Validación forense con **100 % de coincidencia byte a byte** entre descarga remota RS485→SPI y lectura física directa de la MicroSD.
   * Ensayo prolongado con gráficas de co-localización remota Nodo 1 vs. Nodo 2 y medición documentada de tiempos de pausa/descarga.
4. **Documentación Técnica y Contrato de Relevo:**
   * Informe Técnico Final formal de 90 horas, guía de *troubleshooting* y documentación de API Python lista para que el siguiente estudiante conecte MQTT y red WiFi ad-hoc multi-piso.
