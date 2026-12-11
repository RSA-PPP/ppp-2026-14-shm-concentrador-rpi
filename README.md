# ppp-2026-14-shm-concentrador-rpi

> **Red Sísmica del Austro (RSA) — Universidad de Cuenca**  
> Prácticas Preprofesionales (PPP) • Sistemas Embebidos, Comunicaciones SPI/RS485 y Linux Embebido (Raspberry Pi OS)

---

## 📋 Ficha Técnica del Proyecto

| Campo | Detalle |
| :--- | :--- |
| **Código Institucional** | `RSA-PPP-2026-14` |
| **Nombre del Proyecto** | Adaptación e Integración de Estación SHM sobre Raspberry Pi OS Actual, Bus SPI/RS485 y Nodos dsPIC33EP (Continuación de Nodos Sensores SHM) |
| **Pasante** | Geovanny Cullquicondo (`geovanny.cullquicondo@ucuenca.edu.ec`) |
| **Carrera / Institución** | Ingeniería en Telecomunicaciones — Universidad de Cuenca |
| **Tutor Institucional** | Ing. Milton Muñoz (`milton.munozc@ucuenca.edu.ec`) — RSA |
| **Duración / Horas** | 90 horas (6 semanas) • Presencial |
| **Fecha de Ejecución** | Por definir |
| **Estado** | `Por Iniciar` |

> 📖 **Proyecto Precedente:** Este repositorio es la continuación técnica de [`RSA-PPP-2026-11` - Validación Integral de Nodos Sensores SHM](https://github.com/RSA-PPP/ppp-2026-11-shm-nodos-sensores). Para detalles de empalme, mapeo de archivos y lecciones aprendidas, consulta la guía [docs/referencia_proyecto_anterior.md](docs/referencia_proyecto_anterior.md).

---

## 🎯 Descripción General y Objetivos

Este proyecto da continuidad a la modernización del sistema de Monitorización de Salud Estructural (SHM) de la Red Sísmica del Austro. Partiendo de los nodos sensores y el sincronismo validados en `RSA-PPP-2026-11`, esta etapa de **90 horas** integra la estación local completa (**Raspberry Pi ↔ Concentrador ↔ Nodos Sensores**), actualizando la capa de host hacia la **última versión de Raspberry Pi OS** con software **100 % en Python** (`spidev` y `python3-libgpiod`) para dejar atrás librerías obsoletas (`bcm2835` / `wiringPi`).

Los nodos continúan grabando de forma continua en tarjeta MicroSD (almacenamiento circular 24/7 con doble búfer) y se habilita el bus RS485 half-duplex bidireccional para controlar el muestreo, entregar la referencia horaria UTC desde la Raspberry Pi al arrancar (con correlación periódica para compensar deriva) y **extraer ventanas acelerométricas bajo demanda (`fecha/hora + duración`)** mediante búsqueda binaria por `timestamp` y transferencia RS485 → SPI → Python.

### Objetivos Clave
1. **Entorno RPi OS y Enlace SPI1/RP1 (16 h):** Configurar Raspberry Pi OS actual (`spidev` + `python3-libgpiod`) e implementar el esclavo `SPI1` con handshake `RP1` en `Concentrador.c`.
2. **RS485 Bidireccional y Control Remoto (16 h):** Habilitar conmutación half-duplex (`MSRS485`) a 500 kbps para comandos de estado, inicio continuo (`NUM_PULSOS_TREN = 0`) y parada ordenada desde Python.
3. **Almacenamiento Circular e Inspección de Sectores (16 h):** Incorporar superbloque persistente, rotación circular en MicroSD e inspección remota de cabeceras/timestamps por sector en `Main_SD.c`.
4. **Extracción Remota de Ventanas (18 h):** Implementar búsqueda binaria por `timestamp` y descarga de bloques de 512 bytes (RS485 → SPI → Python) con validación `CRC16` y coincidencia byte a byte frente a lectura USB directa.
5. **Correlación UTC, CLI Bajo Demanda y Ensayo Integral (14 h):** Construir el seguimiento temporal `(UTC_RPi ↔ timestamp)`, la CLI de extracción por `fecha/hora + duración` y validar co-localización remota en ensayo prolongado.
6. **Documentación y Contrato de Relevo (10 h):** Consolidar guía de *troubleshooting*, Informe Técnico Final y contrato de API Python para el futuro módulo multi-piso / MQTT.

> 📄 Para consultar el cronograma detallado semana a semana, la carga horaria y los checkpoints verificables, revisa el [Plan de Trabajo Oficial](docs/planificacion.md).

---

## 🏗️ Arquitectura del Sistema y Flujo de Trabajo

```text
+-----------------------------------------------------------------------------+
|                    ARQUITECTURA DE ESTACIÓN SHM LOCAL                       |
+-----------------------------------------------------------------------------+
|                                                                             |
|  [ADXL355 ±2g (125 Hz)] --> [Nodo Sensor dsPIC33EP] <--> [MicroSD Circular] |
|                                      ^                                      |
|                                      | RS485 Half-Duplex (500 kbps)         |
|                                      | + Pulso físico INT1 (125 Hz)         |
|                                      v                                      |
|                           [Concentrador dsPIC33EP]                          |
|                                      ^                                      |
|                                      | SPI1 Esclavo + GPIO RP1              |
|                                      v                                      |
|                    [Raspberry Pi OS + Python (spidev/libgpiod)]             |
|                    - Control de muestreo y referencia UTC                   |
|                    - Extracción bajo demanda (fecha/hora + duración)        |
|                    - Validación CRC16 y exportación CSV / JSON              |
+-----------------------------------------------------------------------------+
```

### Especificación Técnica de Buses y Formato de Datos
* **Interfaces y Protocolos:**
  * **Raspberry Pi ↔ Concentrador:** `SPI1` esclavo (`/dev/spidev0.0`, 500 kHz–1 MHz) + interrupción por flanco en `RP1` (`LATA4`) atendida vía `python3-libgpiod`.
  * **Concentrador ↔ Nodos Sensores:** Bus `RS485` half-duplex a `500 kbps` (`MAX485`, control `MSRS485`) + línea física de sincronización `INT1` (`125 Hz`).
* **Estructura del Sector Crudo en MicroSD (512 bytes, big-endian, heredado de `RSA-PPP-2026-11`):**
  | Campo | Longitud | Descripción |
  | :--- | :---: | :--- |
  | **Cabecera** | 4 bytes | Identificador fijo (`0xAA 0x55 0xAA 0x55`) |
  | **ID Dispositivo** | 2 bytes | Dirección del nodo (`0x0001` / `0x0002`) |
  | **Timestamp** | 4 bytes | Contador `uint32` de la primera terna del sector |
  | **Metadatos (`META`)** | 12 bytes | Banderas, `tsUltSec`, `PULSOS_POR_SEG`, ODR, `nTernas`, repetidas |
  | **Payload** | 486 bytes | 54 ternas × 9 bytes (X, Y, Z de 20 bits del ADXL355) |
  | **CRC16 + Fin** | 4 bytes | `CRC16-CCITT-FALSE` (2 B) + marcador final `0x55 0xAA` (2 B) |

---

## 📂 Estructura del Repositorio

> [!IMPORTANT]
> **Estructura Raíz Inmutable:** Para mantener la coherencia con los lineamientos de la RSA, la estructura de carpetas raíz (`data/`, `docs/`, `firmware/`, `python/`) no debe ser alterada ni renombrada sin previa coordinación con el tutor.

```text
ppp-2026-14-shm-concentrador-rpi/
├── data/
│   ├── evidence/              # Capturas instrumentales, oscilogramas y reportes de ensayo
│   └── raw_samples/           # Volcados de prueba (.bin / .csv) seleccionados para validación
│
├── docs/
│   ├── hardware/              # Esquemáticos, pinouts y mapeo GPIO RPi–Concentrador
│   ├── referencia_legacy/     # Material histórico curado de consulta (solo lectura)
│   ├── troubleshooting/       # Bitácora de incidencias técnicas y soluciones
│   ├── planificacion.md       # Documento rector del plan de trabajo (90 h) y checkpoints
│   └── referencia_proyecto_anterior.md  # Guía puente desde RSA-PPP-2026-11
│
├── firmware/
│   ├── common/                # Definiciones compartidas de protocolos y tramas
│   ├── concentrador/          # Firmware del Concentrador (SPI1 esclavo + RS485)
│   ├── drivers/               # Controladores base (RS485, MicroSD, ADXL355)
│   ├── nodo_sensor/           # Firmware de los Nodos Sensores (circular + lectura RS485)
│   └── tests/                 # Firmwares de prueba unitaria (SPI, half-duplex, circular)
│
├── python/
│   ├── rpi/                   # Software principal en Raspberry Pi OS (spidev + libgpiod + CLI)
│   ├── scripts/               # Herramientas de decodificación, validación y co-localización
│   └── utils/                 # Módulos auxiliares (CRC16, correlación temporal, exportación)
│
├── README.md                  # Este documento
└── .gitignore                 # Exclusiones de Git (MikroC, Python, binarios temporales)
```

---

## 🛠️ Herramientas y Requisitos de Desarrollo

* **Hardware / Instrumental:** 1 Nodo Concentrador y 2 Nodos Sensores (`dsPIC33EP256MC202` + `ADXL355` + `MAX485` + MicroSD), Raspberry Pi con interfaz SPI/GPIO `RP1`, programador PICkit 3, osciloscopio digital / analizador lógico y multímetro.
* **Entorno de Compilación Embebido:** MikroC PRO for dsPIC y MPLAB IPE v6.20.
* **Entorno en Raspberry Pi OS (última versión):**
  - Interfaz SPI habilitada (`/dev/spidev0.0`).
  - Python 3 con `python3-spidev`, `python3-libgpiod`, `numpy`, `scipy` y `matplotlib`.
* **Herramientas de PC:** Editor Hexadecimal [HxD](https://mh-nexus.de/en/hxd/) para verificación forense de sectores.

---

## 🚀 Puesta en Marcha y Compilación

### 1. Clonar el repositorio
```bash
git clone https://github.com/RSA-PPP/ppp-2026-14-shm-concentrador-rpi.git
cd ppp-2026-14-shm-concentrador-rpi
```

### 2. Compilación del Firmware
1. Abrir **MikroC PRO for dsPIC** (`Oscillator Frequency = 80.000000 MHz`, `FRCPLL`).
2. Abrir los proyectos en `firmware/concentrador/` y `firmware/nodo_sensor/` verificando la ruta de búsqueda hacia `firmware/drivers/`.
3. Compilar (`Build`) y grabar los `.hex` resultantes mediante **MPLAB IPE** y **PICkit 3**.

### 3. Ejecución en Raspberry Pi
```bash
cd python/rpi/
python3 <script_o_cli>.py
```

---

## 🛡️ Reglas de Trabajo y Control de Versiones

Para asegurar la calidad y trazabilidad del proyecto durante las prácticas:

1. **Rama Principal:** La rama activa de trabajo es **`main`**. Realiza commits frecuentes y atómicos al finalizar cada bloque o jornada de trabajo.
2. **Formato de Commits:** Utiliza la convención estándar en minúsculas:
   - `feat: nueva funcionalidad o controlador implementado`
   - `fix: corrección de bug en firmware, circuito o script`
   - `docs: actualización de documentación, esquemas o bitácora`
   - `test: incorporación o ejecución de pruebas unitarias/experimentales`
   - `refactor: optimización de código sin cambio de comportamiento`
3. **Integridad de Archivos:** No subas archivos temporales de compilación de MikroC (`.asm`, `.lst`, `.dci`, `.hex` intermedios) ni volcados binarios masivos. Apóyate en `.gitignore`.
4. **Control de Hitos por Git Tags:** Al culminar cada una de las **6 fases** del cronograma, crea una etiqueta fija (*tag*) para facilitar las revisiones:
   ```bash
   git tag -a v0.1.0 -m "Fase 1 completada: Entorno Raspberry Pi OS actual y enlace SPI1/RP1 validado"
   git push origin v0.1.0
   ```

   **Instrucciones de versionado para los tags:**
   * Utilice el **segundo dígito** de la versión para cada fase (`v0.x.0`), por ejemplo `v0.1.0` para la Fase 1, `v0.2.0` para la Fase 2, hasta `v0.6.0` para la Fase 6.
   * Utilice el **último dígito** por si necesita subir una corrección al tag (`v0.0.x`), por ejemplo `v0.1.1` tras observaciones de revisión.
   * El **primer dígito** se actualiza al cierre definitivo del proyecto (`v1.0.0`).

---

## 📞 Contacto y Soporte Institucional

* **Tutor Institucional:** Ing. Milton Muñoz (`milton.munozc@ucuenca.edu.ec`)
* **Institución:** [Red Sísmica del Austro (RSA)](https://redsismicaaustro.github.io/RSA-Metodologias) — Universidad de Cuenca
