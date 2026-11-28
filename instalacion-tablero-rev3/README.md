# Instalación del tablero — Rev. 3.0

**Tablero de automatización Orquideario UVG** · Trabajo de graduación – Ingeniería Electrónica, UVG
Autora: Lisbeth Arévalo

Esta carpeta contiene **la programación de los Heltec y el flujo de Node-RED conforme a los
Planos Eléctricos Rev. 3.0 (Ref. 0309, octubre 2026)**. Es la versión para **ensamblar,
instalar y hacer las pruebas de operación** en el Orquideario del Jardín Botánico UVG.

Los planos (PDF y DXF) están en la carpeta compartida de SharePoint
*Instalación Tablero Rev 3.0*. Los nombres de equipos, bornes y pines del código son los
mismos de los planos (-A1, -A3, -K1, -S0…-S3, -H1, -H2, X5, X6, X7, Jx-n…).

> El código del prototipo de laboratorio queda en el resto del repositorio, sin cambios.
> Esta carpeta parte de sus versiones funcionales (receptor v6, transmisor v5 y el flujo
> de Node-RED) y **solo agrega** lo que piden los planos. El detalle línea por línea está
> en `cambios/`.

---

## Contenido

```
instalacion-tablero-rev3/
├── README.md
├── firmware/
│   ├── heltec_v3_RECEPTOR_v7/heltec_v3_RECEPTOR_v7.ino   ← -A1, tablero T1
│   └── transmisor_relay_v6/transmisor_relay_v6.ino       ← -A3, nodo de adquisición T2
├── node-red/
│   └── flujo-orquideario_rev3.json
└── cambios/
    ├── receptor_v6_a_v7.diff
    ├── transmisor_v5_a_v6.diff
    └── node-red_cambios.diff
```

## Correspondencia con los planos

| Archivo | Equipo | Hojas del plano |
|---|---|---|
| `heltec_v3_RECEPTOR_v7.ino` | -A1 Heltec WiFi LoRa 32 V3 (receptor), tablero T1 | 002, 003, 004, 005, 009 |
| `transmisor_relay_v6.ino` | -A3 Heltec WiFi LoRa 32 V3 (transmisor), nodo T2 | 005, 006, 009 |
| `flujo-orquideario_rev3.json` | PC de supervisión (Node-RED · MQTT) | 005 |

### -A1 receptor v7 (tablero T1)

| Señal | GPIO (Jx-n) | Borne | Dispositivo |
|---|---|---|---|
| Selector MAN (1) / AUTO (2) | GPIO4 (J3-15) | X6:1 | -S1 3-4 NO · LOW = AUTO |
| Arranque | GPIO5 (J3-16) | X6:2 | -S2 13-14 NO · LOW = Arranque |
| Paro | GPIO6 (J3-17) | X6:3 | -S3 11-12 NC · HIGH = Paro |
| Paro de emergencia | GPIO7 (J3-18) | X6:4 | -S0 21-22 NC · HIGH = Emergencia |
| Relé válvula -Y1 | GPIO47 (J2-13) | X6:5 | -K1 IN1 (jumper en H) |
| Relé reserva | GPIO48 (J2-14) | X6:6 | -K1 IN2 · siempre LOW |
| Piloto verde | GPIO40 (J3-9) | X6:7 | -K2 IN+ → -H1 |
| Piloto rojo | GPIO41 (J3-8) | X6:8 | -K3 IN+ → -H2 |
| Alimentación | 5V (J2-2) / GND (J2-1) | X5:2 / X5:6 | Bus 5 VDC |

### -A3 transmisor v6 (nodo T2)

| Señal | GPIO (Jx-n) | Borne | Dispositivo |
|---|---|---|---|
| TX → DI | GPIO5 (J3-16) | — | -A4 MAX485 |
| RX ← RO | GPIO6 (J3-17) | X7:8 | divisor R1/R2 (X7:7–8) desde -A4 RO |
| DE + RE | GPIO4 (J3-15) | — | -A4 (DE y RE puenteados en el módulo) |
| Alimentación | 5V (J2-2) / GND (J2-1) | X7:2 / X7:5 | Bus 5 VDC |

Sensor -B1 Tzone TZ-THT03R: Modbus RTU 9600 8N1, dirección 1 (DIP: solo el interruptor 8 en ON).
Registros: 0 = temperatura ×0,1 °C (con signo) · 1 = HR ×0,1 % · 0x7FFF = sensor anormal.

---

## 1. Antes de cargar: configuración

En `heltec_v3_RECEPTOR_v7.ino`, sección **WiFi / MQTT / OTA**:

| Dato | Dónde | Qué poner |
|---|---|---|
| Red | `#define RED_TABLERO` | `0` = red de pruebas · `1` = router -A2 del tablero |
| SSID y clave del router -A2 | bloque `#if RED_TABLERO` | los configurados en el GL.iNet |
| IP de la PC de supervisión | `MQTT_BROKER` (bloque `RED_TABLERO`) | IP fija (reserva DHCP en -A2), p. ej. 192.168.8.10 |
| Clave OTA | `OTA_PASSWORD` | clave propia. La primera carga por OTA pide la clave anterior (`orquideario`) |
| IDs de sensores | `SENSOR_IDS` | S1 ID012101 · S2 ID012129 · S3 ID012097 · S4 ID012127 · S5 ID012107 · S6 ID012096 |

> ⚠️ No subir a GitHub las claves reales: deja los marcadores `CAMBIAR` en el repositorio
> y pon las claves solo en la copia que cargas a la placa.

En la PC de supervisión: Mosquitto en el puerto 1883 y Node-RED con el nodo de Telegram ya configurado.

## 2. Carga del firmware

- Placa: **Heltec WiFi LoRa 32(V3)**.
- Librerías: RadioLib (jgromes), U8g2 (oliver), PubSubClient (knolleary), ModbusMaster (Doc Walker, solo -A3).
- Cada `.ino` va dentro de una carpeta con su mismo nombre (así ya está organizado).
- Primera carga por cable USB **con el bus de 5 VDC desconectado** (solo una fuente a la vez).
  Las siguientes cargas del receptor pueden ser por OTA (`orquideario-receptor`).
- No energizar -A1 ni -A3 sin la antena conectada (riesgo de dañar el SX1262).

Orden recomendado (una capa a la vez):
1. -A1 receptor v7 → probar en banco (sección 4).
2. -A3 transmisor v6 → probar la lectura de -B1 y el enlace LoRa.
3. Node-RED → importar el flujo y probar el dashboard.

## 3. Importar el flujo de Node-RED

1. Respalda el flujo actual: menú ☰ → Exportar → Todos los flujos → Descargar.
2. Menú ☰ → Importar → selecciona `flujo-orquideario_rev3.json`.
3. Cuando aparezca el aviso de nodos que ya existen, elige **Reemplazar** (los IDs son los mismos del flujo actual).
4. **Deploy**.

Cambios del flujo (detalle en `cambios/node-red_cambios.diff`):
- Grupo nuevo **"Página 9 — Tablero T1"**: se suscribe a `orquideario/tablero/estado`. El modo
  de operación sigue al selector -S1 y se envía un aviso por Telegram al accionar o liberar
  -S0 y al rearmar. El aviso por Paro -S3 queda desactivado (`AVISAR_PARO = false`).
- Configuración: el toggle de modo queda bloqueado mientras el receptor esté en línea (lo define -S1).
- Control de riego: muestra el estado del tablero y no permite abrir con paro, emergencia o
  rearme pendiente. El riego automático tampoco pide abrir en esos casos.
- Textos para los motivos nuevos del receptor v7.

## 4. Comportamiento del tablero (receptor v7)

| Mando / estado | Qué hace |
|---|---|
| -S0 Paro de emergencia | -S0 11-12 corta -Y1 por hardware; -S0 21-22 avisa al -A1, que apaga -K1 y bloquea todo encendido |
| Soltar -S0 | Queda **rearme pendiente**: el primer toque de -S2 solo rearma |
| -S3 Paro | Apaga -K1 al instante (también por interrupción) y bloquea el encendido mientras esté presionado |
| -S1 en AUTO | Manda Node-RED (riego automático). -S2 no hace nada |
| -S1 en MAN | -S2 arranca el riego local. Los botones del dashboard también funcionan |
| Cambiar -S1 con riego activo | El riego se detiene |
| Riego local (-S2) | No se corta si se pierde la red. Lo limita Node-RED (180 s) o el respaldo local (300 s) |
| Riego por orden MQTT | Se corta si se pierde WiFi/MQTT (igual que v6) |
| Cable de -S3 o -S0 cortado | La entrada queda en HIGH → paro/emergencia (falla segura) |

| Piloto | Significado |
|---|---|
| -H1 verde encendido | Riego activo (-K1 CH1 cerrado) |
| -H2 rojo fijo | Paro de emergencia, rearme pendiente o Paro presionado |
| -H2 rojo intermitente | Falla: sin WiFi, sin MQTT o sin radio LoRa |

### Tópicos MQTT

| Tópico | Publica | Contenido |
|---|---|---|
| `orquideario/lora/1` … `/6` | -A1 | humedad de sustrato (-B11 a -B16) |
| `orquideario/ambiente` | -A1 | HR y temperatura de -B1 |
| `orquideario/riego/cmd` | Node-RED | ON / OFF |
| `orquideario/riego/estado` | -A1 (retain) | rele, estado, motivo, segOn, maxSeg |
| `orquideario/receptor/estado` | -A1 (retain + LWT) | online / offline |
| `orquideario/tablero/estado` | -A1 (retain) · **nuevo** | modo, arranque, paro, emergencia, rearme, falla, rele, h1, h2 |

## 5. Pruebas de operación

**En banco** (-A1 solo, con jumpers a GND en lugar de los mandos):
1. GPIO6 y GPIO7 a GND (contactos NC en reposo). Sin ellos arranca en Paro + Emergencia: es lo correcto.
2. GPIO4 libre (MAN) → tocar GPIO5 a GND → -K1 enciende (`local`) y -H1 enciende.
3. Soltar GPIO6 → -K1 apaga (`paro`) y -H2 queda fijo.
4. Soltar GPIO7 → emergencia; un ON por MQTT se rechaza (`bloqueo_emergencia`). Reconectar → tocar GPIO5 (rearma) → tocarlo otra vez (arranca).
5. GPIO4 a GND (AUTO) con riego activo → apaga (`cambio_modo`); GPIO5 ya no arranca.
6. Apagar la red → un riego por MQTT se corta, uno local sigue; -H2 parpadea.
7. GPIO48 siempre en LOW.

**En sitio** (tablero ensamblado):
- **PR-1** -K1 conmuta con los 3,3 V del GPIO47 (jumper en H).
- **PR-2** Desconectar el cable de -S0 y de -S3 → el sistema se detiene (falla segura).
- **PR-3** -S0 con riego activo → -Y1 se cierra aunque el -A1 esté colgado (-S0 11-12).
- **PR-4** Verificar la marcación real de los bornes de -S2 y -S3 (IEC 60947-5-1).
- **PR-5** -B1 con DIP en dirección 1 → lectura Modbus correcta a 9600 8N1 (OLED del -A3 y página Sensor Ambiental).
- Ajustar +V ADJ de -G1 a 24,0 V y los potenciómetros de -U1 y -U2 a 5,1 V **antes** de conectar cargas.

## Notas

- **Transmisor v6 = sensor real.** Lee el mapa de registros del TZ-THT03R (temperatura en el
  registro 0, HR en el 1). El Arduino Nano del prototipo usa el orden inverso, así que con el
  Nano los valores salen intercambiados: para pruebas con el Nano usa el transmisor v5.
- El modo simulación del dashboard alimenta las mismas variables que usa el riego automático:
  mantenerlo **apagado** en operación.
- Tiempo máximo de apertura: Node-RED 180 s (operación) · firmware 300 s (respaldo si Node-RED o la red fallan).
