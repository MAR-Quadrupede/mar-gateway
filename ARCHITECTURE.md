# `mar-gateway` — Architettura del servizio

Gateway WebSocket + bridge LoRa opzionale per il rover M.A.R.  
Per la topologia di sistema completa vedi il documento root [`../ARCHITECTURE.md`](../ARCHITECTURE.md).

---

## Ruolo

1. **Bridge MQTT → WebSocket** — subscribe `mar/#` su Mosquitto; inoltra ai client UI come `{topic, payload, ts}`.
2. **Command hub** — riceve `MOTION_CMD` / `ESTOP` / `RESUME` / `PING` dal WebSocket e pubblica sui topic di sicurezza/moto.
3. **LoRa telemetry** (opzionale) — aggrega telemetria compatta ~1 Hz verso la Ground Station; inoltra comandi RX radio verso MQTT.

Entry point: `websocket_gateway.py`. Radio: `lora_telemetry.py`. Config Mosquitto di riferimento: `mosquitto.conf` (usata anche dal compose root).

---

## Runtime

| Variabile | Default codice | Note |
| :--- | :--- | :--- |
| `MQTT_BROKER` / `MQTT_PORT` | `localhost` / `1883` | In compose: `mar-mosquitto` |
| `WS_PORT` | `8765` | NodePort K8s **30765** |
| `LORA_ENABLED` | `false` | Compose e configmap K8s: off |
| `LORA_BACKEND` | `auto` | `spi` / `usb` / `uart` / `simulated` |
| `LORA_PORT` | `/dev/ttyUSB0` | UART SX1262; su HAT GPIO spesso `/dev/ttyS0` / `ttyAMA0` |
| `LORA_BAUD` | `9600` | |
| `LORA_TX_INTERVAL` | `1.0` | secondi |

Backend `auto`: se esiste `/dev/spidev0.0` prova SPI RFM95; altrimenti UART; altrimenti simulated. Con backend esplicito, un fallimento **non** fa fallback automatico.

---

## Protocollo WebSocket

### Client → gateway

| `type` | Pubblicazioni MQTT |
| :--- | :--- |
| `ESTOP` | `mar/safety/estop` + `mar/control/motion` (STOP, motivo emergenza) |
| `RESUME` | `mar/safety/resume` (unico modo per sbloccare il latch ESTOP) |
| `MOTION_CMD` | `mar/control/motion` soltanto — non pubblica resume |
| `PING` | risposta topic `mar/gateway/pong` |

### Gateway → client

- Pacchetti telemetrici bridged da MQTT.
- Throttle su topic ad alta frequenza (`mar/lidar/scan`, `mar/fsm/state`).
- Hello di sessione su `mar/gateway/hello`.

---

## Bridge LoRa

Quando abilitato, il loop TX costruisce il frame ASCII descritto in [`../LORA_GROUND_LINK.md`](../LORA_GROUND_LINK.md) consumando:

- `mar/imu/telemetry`
- `mar/lidar/alert` / `mar/lidar/telemetry`
- `mar/ultrasonic/range` (e, se presente, `mar/ultrasonic/telemetry`)
- `mar/fsm/state`
- `mar/hardware/telemetry`

RX: linee grezze → `mar/lora/rx`. Stato periodico → `mar/lora/status`.

Sul campo la Ground Station tratta LoRa come **main link**; il gateway rover è l’altro capo del ponte RF.

---

## Deploy

| Ambiente | Come |
| :--- | :--- |
| Compose | Servizio `mar-gateway` in `../docker-compose.yml`, porta host `8765` |
| K8s | `../k8s/gateway.yaml` (+ env da `configmap.yaml`) |
| Privilegi | `privileged` + mount `/dev` se serve accesso radio/SPI |

Il broker MQTT **non** gira dentro questo processo: è il container/Service `mar-mosquitto` separato.
