# Microservizio: `mar-gateway`

**WebSocket command/telemetry gateway + bridge LoRa opzionale**

Collega il bus MQTT on-rover (`mar-mosquitto`) agli operatori (dashboard, mobile, ground station in fallback IP) e, se abilitato, alla radio 868 MHz.

- Architettura del servizio: [`ARCHITECTURE.md`](ARCHITECTURE.md)
- Sistema completo: [`../ARCHITECTURE.md`](../ARCHITECTURE.md)
- Protocollo LoRa: [`../LORA_GROUND_LINK.md`](../LORA_GROUND_LINK.md)

---

## Cosa fa

1. Subscribe MQTT `mar/#` → fan-out WebSocket sulla porta **8765** come `{topic, payload, ts}`.
2. Riceve comandi WS e li pubblica su `mar/control/*` e `mar/safety/*`.
3. Opzionale: `LoRaRadio` + `LoRaBridge` per telemetria ASCII ~1 Hz e comandi radio.
4. Throttle su topic ad alta frequenza (`mar/lidar/scan`, `mar/fsm/state`).

Entry point: `websocket_gateway.py`. Radio: `lora_telemetry.py`. Config Mosquitto di riferimento: `mosquitto.conf` (usata anche dal compose root).

---

## Protocollo WebSocket

### Client → gateway

```json
{"type":"PING"}
{"type":"RESUME"}
{"type":"ESTOP"}
{"type":"MOTION_CMD","data":{"cmd":"FORWARD","param":"50","reason":"UI","state":"MANUAL"}}
```

| `type` | Effetto MQTT |
| :--- | :--- |
| `ESTOP` | `mar/safety/estop` + `mar/control/motion` STOP |
| `RESUME` | `mar/safety/resume` (sblocca latch ESTOP) |
| `MOTION_CMD` | solo `mar/control/motion` (non auto-resume) |
| `PING` | risposta `mar/gateway/pong` |

Dedup comandi tipico: **200 ms**.

### Gateway → client

```json
{"topic":"mar/fsm/state","payload":{...},"ts":1733777777.1}
```

All’connect: `mar/gateway/hello` con `clients`, `cached_topics`, `mqtt_messages`.  
Throttle: scan LiDAR min interval ~0.15 s (max ~180 punti); FSM state ~0.1 s.

---

## LoRa (opzionale)

| Env | Default | Note |
| :--- | :--- | :--- |
| `LORA_ENABLED` | `false` | Compose/K8s: off |
| `LORA_BACKEND` | `auto` | `spi` / `usb` / `uart` / `simulated` |
| `LORA_PORT` | `/dev/ttyUSB0` | HAT GPIO spesso `ttyS0`/`ttyAMA0` |
| `LORA_BAUD` | 9600 | |
| `LORA_TX_INTERVAL` | 1.0 | secondi |

Frame TX tipico e mapping topic: vedi `LORA_GROUND_LINK.md`.  
Pub diagnostica: `mar/lora/rx`, `mar/lora/status`.

Sul campo la Ground Station tratta LoRa come **main link**; questo servizio è l’altro capo del ponte RF quando abilitato.

---

## Porte

| Porta | Uso |
| ---: | :--- |
| 8765 | WebSocket |
| 30765 | NodePort K8s → 8765 |

---

## Struttura

```text
mar-gateway/
├── websocket_gateway.py
├── lora_telemetry.py
├── mosquitto.conf
├── Dockerfile
├── requirements.txt
├── requirements-raspberrypi.txt
├── k8s/
├── ARCHITECTURE.md
└── README.md
```

Il broker MQTT **non** gira dentro questo processo: è il container/Service `mar-mosquitto` separato.

---

## Avvio

```bash
pip install -r requirements.txt
MQTT_BROKER=localhost WS_PORT=8765 python websocket_gateway.py

LORA_ENABLED=true LORA_BACKEND=auto LORA_PORT=/dev/ttyS0 python websocket_gateway.py
```

In Docker Compose root LoRa è **disabilitato** di default; decommentare i `devices` e impostare `LORA_ENABLED=true` sul Pi con HAT montato. Privilegi + mount `/dev` necessari per radio/SPI.
