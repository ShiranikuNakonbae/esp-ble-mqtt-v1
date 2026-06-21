# ESP32 BLE to MQTT Gateway

This project builds an ESP32 gateway that scans BLE advertisements, filters by MAC address, and forwards matching packets to an MQTT broker.

## Key features

- BLE scanning on ESP32 core 0
- WiFi configuration via captive AP/web UI on first boot
- MQTT broker configuration via web UI
- Optional BLE MAC filtering (comma-separated list)
- JSON payload publishing to a configurable MQTT topic
- Health monitoring with heap checks and optional preventive reboot
- Non-blocking packet queue between BLE scanner and MQTT publisher

## How it works

1. On startup, the device loads configuration from `Preferences` (NVS).
2. If no saved WiFi credentials exist, the ESP32 enters AP setup mode:
   - Starts `ESP32-Gateway-AP`
   - Hosts a web page to enter SSID and password
3. After WiFi is configured and connected, the device starts the main gateway UI:
   - MQTT broker settings
   - MQTT topic, QoS, retain flag
   - BLE target MAC filter
   - Factory reset button
4. BLE scanning runs in a dedicated FreeRTOS task on core 0:
   - Scans for Bluetooth LE advertisements
   - Accepts packets only when service data is present
   - Converts the advertiser MAC and raw payload to hex
   - Adds a timestamp in ISO 8601 format
   - Sends packets to a queue for the MQTT side
5. The main loop on core 1:
   - Maintains WiFi and MQTT connectivity
   - Drains the packet queue and publishes JSON messages to MQTT
   - Periodically checks heap health and can reboot if needed

## Web UI flow

- `/` when in AP mode: WiFi setup form
- `/` when in normal mode: gateway configuration page
- `/savewifi`: save WiFi credentials and reboot
- `/savemqtt`: save MQTT/ble settings and reboot
- `/resetwifi`: clear all saved settings and reboot
- `/status`: live diagnostics page

## Configuration options

- `mqtt_server`: MQTT broker address
- `mqtt_port`: MQTT broker port (default `1883`)
- `mqtt_user` / `mqtt_pass`: optional MQTT authentication
- `mqtt_topic`: MQTT topic for published sensor packets
- `mqtt_qos`: MQTT Quality of Service (`0` or `1`)
- `mqtt_retain`: retain published messages (`true` or `false`)
- `ble_mac`: comma-separated target MAC addresses
  - Use 12 hex digits per address, e.g. `C300006C5E3F`
  - Leave blank to accept all BLE devices

## MQTT payload format

Each published message is JSON:

```json
{
  "timestamp":"2026-06-21T12:34:56.000Z",
  "mac":"C300006C5E3F",
  "rssi":-65,
  "rawData":"0201061AFF4C000215..."
}
```

## Build and upload

This project uses PlatformIO with the `esp32dev` environment.

```sh
platformio run
platformio run --target upload
platformio device monitor
```

## Dependencies

Configured in `platformio.ini`:

- `knolleary/PubSubClient` for MQTT
- `bblanchon/ArduinoJson` (included in `lib_deps`)

## Notes

- The gateway uses a queue to avoid blocking BLE scanning when MQTT is unavailable.
- If saved WiFi credentials fail, the device clears them and re-enters AP setup mode.
- The `PREVENTIVE_REBOOT_HOURS` constant in `src/main.cpp` can be adjusted to enable periodic reboot.
