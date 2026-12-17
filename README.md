# SenseCAP Camera Viewer

Firmware that turns a [Seeed Studio SenseCAP Indicator D1](https://www.seeedstudio.com/SenseCAP-Indicator-D1-p-5643.html) (ESP32-S3, 480x480 touchscreen) into a motion-triggered snapshot viewer for a Synology Surveillance Station NAS. When a camera detects motion, Surveillance Station calls the device's web server, which fetches a snapshot over the Synology API and displays it on screen with the camera name and timestamp overlaid.

Built with [PlatformIO](https://platformio.org/) + Arduino framework.

## Features

- Fetches JPEG snapshots from Synology Surveillance Station's `SYNO.SurveillanceStation.Camera` API (not RTSP)
- Auto-discovers every camera configured on the NAS — no need to hardcode camera IDs
- Optional second NAS/Surveillance Station instance (e.g. a remote site reached over Tailscale), with cameras routed to the right NAS by name prefix
- On-screen overlay: camera name and date/time, independently toggleable, with 12/24-hour and Y-M-D/M-D-Y/D-M-Y format options
- Selectable time zone (US zones, UTC, UK/Europe, Australia Eastern) with automatic daylight-saving changes; defaults to US Pacific
- On-device photo history (6-frame ring buffer) with left/right touchscreen arrows to browse recent captures, instant redisplay with no re-fetch or re-decode
- Adjustable delay (default 1s) between a motion webhook and the snapshot fetch, since Surveillance Station's snapshot often shows the scene from just before the detection
- Web UI for live viewing, NAS/display settings, and camera list
- WiFi setup via captive portal (WiFiManager) on first boot or if the saved network can't be reached
- Screensaver with tap-to-wake

## Hardware

- SenseCAP Indicator D1 (ESP32-S3 + RP2040, though this firmware only uses the ESP32-S3 side — the SD card slot is wired to the RP2040 and isn't accessible from here)
- A Synology NAS running Surveillance Station, reachable from the device's network

## Building and flashing

```
pio run                                    # build
pio run -t upload --upload-port <port>     # flash
pio device monitor --port <port>           # serial console
```

### Over-the-air updates

Once a device runs OTA-capable firmware, later updates can go over WiFi:

```
pio run -e sensecap_indicator_ota -t upload --upload-port <device-ip>
```

The upload is password-protected. The first build on a machine generates a random password into `ota_password.txt` (gitignored) and builds it into the firmware; the OTA upload sends the same password. Keep that file: a device only accepts updates with the password it was built with, so losing the file, or building on a different machine, means the next update has to go over USB.

What the screen shows during an update:

1. "Updating firmware..." for about 2 seconds.
2. The progress in 10% steps ("Updating firmware... 10%" through 90%), each lit for about ¾ second, with the screen dark in between. The display can't stay lit through the update: writing flash scrambles it, so the screen goes dark during each write and lights up only between writes. The pauses add about 7 seconds to an update.
3. "Update done, restarting", then the device reboots.

If the update fails, the screen shows "Firmware update failed (n)" with the error code, then goes to the screensaver after 30 seconds. The device keeps running its old firmware, so it's safe to run the upload again. Error 4 usually means the upload stalled on the network: the uploader gives up when the device doesn't acknowledge a chunk within 10 seconds, and the device waits up to 10 seconds for each chunk before giving up itself.

## First-time setup

1. On first boot (or if saved WiFi can't be reached), the device opens a `SenseCAP-Setup` WiFi access point with a captive portal. Connect to it and fill in your WiFi credentials plus the NAS host/port/username/password.
2. Once connected, open `http://<device-ip>/` for the live viewer, or `http://<device-ip>/settings` for NAS connection and display overlay settings.
3. On `/settings`, pick your **Time zone** under Display Overlay. The device gets UTC from NTP and converts it locally, so the on-screen clock is only right once the zone matches where the device is. It defaults to US Pacific, takes effect as soon as you save, and follows daylight saving on its own.

## Setting up motion triggers in Surveillance Station

Create an **Action Rule** per camera with a **Webhook** action:

- Method: `GET`
- URL: `http://<device-ip>/motion?cam=%DEVICE_NAME%`

Synology's "Add ingredient" picker provides `%DEVICE_NAME%` (the triggering camera's name) — using it means every camera's rule can share the same URL pattern instead of hardcoding a different numeric camera ID per rule. The device resolves the name to Synology's internal camera ID automatically (falling back to treating the value as a literal numeric ID for old-style rules).

**Camera names must not contain spaces.** Synology's ingredient substitution doesn't URL-encode the value, and a raw space in an HTTP request line truncates the request before it reaches the device. Use single-word names (`KitchenDoor`, not `Kitchen Door`) or `-`/`_` separators. If you'd rather not rename cameras, a hardcoded numeric ID (`cam=14`) always works regardless of spaces — check the current id/name mapping at `http://<device-ip>/cameras`.

## Second NAS / second location (e.g. over Tailscale)

The device can pull from two separate Surveillance Station installs — useful if you have a second NAS at another site (reached over Tailscale or any other VPN) and want its cameras to show up on the same screen.

1. On `/settings`, fill in the "Second NAS" section: host/IP, port, username, password.
2. Make sure every camera name is unique across *both* NASes — the device resolves a webhook's `cam` name by searching both sites' camera lists combined, with nothing else to disambiguate a collision. Then point the second site's Action Rule webhooks at the same device, same as the first: `http://<device-ip>/motion?cam=%DEVICE_NAME%`.

An `unknown cam` (HTTP 400) response for a second-site camera almost always means either the name doesn't exactly match what's configured on that NAS, or the device hasn't successfully logged into the second NAS (check the serial log for `[SS] site1 ...` lines). A device unreachable purely due to routing (e.g. a Tailscale ACL blocking the NAS→device path) would instead show up as the webhook never getting a response at all, not a 400.

Bare numeric `cam=<id>` values (old-style rules) always resolve against the first NAS, exactly as before.

## Web endpoints

| Endpoint | Method | Purpose |
|---|---|---|
| `/` | GET | Live viewer page |
| `/status` | GET | JSON: current state, last camera shown, and device health (see below) |
| `/cameras` | GET | JSON camera id/name list (`?refresh=1` to force a re-fetch from the NAS) |
| `/snapshot` | GET | Last fetched JPEG (raw bytes) |
| `/trigger`, `/motion` | GET | `?cam=<id-or-name>` — fetch and display a snapshot |
| `/settings` | GET/POST | NAS connection + display overlay settings (incl. time zone) |
| `/reconfigure` | GET | Clears WiFi + NAS settings and reboots into setup mode |

### `/status` fields

| Field | Meaning |
|---|---|
| `state` | `image`, `screensaver` or `error` |
| `lastCam` | Combined id of the last camera fetched (`0` if none since boot) |
| `busy` | `true` while a snapshot is queued or being fetched |
| `uptimeS` | Seconds since boot |
| `rssi` | WiFi signal strength in dBm (−60 or higher is strong, below −80 is weak) |
| `ip`, `ssid` | Current IP address and WiFi network |
| `bssid` | MAC address of the access point the device is connected to |
| `wifiDrops` | WiFi disconnects since boot |
| `wifiLastReason` | ESP-IDF `wifi_err_reason_t` code of the latest disconnect (e.g. `200` beacon timeout, `201` network not found) |

The main page shows these under **Device status**, below the State line.

## WiFi

**Power saving is off.** The ESP32 normally sleeps its radio between the access point's beacons, which on some networks added up to ~660 ms of latency even at a strong signal (−36 dBm). That slowed snapshots and made over-the-air updates time out. The device is always on mains power, so the firmware keeps the radio awake (`WiFi.setSleep(false)`). Average ping dropped from 134 ms to about 49 ms on the network where this showed up.

**Strongest access point.** On a network with several access points, the device scans every channel and joins the one with the strongest signal for the saved network name, at boot and on every reconnect. Without this, the ESP32 joins the first access point it hears, which can be a distant one. The **Access point** line under Device status (`bssid` in `/status`) shows which one it's on.

**Recovery.** If the WiFi link drops after boot, the device retries with its saved credentials every 30 seconds until it reconnects. It does not reboot for this, because a boot that can't reach the saved network opens the setup portal instead. A non-zero `wifiDrops` on a device that's still answering means it recovered on its own.

## Known hardware quirks

- This specific display has a rotated color channel mapping and a rotated touch axis (both corrected in software — see `remap_pixel()` and `readTouch()` in `main.cpp`). If you're porting this to a different unit, don't assume these hold without re-verifying.
- There's a long-running, not-fully-resolved intermittent display corruption issue under certain timing conditions (see comments throughout `main.cpp`). Touch polling interval was tuned as a partial mitigation; if you see "split screen" artifacts, that's a known open issue, not a new bug.

## License

Public domain — see [LICENSE](LICENSE) (The Unlicense).
