# Radio link: RunCam WiFiLink 2 → Pablo

One 5.8 GHz link carries **video down** and **MAVLink both ways** (telemetry down, gamepad/gesture/voice commands up). There is no RC receiver, so this link *is* the control link. If it drops for 3 s, ArduPilot lands (`FS_GCS_TIMEOUT 3`).

```
FC SERIAL2 (HD VTX port) ──6-pin cable──► WiFiLink 2 (OpenIPC, wfb-ng air)
                                               │ 5.8 GHz, channel 161, key pair
Pablo: RTL8812AU (from the box) ── wfb-ng gs ──┤
          video  RTP/H.265 → UDP 5600 → ground/video   (python -m ground.video.view --codec h265)
          MAVLink          ↔ UDP 14550 ↔ ground/link    (--url udpin:0.0.0.0:14550)
```

## 1. Pablo (once)

Plug in the RTL8812AU that came in the WiFiLink box, then:

```bash
cd ~/Desktop/Drone/Wavelock && git pull
bash ground/radio/setup_pablo_radio.sh
```

The script does six things:
1. Installs the packages it needs.
2. **Blocks the kernel's own `rtw88_8812au` driver.** Pablo's kernel 7.0 has one, and it would claim the adapter first. If the script asks you to reboot, reboot and run it again.
3. Installs the patched `svpcom/rtl8812au` driver through DKMS, so it rebuilds itself after kernel updates. I compile-tested it against `7.0.0-42-generic`, Pablo's exact kernel.
4. Finds the adapter by its driver (`rtl88xxau_wfb`) and tells NetworkManager to leave it alone.
5. Installs the wfb-ng ground station and writes `/etc/wifibroadcast.cfg` from `ground/radio/wifibroadcast.cfg`: channel 161, video → 5600, MAVLink → 14550.
6. Installs the link key (step 2 below) and starts the `wifibroadcast@gs` service.

## 2. The key (the drone and Pablo must share it)

The WiFiLink makes its key pair on first boot. RunCam's guide says it writes a `gs.key` file to its **microSD card**.

1. Put a microSD card in the WiFiLink.
2. Power it once, props off, and wait about a minute. Power can come from the FC's 12 V HD VTX port, or a 9–22 V bench supply.
3. Take the card out and copy `gs.key` off it.
4. Install it on Pablo: `GS_KEY=/path/to/gs.key bash ground/radio/setup_pablo_radio.sh`.

A wrong or missing key looks like a working radio that shows nothing: `wfb-cli gs` counts packets but none decrypt.

## 3. The WiFiLink side (OpenIPC)

Use the OpenIPC Configurator, or the web UI over the included RJ45 cable. The field names vary by firmware version, so these are the settings to find:

| Setting | Value | Why |
|---|---|---|
| Channel | **161** | Must match `/etc/wifibroadcast.cfg`. Change both together if 161 is noisy where you fly. |
| TX power | **lowest** (25–100 mW) | Indoors, full 630 mW only adds heat and current draw. |
| Telemetry | **on, MAVLink, bidirectional** | Our *commands* go up this way, not just telemetry down. |
| Telemetry serial port | the UART on the 6-pin FC cable | ⚠️ Confirm on the bench: RunCam's notes call the exposed RX/TX pads UART2 |
| Telemetry baud | **115200** | Must equal `SERIAL2_BAUD 115` in `firmware/params/wavelock_real.parm`. |
| Video | 720p60 or 1080p30, H.265 | Start here. Raise it only if the link is clean. |

Don't replace RunCam's bootloader. OpenIPC's page suggests it, but a bad flash needs a CH341A programmer to recover, and we don't need it.

## 4. Bring-up checks (in order, props off)

1. `wfb-cli gs` shows packets, a non-zero RSSI, and no decryption errors.
2. Video: `uv run python -m ground.video.view --codec h265`. It prints the RTP payload type it detected, then shows the camera.
3. MAVLink: `uv run python -m ground.gamepad.live --url udpin:0.0.0.0:14550`. Messages from the FC should appear.
4. Commands go *up*: in QGC (also on `udpin:14550`), press △ on the pad and move the sticks. RC1–RC4 should move.
5. Failsafe drills (BUILD_GUIDE §9). Unplug the RTL8812AU while armed: the FC switches to LAND within 3 s.

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| Script stops at "No interface uses rtl88xxau_wfb" | The blocklist was just added, or the adapter isn't plugged in | Reboot and re-run. `dmesg \| tail -30` shows which driver grabbed it. |
| DKMS build fails | Leftover sources from an earlier failed install (wfb-ng issue #341) | The script removes them. If it still fails, send me `/var/lib/dkms/rtl8812au/*/build/make.log`. |
| Packets in `wfb-cli gs` but no video or telemetry | Key mismatch | Re-copy `gs.key` from the WiFiLink's SD card (step 2). |
| No packets at all | Channel mismatch, or the WiFiLink isn't powered | Check the channel on both sides. The WiFiLink needs 9 V or more. |
| Video viewer hangs with no error | Wrong RTP payload type (FFmpeg ignores mismatched RTP) | The viewer now detects it. If you forced `--payload`, drop it. |
| Telemetry down but sticks don't move RC1–4 | Telemetry is one-way on the WiFiLink | Enable bidirectional MAVLink in OpenIPC, then check `MAV_GCS_SYSID 255` on the FC. |
