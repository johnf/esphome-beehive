# Setting up

This guide takes an assembled monitor (see [Building](building.md)) to a working
device in Home Assistant with a calibrated scale.

> This page describes the firmware as it is now, written for the earlier
> FeatherS3D boards, which were never built. The new boards are drawn but not built, and where it
> disagrees with the [design decisions](adr/), they are right.

## Prerequisites

- Home Assistant with the ESPHome add-on installed

## Install the firmware

1. **Create a new device in ESPHome**

   - Open the ESPHome dashboard in Home Assistant
   - Click **+ New Device**
   - Choose **Continue** then **Skip this step** (we'll use our own config)
   - Enter a name (e.g., `beehive-monitor`) and click **Next**
   - Select **ESP32** as the device type
   - Click **Skip** to skip the installation for now

2. **Edit the configuration**

   Click **Edit** on the new device and use the following configuration:

   ```yaml
   # Include the beehive monitoring package. `refresh: always` re-fetches the
   # default branch on every run instead of using ESPHome's cached copy.
   packages:
     beehive:
       url: https://github.com/johnf/esphome-beehive
       files: [beehive-monitor.yaml]
       refresh: always

   # Device configuration (required)
   esphome:
     name: beehive-monitor
     friendly_name: Beehive Monitor

   esp32:
     framework:
       type: esp-idf
     variant: esp32s3
     flash_size: 16MB  # FeatherS3D has 16MB flash

   psram:
     mode: quad
     speed: 80MHz

   # I2C bus (required - must define with id matching i2c_bus_id substitution)
   i2c:
     id: i2c_bus
     sda: GPIO8
     scl: GPIO9
     scan: true
     # 100 kHz: fast mode's rise time fails on the hive cable
     frequency: 100kHz

   # WiFi configuration (required)
   wifi:
     ssid: !secret wifi_ssid
     password: !secret wifi_password
     fast_connect: true

   # Home Assistant API (required)
   api:
     reboot_timeout: 0s

   # Optional: enable logging during development
   logger:
     hardware_uart: USB_CDC
     level: DEBUG

   # Optional: override default pin assignments, I2C addresses, calibration
   # or audio thresholds (see beehive-monitor.yaml for the full list)
   # substitutions:
   #   i2c_bus_id: "i2c_bus"
   #   audio_hum_threshold: "6dB"
   ```

   A complete working example is in [example.yaml](../example.yaml).

3. **Configure secrets**

   ESPHome uses Home Assistant's secrets. Add to your `secrets.yaml`:

   ```yaml
   wifi_ssid: 'YourWiFiNetwork'
   wifi_password: 'YourWiFiPassword'
   ```

   Or use the ESPHome Secrets editor (three-dot menu → **Secrets**).

4. **Install to the device**

   - Click **Install** on the device
   - For first-time installation, choose **Plug into this computer** or
     **Manual download** to get the firmware binary
   - Flash via USB using the web installer at <https://web.esphome.io/>
   - Subsequent updates can use **Wirelessly** once connected; see
     [OTA updates](#ota-updates) for how to keep the device awake

Firmware has no releases. The package tracks the default branch, so every install
picks up the latest firmware.

## OTA updates

The device is only awake for a few seconds every five minutes, which is not long
enough to install firmware wirelessly. The package therefore reads a Home
Assistant boolean helper on every wake and stays awake while it is on.

1. In Home Assistant, go to **Settings → Devices & services → Helpers**, create a
   **Toggle** helper and name it `Beehive OTA mode`, so its entity ID is
   `input_boolean.beehive_ota_mode`. Use the `ota_mode_entity` substitution if
   you pick a different name or run several hives.

   Then go to **Settings → Devices & services → ESPHome**, open the device's
   integration entry, click **Configure** and enable **Allow the device to
   perform Home Assistant actions**. The device needs this to clear the helper
   if it's left on (see below).
2. Turn the helper on. Within five minutes the device wakes, sees it, and logs
   `OTA mode - staying awake`. It keeps taking readings every
   `ota_mode_interval` (default five minutes); the **Measure Now** button
   starts a cycle straight away.
3. Click **Install → Wirelessly** in the ESPHome dashboard. Once an upload
   starts the device will not sleep until it reboots into the new firmware.
4. After the reboot the device stays awake while the helper is on, so you can
   watch the logs. Turn the helper off and the device goes back to sleep
   straight away.

If the helper is left on, the device clears it after `ota_mode_max_awake`
(default 30 minutes) and goes back to sleep. Without the actions permission
from step 1 the device still sleeps after the timeout, but stays awake again on
the next wake until you turn the helper off.

To check which commit a device is running, look at **Firmware** on the device
page in Home Assistant, or for `Project johnf.esphome-beehive version <commit>`
in the boot log. A `-dirty` suffix means it was built from a checkout with
uncommitted changes.

The package defines the `ota` component. To add a password or other options,
extend it in your device configuration rather than declaring a second one:

```yaml
ota:
  - id: !extend ota_esphome
    password: !secret ota_password
```

## Save power

Once the device is working, these settings shorten each wake:

```yaml
wifi:
  ssid: !secret wifi_ssid
  password: !secret wifi_password
  fast_connect: true
  power_save_mode: light
  # Static IP eliminates DHCP negotiation, saving 1-3 seconds per wake
  manual_ip:
    static_ip: 192.168.1.100  # Choose an IP outside your DHCP range
    gateway: 192.168.1.1      # Your router's IP
    subnet: 255.255.255.0

api:
  reboot_timeout: 0s  # Prevent reboots when Home Assistant is unavailable

# Disable UART logging in production
logger:
  level: WARN
  baud_rate: 0
```

## Calibrate the scale

The package ships with placeholder calibration values that will not match your
load cells. Calibrate before trusting any weight reading.

Leave the [junction box](building.md#scale)'s lid off until step 3 shows the raw
value moving by a thousand or more counts per kilogram, so a wiring mistake is
easy to fix. Close it once it does, as [Building](building.md#scale) describes.

1. Turn on [OTA mode](#ota-updates) so the device stays awake, and view the
   device logs in the ESPHome dashboard (click **Logs**). Each measurement
   cycle logs seven raw NAU7802 values; use the middle of the range. Cycles
   repeat every `ota_mode_interval` (default 5 minutes); set it to `10s` while
   calibrating for quicker readings, or press the **Measure Now** button on
   the device page in Home Assistant to start a cycle immediately
2. With no weight on the platform, note the raw value
3. Place a known weight on the platform and note the raw value. Use at least
   20 kg so the calibration spans a realistic hive weight; a second known
   weight (e.g. 40 kg) improves accuracy further
4. Let the platform settle for a minute after each change before reading
5. Click **Edit** on the device and set the calibration substitutions:

   ```yaml
   substitutions:
     weight_cal_raw_1: "<raw_empty>"
     weight_cal_kg_1: "0"
     weight_cal_raw_2: "<raw_20kg>"
     weight_cal_kg_2: "20"
     weight_cal_raw_3: "<raw_40kg>"
     weight_cal_kg_3: "40"
     weight_cal_raw_4: "<raw_40kg>"
     weight_cal_kg_4: "40"
   ```

   A least-squares line is fitted through the four points, so repeating a
   point is fine if you only have two known weights.

6. Click **Install** → **Wirelessly** to update the device

## Fit the hive board

The [hive board](building.md#hive-parts) lies on top of the two centre top bars of the brood box,
under the queen excluder, at the centre of the box. Its cable runs back along the gap between those
bars and leaves through a notch in the back wall.

![Hive board, cable clip and keeper in place, with the blank beside them](../case/images/hive-in-place.png)

You need ten frames pushed together, a flat queen excluder, and at least 5 mm between the top bars
and the box's rim. Lay a straight edge across the rim to measure it. The cap stands 4.2 mm above the
top bars, or a little more if the board and its parts are at the thick end of their tolerances. With
less than 5 mm, cut shallow rebates for the cap in the two centre top bars.

### Cut the notch

Do this with the brood box empty. The notch is a U, 7 mm wide and 14 mm deep, cut down from the rim
of the back wall in line with the gap between the two centre frames.

1. With ten frames in the box and pushed together, mark the middle of the centre gap on the back
   wall's rim. Take the frames out.
2. On the outside, mark a point 10.5 mm below the rim, under the first mark. Drill a 7 mm hole
   there, square to the wall. It goes only through the thin part of the wall above the frame rests.
3. Saw straight down from the rim to each side of the hole, and clean up the sides with a file.
4. Drop in `notch_blank` with its flange outside. Its top must sit level with the rim or just below
   it. If it stands proud, deepen the notch, because it would hold the next box up.

### Place the board

1. Push the ten frames together, and brush the bees off the two centre top bars.
2. Snap `cable_clip` onto the cable, about halfway between the board and the notch, with its strip
   on the board's cap side.
3. Lower the board onto the two centre bars, cap up, with its cable towards the back and the mesh
   frame down in the gap. Centre it from front to back. The cap must sit flat on both bars.
4. Press the cable down into the gap, with the clip's strip lying across the bars, and lay it in the
   bottom of the notch.
5. Drop `notch_keeper` over the cable, flange outside. Check that it's level with the rim or just
   below it.
6. Lay the excluder on. It must rest on the rim all round, not on the cap.

### At each inspection

1. Prise up one edge of the excluder and free it from the cap with the hive tool before you lift it
   away. Bees glue the two together, and the board and cable would come up with it.
2. Lift out the keeper.
3. Free the cap from the top bars with the hive tool. Lift the board and cable out together, holding
   the cable right behind the cap, and hang them over the back wall. The clip stays on the cable.
4. Squeeze the mesh frame's two arms together and slide it out. The board stays in the cap. Look at
   the microphone's vent, without touching it, and the humidity sensor's two air slots. If the vent
   is sealed over with propolis, the microphone reads wrongly and needs replacing. If a slot is
   blocked, unclip the cap and clear it, without touching the sensor between the slots.
5. Scrape wax and propolis off the frame's mesh, or use a new `mesh_frame` if it's blocked. Slide it
   in until it clicks.
6. After the inspection, push the frames back together, scrape the two centre bars, and
   [place the board](#place-the-board) again.

### At each varroa treatment

1. Take the board and cable out before the treatment goes in, as for an inspection.
   [Using](using.md#varroa-treatments) says why.
2. Fit `notch_blank` in the notch.
3. Keep the board outside the hive, out of the rain and sun, until the treatment comes out. Then
   take the blank out and [place the board](#place-the-board) again.

## Tune the audio thresholds

The hive and queen states depend on thresholds that will need tuning for your
hive size, the board's position and background noise:

| Substitution | Default | Meaning |
|--------------|---------|---------|
| `audio_hum_threshold` | 6dB | Baseline band this far above the worker band → `humming` |
| `audio_no_colony_after` | 2d | No hum for this long → `no_colony` |
| `audio_queen_piping_threshold` | 15dB | A note this far above the surrounding frequencies counts as piping |
| `audio_modulation_duration` | 10s | Audio captured for the modulation spectrum and piping (4-60 s) |
| `audio_frames` | 4 | FFT frames averaged per reading; more is steadier but keeps the device awake longer |

To tune, record the band sensors in Home Assistant for a few days and set
`audio_hum_threshold` between the gap (baseline minus worker) on a quiet night
and the gap on a hot afternoon.

Queens pipe in short bouts that a 10 second capture can miss. Raise
`audio_modulation_duration` to 30s while queens are due.

The band edges can be overridden with a `bands:` block on the `bee_audio`
component, and the modulation band and rate with `modulation_band:` and
`modulation_rate:`:

```yaml
bee_audio:
  bands:
    worker:
      low: 170Hz
      high: 280Hz
```

[How it works](how-it-works.md#audio-analysis) explains the units and what each
band measures.
