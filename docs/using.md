# Using the monitor

Once the device is [set up](setup.md), its sensors appear in Home Assistant
automatically.

> This page describes the firmware as it is now, written for the earlier
> FeatherS3D boards, which were never built. The new boards are drawn but not built, and where it
> disagrees with the [design decisions](adr/), they are right.

## Sensors

### Hive state

| State | Description |
|-------|-------------|
| `humming` | Colony hum heard in two readings in a row. Loudest on hot afternoons |
| `quiet` | No hum, which is normal at night and in cool weather |
| `no_colony` | No hum for `audio_no_colony_after`. The timer restarts on power-up or a firmware update |

### Queen state

Piping from virgin queens, found by its pitch and rhythm, means an afterswarm
is likely. It is no warning of the first swarm: in undisturbed colonies,
piping starts 4 to 7 days after the first swarm leaves
([Ramsey et al. 2020](https://pmc.ncbi.nlm.nih.gov/articles/PMC7298004)).
Opening the hive can also set queens piping within a couple of hours, so piping
just after an inspection means little. A laying queen is silent, so
`not_heard` says nothing about whether the colony has a queen.

| State | Description |
|-------|-------------|
| `not_heard` | No piping in this reading |
| `tooting` | A virgin queen has emerged, so an afterswarm is likely |
| `quacking` | Queens are still in their cells |
| `tooting_and_quacking` | Both, so an afterswarm is likely |

Queen Piping Detected turns on whenever either is heard.

### Frequency bands

Levels in dB re FS²/Hz; see [How it works](how-it-works.md#audio-analysis).

| Sensor | Frequency Range | Purpose |
|--------|-----------------|---------|
| Low Frequency | 60-100 Hz | Low frequency content |
| Baseline Hum | 100-200 Hz | Normal colony activity |
| Worker Activity | 180-260 Hz | Worker bee flight |
| Queen Quacking | 200-350 Hz | Virgin queen in cell |
| Queen Tooting | 350-500 Hz | Emerged virgin queen |
| Queenless Mid | 478-677 Hz | Queenless indicator |
| Queenless High | 876-1080 Hz | Queenless indicator |

### Derived audio metrics

| Sensor | Unit | Description |
|--------|------|-------------|
| Dominant Frequency | Hz | Peak frequency in 60-600 Hz range |
| Sound Level | dB | RMS sound level above 60 Hz |
| Spectral Centroid | Hz | Centre of mass of spectrum |
| Modulation Index | % | Share of 150-250 Hz envelope power modulating at 10-25 Hz |
| Modulation Frequency | Hz | Strongest modulation rate of the 150-250 Hz envelope (1-40 Hz) |

Modulation Index and Modulation Frequency are new and uncalibrated. Log them for
a season alongside your inspections before trusting them, and compare
night-time readings (roughly 8-11 pm, when foragers are home) rather than
daytime ones.

### Weight and climate

| Sensor | Unit | Description |
|--------|------|-------------|
| Hive Weight | kg | Whole hive, once [calibrated](setup.md#calibrate-the-scale) |
| Hive Temperature | °C | Brood box air |
| Hive Humidity | % | Brood box air |

### Power

| Sensor | Unit | Description |
|--------|------|-------------|
| Solar Bus Voltage | V | Solar panel voltage |
| Solar Current | A | Current from solar panel |
| Solar Power | W | Solar power input |
| Battery Voltage | V | Cell voltage from the fuel gauge |
| Battery Level | % | State of charge from the fuel gauge |
| Solar Producing | on/off | Solar current above `charging_current_threshold`. Panel output, not net battery current: the device draws more than the charger supplies while awake, so the battery only gains during deep sleep |
| Wake Charge | mAh | Charge the device drew from the battery during the last wake |
| Charging | on/off | The charger is charging. Only asserted for the first charge cycle after the panel comes up |
| Charger Input Present | on/off | The panel is supplying the charger |
| Battery Charged | on/off | Panel present but not charging |

## Dashboard

[dashboard.yaml](../dashboard.yaml) is a ready-made dashboard with overview, audio
and power views. Create a new dashboard from scratch, open **Edit dashboard →
Raw configuration editor**, and paste the file in. Entity IDs assume the device
is named `Beehive Monitor`; replace `beehive_monitor_` if yours differs.

### Battery days remaining

The power view's "Days until flat" tile needs two helpers (Settings → Devices &
services → Helpers → Create helper):

1. **Statistics**, named `Beehive Monitor Battery Drain Rate`, on
   `sensor.beehive_monitor_battery_level`. Characteristic: *change per second*;
   sampling size 3000; max age 7 days; keep last sample on; precision 8.
2. **Template → sensor**, named `Beehive Monitor Battery Days Remaining`. Unit
   `d`, device class *duration*, state class *measurement*, device *Beehive
   Monitor*. State:

   ```jinja
   {% set rate = states('sensor.beehive_monitor_battery_drain_rate') | float %}
   {{ (states('sensor.beehive_monitor_battery_level') | float / (-rate * 86400)) | round(1) if rate < 0 else none }}
   ```

   Availability (under advanced options):

   ```jinja
   {{ has_value('sensor.beehive_monitor_battery_drain_rate') and has_value('sensor.beehive_monitor_battery_level') }}
   ```

The estimate is a straight line through the last week, which averages out the
day/night solar cycle. It reads unknown while the battery is holding or gaining
charge, and lags a week behind changes in the weather.

## Alerts

```yaml
automation:
  - alias: 'Alert on Silent Hive'
    trigger:
      - platform: state
        entity_id: sensor.beehive_monitor_hive_state
        to: 'no_colony'
    action:
      - service: notify.mobile_app
        data:
          title: 'Beehive Alert'
          message: 'No hum for days - check the colony!'

  # Queens pipe in short bouts, so alert on a single reading
  - alias: 'Alert on Queen Piping'
    trigger:
      - platform: state
        entity_id: binary_sensor.beehive_monitor_queen_piping_detected
        to: 'on'
    action:
      - service: notify.mobile_app
        data:
          title: 'Beehive Alert'
          message: 'Queen piping detected - virgin queens present, afterswarm likely'
```

## Varroa treatments

Lift the hive board and its cable out before any varroa treatment, and fit the
notch blank, as [Setting up](setup.md#at-each-varroa-treatment) describes. Refit
them when the treatment comes out. Formic acid, oxalic acid
and thymol vapours attack the humidity sensor, the microphone and the solder
joints, and trays and strips go on the top bars or between the frames where the
board and cable lie. Temperature, humidity and sound read nothing while the
board is out; weight carries on.

## Troubleshooting

### No audio data or no temperature

- Check the hive cable is plugged into the main board's hive cable
  terminal, not the load cell cable's, and that no wire has broken at the hive
  board's pads
- Check the boot log for I2C devices found at 0x44 (SHT40) and for I2S errors

### Weight barely changes under load

- A raw value near zero that moves by only tens of counts when you lean on the
  platform means the bridge is cancelling itself. Check every cell has its
  centre lead on its C pad and the same colour on the same pad at the junction
  board,
  and that the load cell cable is wired to its terminal as the
  [wiring table](building.md#wiring) shows; expect a thousand or more counts
  per kilogram when wired correctly
- Each cell must be free to flex: it sits frame down in its cup, with the pad on
  its dome. A cell sitting flat on a surface cannot bend

### Weight readings unstable

- Check nothing weighed touches anything that isn't: a sheet of paper should
  slide between every pad and its cup, and the paver must clear the main box,
  the junction box and the blocks
- Check the hive cable and solar lead have a slack loop, not a taut run, up to
  the hive
- Check the load cell terminals are tight, and the load cell cable isn't
  pulling on the junction box
- A slow daily swing of a kilogram or so is the cells' temperature drift.
  Compare days at the same time of day, such as before dawn
- Recalibrate with weights spanning the real hive weight range; extrapolating
  from a few kilograms magnifies noise
- Each reading is already the median of seven raw samples; if the log shows
  "No measurements ready!" on every sample, or "weight not published", check
  the NAU7802 on the I2C scan in the boot log

### WiFi connection issues

- Enable `fast_connect: true` to skip scanning
- Position the ESP32 antenna away from metal components
- Consider adding an external antenna

### Device never sleeps

- Check the OTA mode helper is off in Home Assistant
- Check the `on_boot` script is executing (visible in logs)

### "ESPHome is not permitted to perform Home Assistant actions"

The device tried to clear the OTA mode helper after `ota_mode_max_awake`.
Enable **Allow the device to perform Home Assistant actions** on the device's
ESPHome integration entry (see [OTA updates](setup.md#ota-updates)), then turn
the helper off.

### Battery slowly discharging

A healthy panel in direct sun gives about 115 mA at midday for each watt of its
rating, up to the charger's 475 mA limit, so about 350 mA from a 3 W panel. Tens
of milliwatts means it is shaded or
badly angled, which is by far the most common cause.

- Check Solar Bus Voltage. Near the cell voltage means the panel is not driving
  the charger; around 5 V means it is
- Reposition the panel before replacing it, and watch for shade that only falls
  across it for part of the day
- Solar Current is sampled only while awake, so what the panel does during
  deep sleep is invisible
