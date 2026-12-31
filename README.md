> **Fork of [hjmcnew/esphome-hs2xx3a-custom-component](https://github.com/hjmcnew/esphome-hs2xx3a-custom-component)** (archived 2025-12-30), updated to build and run on current ESPHome (tested with 2026.12.3, ESP32, ESP-IDF framework) with a DFRobot SEN0395 (firmware `JYSJ_02.08.07.010706`). Changes, all in `packages/leapmmw_sensor.yml`:
>
> - **Component registration:** ESPHome 2026.3 removed `App.register_component()`. The reader is now registered through `custom_component:` with an id, as the [custom component shim's README](https://github.com/robertklep/esphome-custom-component) describes.
> - **The reader's `loop()` is called from a 10 ms `interval`.** ESPHome only calls `loop()` on components registered with their own type, and `custom_component` registers the reader as a plain `Component`, so without this nothing is ever read from the sensor.
> - **Per-target distance and SNR publish by default** (`show_target_stats` is `ALWAYS_ON`).
> - **`target_output_period` substitution** (default `"2"`, as before): seconds between target reports, sent as `setUartOutput 2 1 1 <period>`. The leapMMW manual allows 0.025-1500 s.
> - **One tracked target** (`tracked_target_distance`, `tracked_target_SNR`), updated in the parser once per complete report: it starts on the nearest target, then follows the target nearest to where it was if it moved no more than `track_gate_m` (default `"0.6"` m per report); after `track_hold` reports (default `"5"`) with nothing in range of it, it restarts on the nearest. Also: `target_publish_interval` (default `0.5s`), `target_median_window` (median of the last N reports, default `"1"` = off; reset when a new track starts), `target_min_snr` (ignore weaker targets, default `"0"`; the manual defines SNR as signal amplitude / threshold) and `target_timeout_ms` (no report for this long = unknown, default `"5000"`; the sensor sends nothing when there are no targets).
> - **One-time `sensorCfgStart 1` at first boot** (remembered in flash), so the sensor starts by itself after power-up. Some units reset themselves periodically (`main.c line:232` / `reset system`) and otherwise come back stopped.
>
> To use this fork, point the package `url` below at `https://github.com/davidchatting-bot/esphome-hs2xx3a-custom-component` (`ref: release`).

## This repo houses development of a custom component to support the LeapMMW HS2xx3A series of mmWave sensors, also branded as the DFRobot sen0395.

### Installation:
 * Download the [leapmmw_sensor.h](https://raw.githubusercontent.com/hjmcnew/esphome-hs2xx3a-custom-component/release/leapmmw_sensor.h) file into your esphome configuration directory
 * Include the following in the YAML configuration for your ESP board:
   ```
   substitutions:
     device_name: leapmmw
 
     # This will vary based on your board
     uart_tx_pin: TX
     
     # This will vary based on your board
     uart_rx_pin: RX
     
     # This will vary based on your board
     gpio_pin: D0
     
     # (Optional) Path to the leapmmw_sensor.h file relative to your esphome configuration directory.
     # header_file: leapmmw_sensor.h
   
   packages:
     remote_package:
       url: https://github.com/hjmcnew/esphome-hs2xx3a-custom-component
       ref: release
       files: [packages/uart.yml, packages/leapmmw_sensor.yml]
       # For additional debugging replace the above line with:
       # files: [packages/uart_debug.yml, packages/leapmmw_sensor.yml]
   ```
