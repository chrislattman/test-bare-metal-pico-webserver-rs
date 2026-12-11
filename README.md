# Raspberry Pi Pico 2 W web server with embassy-net

This is essentially a bare metal version of https://github.com/chrislattman/webserver/blob/master/server.rs

The HTTP server is [picoserve](https://github.com/sammhicks/picoserve), a no_std web framework for embassy.

It serves a firmware update page. Uploading the firmware's ELF file (any file name or extension; Rust builds have no
`.elf` extension) writes it to the inactive flash partition and reboots into it. If the new firmware doesn't come up,
the RP2350 bootrom rolls back to the previous firmware.

Instructions:

- Follow the instructions at https://github.com/chrislattman/test-bare-metal-pico to install `picotool` if you haven't already
- You need to set the `WIFI_SSID` and `WIFI_PASSWORD` environment variables for this example to work

To build application and run on board:

- Unplug USB cable from board
- Hold down BOOTSEL button while plugging in USB cable
- Run `cargo run --release`

Note: this example does NOT work for the Raspberry Pi Pico 2, as that board doesn't have a CYW43439 Wi-Fi/Bluetooth chip.

The web page is at `http://<board IP>:8080/`.

## Firmware updates

### One-time setup (partition table)

With the board in BOOTSEL mode, using picotool 2.x:

```
picotool partition create pt.json pt.uf2   # pt.json: two 2036K partitions, A (0) and B (1), linked as an A/B pair
picotool erase -a                          # optional: start from clean flash
picotool load pt.uf2
picotool reboot -u                         # back into BOOTSEL so the bootrom loads the new table
cargo run --release                        # picotool puts the firmware into partition A
```

After this, upload `target/thumbv8m.main-none-eabihf/release/test-bare-metal-pico-rs-webserver` from the web page,
or with `curl` (same as submitting the form):

```
curl -F file=@target/thumbv8m.main-none-eabihf/release/test-bare-metal-pico-rs-webserver http://<board IP>:8080/upload
curl http://<board IP>:8080/status.json    # after the reboot: check last_update
```

`cargo run --release` also still works, because picotool writes into the partition the bootrom picks.

### How it works

- `src/main.rs`: Wi-Fi and the picoserve routes: `/` (the form), `/status.json`, `POST /upload` (multipart parsing
  while streaming the body), and `html/404.html` for anything else.
  `src/ota.rs`: partitions, flash writes, ELF parsing, and the trial/confirm flow.
- The upload is streamed into the other partition. Only the ELF's `PT_LOAD` segments that land in flash are written.
  The partition's first sector is erased when the upload starts and written last, so an interrupted upload never
  leaves a bootable image.
- Before rebooting, the firmware asks the bootrom (`pick_ab_partition`) whether it would boot the new image, so an
  invalid image is rejected without a reboot. embassy-rp's wrapper for that function is missing its 4th argument, so
  `ota.rs` looks it up with `rom_data::rom_table_lookup` instead.
- The board then does a "flash update" reboot, the same reboot `picotool load -x` uses.

### Rollback

`IMAGE_DEF` in `src/main.rs` marks the image "try before you buy" (TBYB), in place of the one embassy-rp would add
(the `imagedef-none` feature). After the update reboot, the new image runs once on trial:

- A task (`ota::boot_guard`) runs an 8 s watchdog and feeds it for at most 120 s (`TRIAL_DEADLINE` in `src/ota.rs`).
- The Wi-Fi join is retried until it succeeds. Right after the update reboot the access point may still refuse the
  first attempts.
- Once Wi-Fi is up, `Ota::confirm()` calls the bootrom's `explicit_buy` to make the image permanent, and the watchdog
  is stopped.
- If that never happens, the watchdog resets the chip, and the bootrom boots the previous image instead.
- Watchdog scratch registers 0 and 1 record which partition the update went to. `last_update` in
  `http://<board IP>:8080/status.json` shows `applied` or `rolled back`.

A firmware without the rollback code (or without TBYB) can still be uploaded, but it can't be rolled back.
