# ESP32-P4-Pico camera

Firmware for the Waveshare [ESP32-P4-Pico](https://www.waveshare.com/esp32-p4-pico.htm) with a MIPI-CSI camera. The BOOT button starts and stops recording to a microSD card. The camera decides what is recorded:

| Camera | BOOT | On the SD card |
| ------ | ---- | -------------- |
| OV5647 | takes 1920x1080 pictures one after the other, as fast as they can be exposed and saved | `rec_00001/00001.jpg`, `00002.jpg`, ... |
| IMX662 | records 1920x1080 video at 25 fps, without sound | `rec_00001.mp4` |

## Hardware

* **Waveshare ESP32-P4-Pico** with an ESP32-P4 revision **v1.x** (developed on v1.3). The project isn't configured for v3.x chips and hasn't been tested on them.
* **Camera** on the board's CSI connector, one of these; it is recognised when the board starts:
  * OV5647, for example the Raspberry Pi Camera (B)
  * Sony IMX662 with a 24 MHz crystal on the module (used here: SinoSeen SNS21852). Its driver is in `components/imx662`.
* **microSD card**, formatted as FAT32. exFAT, which most cards above 32 GB come with, isn't supported.
* Speaker on the board's speaker connector (optional): one beep when recording starts, two when it stops.

The pins are fixed by the board and already set:

| Function | GPIO |
| -------- | ---- |
| BOOT button | 35 |
| microSD (SDMMC, 4-bit) | CLK 43, CMD 44, D0-D3 39-42 |
| Camera and audio codec control (I2C) | SCL 8, SDA 7 |
| Audio codec (I2S) | MCLK 13, BCLK 12, WS 10, DOUT 9 |
| Speaker amplifier enable | 53 |

## Using it

1. Insert the card and power the board. If there is no card yet, the firmware waits for one.
2. Press BOOT to start, and press it again to stop.
3. Wait for the double beep, or for `Recording finished` / `Series finished` on the serial monitor, before removing the card.

The numbering goes on from the files that are already on the card.

**Pictures:** the series stops by itself when less than 10 MB is free. Pictures are never deleted.

**Video:**

* A recording is a single file, unless it gets longer than half of the space available for video or than about 4 GB. Then it goes on in a new file.
* When the card is full, recording goes on and the oldest `rec_*.mp4` is deleted.
* The index of a video is written when the recording is stopped. Without it, for example after a power failure, the file doesn't play.
* At 10 Mbit/s a minute takes up to about 75 MB.
* The hardware encoder needs about 36 ms for a frame while the camera is running, so 30 fps is out of reach on this chip.

## Building

Built with ESP-IDF v6.0.2. The `sdkconfig` in the repository is ready for the board:

```
idf.py -p PORT flash monitor
```

Don't run `idf.py set-target`: it replaces `sdkconfig`, including the chip revision setting.

JPEG quality and the H.264 bitrate are in `idf.py menuconfig` under `Example Configuration > Encoding Configuration`. The colour and noise settings of the cameras are in `main/tuning`.

## Troubleshooting

| Message or symptom | Reason |
| ------------------ | ------ |
| `SD card not responding ... Waiting for a card` | There is no card, or it has no contact. |
| `SD card found but it has no readable FAT filesystem` | Format the card as FAT32. |
| `requires chip revision in range ...` when flashing | The board has a different chip revision. Don't use `--force`. |
| Videos don't play and contain only zeros | The card loses data, which is typical of cards with a fake capacity. Try another card. |

## Not tested yet

* Long recordings on a reliable card
* The OV5647 since the IMX662 was added

## Origin

Based on the `sd_card` image storage example of Espressif's [esp_video](https://github.com/espressif/esp-video-components) component. Some files for other boards are left over from it and aren't used here.
