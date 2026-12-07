# ESP32-ArtNet-to-DMX + RDM

This is a simple ArtNet to DMX converter based on an ESP32 and two MAX485 modules.

Based on the [DMX_write](https://github.com/someweisguy/esp_dmx) sketch by Mitch Weisbord (https://github.com/someweisguy/esp_dmx)

and on [ArtNetWifiNeoPixel](https://github.com/rstephan/ArtnetWifi) sketch by rstephan (https://github.com/rstephan/ArtnetWifi)

Original: 2023 - Emanuele Signoretta (https://github.com/signorettae/ESP32-ArtNet-to-DMX)

This is a brief introduction to the project published on [ElettronicaIN #276](https://futuranet.it/prodotto/n-276-dicembre-2023-gennaio-2024/).

and on [elektormagazine](https://www.elektormagazine.de/articles/esp32-basierter-artnet-zu-dmx-konverter-aktualisieren-sie-ihr-alteres-dmx-gerat)

Per la versione README in italiano clicca [qui](README-ITA.md).



# Hardware

- [ESP32 board](https://store.open-electronics.org/ESPWROOM32_ESP32_ESP-32S_DevelopmentBoard)

- 2 MAX 485 modules

- 2 DMX XLR connectors (female, panel mount)

- DC-DC voltage regulator (5V - 3A)

- USB cable

- DC plug, panel mount

- Platisc box for electronics

### Wiring table for MAX485 and XLR connector

| MAX 485 PIN | DMX Common Name | XLR connector pin |
|:-----------:|:---------------:|:-----------------:|
| GND         | GND/Shield      | 1                 |
| A           | Data +          | 3                 |
| B           | Data -          | 2                 |

### 

### Wiring tables for MAX485 and ESP32

###### Universe A

| ESP32 pin | MAX 485 pin |
|:---------:|:-----------:|
| 5V        | VCC         |
| GND       | GND         |
| 4         | DE          |
| 17        | DI          |
| 16        | RE          |

###### Universe B

| ESP32 pin | MAX 485 pin |
|:---------:|:-----------:|
| 5V        | VCC         |
| GND       | GND         |
| 21        | DE          |
| 19        | DI          |
| 22        | RE          |

## Wiring diagram

![Image deactivate](Media/wiring.png)

----

# Software

## Configuration
WIFI MODE SELECTION:

  On EVERY first boot (or after reset), the device starts a 
  password-free Captive Portal AP named "ESP-ArtNet-XXYYZZ". 
  Connect to it and you will be redirected (or navigate to 
  http://192.168.4.1) to choose: 

    • WIFI_MODE_STA  – Connect to an existing WiFi network. 
                       Pick the network from the list (or type
                       its name) and enter the password. An empty
                       device password keeps the saved one. 

    • WIFI_MODE_AP   – ESP32 acts as its own Access Point. 
                       No external router needed. 
                       ArtNet controllers connect directly. 
                       Fixed IP: 192.168.4.1 

  The choice is stored in NVS (Preferences). To change it later, 
  hold the BOOT button for > 3 s while the device is running,
  or send "reset-wifi\n" via Serial. The device will reboot into 
  the Captive Portal again. 

DEVICE PASSWORD (min. 8 characters, set in the portal):

    • protects OTA updates (ArduinoOTA). Without a password OTA is switched off,
      e.g. after updating from an older version: open the portal (BOOT > 3 s) or
      send "set-password <password>" via Serial, then reboot.
    • is the WiFi password of the access point in WIFI_MODE_AP.

  If the WiFi connection fails later (router off, power cut), the settings are kept
  and the device tries again every 30 s. The portal opens by itself only if the
  network was never reached after the setup (e.g. wrong WiFi password).

STATUS PAGE:

  In normal operation http://ESP-ArtNet-XXYYZZ.local (or the IP from the router,
  http://192.168.4.1 in WIFI_MODE_AP) shows a read-only status page: ArtNet frames
  per second for output A and B, network, last ArtNet frame, uptime and the RDM
  devices with UID, DMX address and state. The same data as JSON: /status.json.

RDM DISCOVERY:

  The search for RDM devices runs at start and then every 15 s, but only while
  no ArtNet frame came for 10 s: during the search the DMX line is busy and the
  lights would flicker in a running show. Send "rdm-discover" via Serial to
  search at once, "rdm-list" shows the devices found.


-------

Feel free to edit the sketch, to improve the functionalities and to send pull requests.
Readme template taken from [here](https://github.com/bremme/arduino-project/blob/master/README.md)
