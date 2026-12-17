# Termometr WiFi

ESP32 waterproof DS18B20 thermometer with 0.96" SH1106 OLED and softAP web chart.

## Hardware

- ESP32 (tested: ESP32-D0WD-V3)
- DS18B20 on GPIO4 (OneWire)
- SH1106 OLED 128×64 I2C: SDA=GPIO21, SCL=GPIO22
- Brightness: short **GPIO27→GND** (primary) or BOOT **GPIO0**

## Features

- SoftAP `Termometr` (open) at http://192.168.4.1/
- Live temp + 15 s history chart (ESP ring + browser localStorage)
- OLED bouncing temp readout, anti-burn blank/invert
- 11-step ~10% contrast (SH1106 VCOMH0 + precharge/VCOM)

## Build / upload (PlatformIO)

```bash
pio run -t upload --upload-port COM11
```

Serial: 115200. Send `b` to cycle brightness without the button.
