# ⚖️ SmartScale-ESP32 — Báscula digital de precisión con HX711

![ESP32-S3](https://img.shields.io/badge/ESP32--S3-E7352C?style=flat&logo=espressif&logoColor=white) ![Arduino C++](https://img.shields.io/badge/Arduino%20C++-00979D?style=flat&logo=arduino&logoColor=white)

Firmware de una **báscula digital** con celda de carga y ADC de 24 bits **HX711**. Está pensado como instrumento de medición: filtra la señal, se calibra y guarda la calibración en memoria no volátil, y permite consultar el peso desde el celular.

## ✨ Características
- **Filtrado digital**: media recortada (*trimmed mean*) + **EMA adaptativo** para lecturas estables.
- **Máquina de estados finitos** no bloqueante (tara, medición, calibración, reposo).
- **Calibración semiautomática** guardada en **NVS** (`Preferences`).
- **Light Sleep** para ahorrar energía.
- **OLED SSD1306** para mostrar el peso.
- **Punto de acceso WiFi + servidor web** con API REST para ver el peso en tiempo real.

## 🧩 Pines
| Señal | GPIO |
|---|---|
| HX711 DOUT / SCK | 4 / 5 |
| OLED SDA / SCL | 8 / 9 |

## 🚀 Uso
Librerías: `HX711`, `Adafruit SSD1306`, `Adafruit GFX`. Abre `BasculaDigital/BasculaDigital.ino`, cambia el nombre y la contraseña del punto de acceso (`WIFI_AP_SSID`, `WIFI_AP_PASSWORD`) y cárgalo al ESP32-S3.

---

Hecho por [Juan Esteban Artunduaga](https://github.com/JuanEstebanAG) · Bioingeniería, Universidad de Antioquia.
