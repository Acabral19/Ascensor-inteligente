# Ascensor 3 pisos (ESP32 + ESP-IDF 6.1 + PlatformIO)

Abre esta carpeta en VS Code (File > Open Folder) y pulsa Build, luego Upload.
Si Upload dice "Wrong boot mode": manten el boton BOOT al ver `Connecting...`.
Monitor serie: 115200.

## Conexiones
| Funcion        | GPIO |
|----------------|------|
| STEP / DIR     | 16 / 17 |
| Switch piso 1/2/3 (a GND) | 25 / 26 / 27 |
| Botones piso 1/2/3 (a GND, opcionales) | 32 / 33 / 23 |
| LCD I2C SDA / SCL | 21 / 22 (VCC 5V, dir. 0x27) |

## Ajustes en src/main.c
- RECORRIDO_MAX: recorrido real piso1 -> piso3 en pasos + 5 %.
- DIR_INVERT: true si al subir el motor baja.
- MODO_DEMO: 1 sube y baja solo; 0 solo con botones.
- LCD_ADDR: 0x3F si tu modulo no es 0x27.

## Estructura
components/stepper  - motor paso a paso (RMT)
components/lcd_i2c  - LCD HD44780 + PCF8574 (corregida para IDF 6.1)
src/main.c          - programa del ascensor
