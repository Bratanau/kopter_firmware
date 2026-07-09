# QuadFC

Прошивка квадрокоптера на ESP32. Управление по PWM или SBUS, телеметрия MAVLink по Wi-Fi / ESP-NOW.

## Сборка

Требуется [Arduino CLI](https://arduino.github.io/arduino-cli/).

```bash
make build
make upload PORT=COM3
make monitor PORT=COM3
```

Или откройте папку `quadfc/` в Arduino IDE и загрузите скетч на плату **ESP32 Dev Module**.

## Библиотеки

- FlixPeriph (драйвер IMU)
- MAVLink 2.0.25
- ESP32 core 3.3.x

## Подключение

| Компонент | ESP32 |
|-----------|-------|
| IMU (SPI) | VSPI: SCK=18, MOSI=23, MISO=19, CS=5 |
| Моторы | GPIO 16, 17, 18, 19 (настраивается) |
| RC PWM | GPIO 35, 34, 39, 36, 4, 5 |
| Батарея (ADC) | GPIO 32 |

## Первый запуск

1. Подключитесь по Serial (115200) или Wi-Fi AP `QuadFC` / пароль `quadfc123`.
2. Выполните `cr` — калибровка пультa.
3. Выполните `ca` — калибровка акселерометра.
4. Снимите пропеллеры, проверьте моторы командами `mfr`, `mfl`, `mrr`, `mrl`.
5. Арминг: газ в минимум + рыскание вправо.

## Режимы

- **STAB** — стабилизация угла
- **ACRO** — управление угловой скоростью
- **RAW** — прямой микс
- **AUTO** — внешнее управление по MAVLink

## Консоль

Команды: `help`, `p`, `arm`, `disarm`, `stab`, `rc`, `mot`, `net`, `reboot`.
