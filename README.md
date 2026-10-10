# Rover

A Bluetooth-controlled robot car for kids. Drive it with a game controller or a TV remote. It slows down near walls, shows what it can see as a colour, and stops itself if the controller goes quiet.

![Rover](IMG_7991.jpeg)

![Rover in action](IMG_7993_exported_stabilized_1787943711334.gif)

---

## Hardware

- Raspberry Pi Pico 2 W
- Two DC motors (left: GP8/GP9 · right: GP10/GP11)
- VL53L0X distance sensor — Grove 1 (GP2/GP3)
- SSD1306 128×64 OLED screen — Grove 2 (GP0/GP1)
- Two NeoPixel LEDs — GP18
- Buzzer — GP22
- Two buttons — GP20 (connect) · GP21 (motor test)
- CYTRON ROBO PICO

## Controllers

Any BLE HID device works. Tested with:
- EvoFox One S gamepad
- Amazon Fire TV remote

## Quick start

1. Arduino IDE → **Board**: Raspberry Pi Pico 2 W · **IP/Bluetooth Stack**: Bluetooth
2. Upload `rover_kids.ino` (hold BOOTSEL while plugging in if needed)
3. Switch rover on → switch controller on → drive

Tune driving feel by changing the constants at the top of the sketch (`TOP_SPEED`, `SMOOTH_START`, `START_SLOWING_MM`, etc.).

## Full guide

See **[ROVER_KIDS.md](ROVER_KIDS.md)** for:
- How the code works, part by part
- What every button does
- How to add remote buttons
- Where to put your own ideas (`myOwnIdea()`)
- Safety features explained
- Troubleshooting

## License

[GNU General Public License v3.0](LICENSE) — you are free to use, modify and
distribute this code, provided any derivatives carry the same license.
