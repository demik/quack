# Quack X ITXPlus
This is a variant of the standard Quack as a ports board for [ITXPlus](https://github.com/max234252/ITXPlus)

![quack+itxplus](https://github.com/demik/quack/blob/master/Images/ITXPlus.jpeg)

This board is supported as part of the main project. It is part of the 1.5 revision series. The list of supported devices is the same for both ADB and Bluetooth.

## Software

The software is indentical to the standard Quack board

## Hardware

The revision 1.5 of the Quack x ITXPlus board is feature identical to the standard Quack board. However, as of 2026, it was build using only active components so there is some differences

The board is compatible with both the original SMT ITXPlus board as well as the THT one

### Differences

Most of the original design of the ports board has been kept identical, unless components that were EOL. Packages were changed as well. The mouse part is modtly identical to the Quack board.

Biggest difference is the serial transceivers which are replaced by a modern RS422 transceiver compatible with the Mac Plus logic with slew rate setup for AppleTalk speeds (26LS30 isn't active anymore).

Here is a table laying out what's different and what's not

| What | Original board | Quack board |
|---|---|---|
| Keyboard | PS/2 | PS/2 |
| Mouse | PS/2 | ADB or BT |
| RS422 receiver | 26LS32 | 26LS32 |
| RS422 drivers | MC3488 + 26LS32 | ISL32179 |
| RS422 LEDs | No | TX Only |
| -5V needed | Yes | No |
| +12V needed | Yes | No |

More details below

### Keyboard

This board is using Tashtari's [PS/2 to Plus keyboard adapter](https://github.com/lampmerchant/ps2-to-plus-keyboard)

### LEDs

PCB LEDs contains two ports group. If you rather like a board that doesn't blink, you can disable both groups by setting the DIP switch "Blink" to the off position

**Quack LEDs**

4 LEDs near the ADB port are identical to the original Quack board. Documentation for this group is avaiable in the [Wiki](https://github.com/demik/quack/wiki/Troubleshooting)

**RS422 LEDs**

2 LEDs near the serial ports. One for each port

They are following the TX line state. Please note that for some serial transmissions (for example null modem with ZTerm), idle is high so the LEDs status is reversed.

They were added to monitor LocalTalk traffic foremost.
