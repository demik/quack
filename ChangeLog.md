## v1.5.2
- update to ESP-IDF v5.5.6
	- fixes regression in IDFGH-17363
- running esp-idf.py erase_flash is recommended before updating

## v1.5.1
- update to ESP-IDF v5.5.5
	- needs custom patch because issue IDFGH-17363
- not released due to failed pairing tests

## v1.5.0
- update to ESP-IDF v5.5.4
	- https://github.com/espressif/esp-idf/releases/tag/v5.5.4
	- this fixes a few buffers overflows and other rare stuff in Bluedroid
- 1.5.x series is compatible with 1.3 to 1.5 PCBs (EDA subfolder)
- new bespoke ADB RX driver has been developed based on the legacy RMT driver
	- the functionality is the same as the v1.4 one but it's more SDK future proof
- release was only distributed to select sources due to too much changes

## v1.4.11
- update to ESP-IDF v5.4.2
	- https://github.com/espressif/esp-idf/releases/tag/v5.4.2
	- under the hood fixes of some rare stabilities issues

## v1.4.10
- update to ESP-IDF v5.4.0
	- https://github.com/espressif/esp-idf/releases/tag/v5.4
	- fixed stabilities where Quack would reboot on BT disconnect
- added support for Apple Mighty Mouse (Bluetooth)

## v1.4.9
- added basic support for some PDP Rock Candy Wiimotes
	- BDAs starting from the range 08:03:64
	- remote doesn't reconnect correctly, have to repair each time

## v1.4.8
- added support for MacAlly Joystick
- added support for Nintendo Wiimotes
	- D-pad movement working, click on B, half-click on A
	- selectable movement speed on the Weemote + LED feedback
	- this lay the framework to add drivers for some unsupported devices

## v1.4.7
- new feature: half click on right BT click (similar to some ADB devices)
- workarounds for v1.4.6 green led regression

## v1.4.6
- added support for ADB composite devices (Kensignton and some Joysticks)
- fixed ADB start and stop bit times (65 µs vs 70 µs, error in AN591)
- update to ESP-IDF v5.2.2
	- https://github.com/espressif/esp-idf/releases/tag/v5.2.2
	- fixed flash corruption after pairing too much devices (20+)
	- fixed ADB host mode where the ESP boot was too fast (v5.2 regression)

## v1.4.5
- update to ESP-IDF v5.1.2
	- https://github.com/espressif/esp-idf/releases/tag/v5.1.2
	- big background update, lot of cleaning and rewrites
	- as most patches are now mainstream, sdk patching is now minimal
	- removed direct ABI bluedroid call

## v1.4.4
- update to ESP-IDF v4.2.3:
	- https://github.com/espressif/esp-idf/releases/tag/v4.2.3
	- mostly bluetooth related security and bug fixes

## v1.4.3
- provides some slight acceleration and desceleration on bluetooth mouses

## v1.4.2
- added support for MicroSpeed MacTRAC 2.0
- fixed a BT led state when a device reconnect while scanning

## v1.4.1
- update to ESP-IDF v4.2.2:
	- https://github.com/espressif/esp-idf/releases/tag/v4.2.2
	- fixed controller not reporting disconnect event
- fixed BT LED state when using multiple mouses

## v1.4.0
- Initial firmare release
- 1.4.x series is compatible with 1.3 and 1.4 PCBs (EDA subfolder)
