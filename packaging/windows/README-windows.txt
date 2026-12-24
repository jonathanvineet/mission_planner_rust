Mission Planner RS for Windows
==============================

Run missionplanner-rs.exe. Settings are stored in %APPDATA%\jonathanvineet\MissionPlannerRS.

USB serial drivers
------------------
* ArduPilot flight controllers (ChibiOS firmware: Cube, Pixhawk 6, Matek, Holybro, ...) present a
  standard USB CDC serial port. Windows 10 and 11 load the built-in usbser.sys driver, so no
  install is needed. The port shows up as "USB Serial Device (COMx)".
* Older boards on Windows 7/8, or boards still in their bootloader, may need the ArduPilot
  "ChibiOS / Pixhawk" driver package from https://firmware.ardupilot.org/Tools/MissionPlanner/
  (or the board vendor's driver).
* SiK telemetry radios and FTDI cables use FTDI (VID 0403), Silicon Labs CP210x (VID 10C4) or
  WCH CH340 (VID 1A86) USB-UART chips. Windows Update usually installs them. Otherwise get the
  VCP driver from ftdichip.com, silabs.com or wch-ic.com.
* u-blox GPS modules plugged in directly use the u-blox CDC driver (Windows Update).

If a COM port does not appear: check Device Manager > Ports (COM & LPT) and try another USB
cable (many are charge-only).

The 'say' feature (speech announcements) uses the built-in Windows System.Speech voices.
