RONE Workbench - Windows x64 software preview

Run RONE-Workbench.exe. It opens a server console and the local workbench in your
browser at http://127.0.0.1:8765. Python is bundled; no Python installation is needed.
First use defaults to simulation and a 1 Mbit/s CAN configuration. Configuration
is saved in %USERPROFILE%\.rone.

Optional command-line arguments:
  RONE-Workbench.exe --config C:\path\robot.json --port 8766
  RONE-Workbench.exe --no-browser

Keep the console open while the browser is controlling modules. To exit, press
Stop in the browser, then press Ctrl+C in the console; this shuts down the server
and disconnects CAN. Closing the console also exits the process. Closing only
the browser does not exit the server. The application listens only on loopback.
If the port is occupied, close the other copy or choose a different --port.
Startup and server errors are shown in the console.

Includes the native C core, web assets, python-can, serial and gs_usb Python
integrations. Real CAN hardware still requires the adapter manufacturer's
Windows driver/runtime. For Waveshare, select its ControlCANFD.dll in Settings.
gs_usb requires a compatible libusb installation; vendor-specific python-can
interfaces require their vendor libraries. Those drivers are not bundled.

Motor electrical values and encoder specifications must be verified before
hardware calibration. Software simulation does not establish hardware ratings,
device-side watchdog behavior or valid power-cycle steering references.

See LICENSE and THIRD_PARTY_NOTICES.md. Python packages retain their individual
licenses; their metadata is included in the executable. Source and documentation:
https://github.com/r1systems/rone-swerve-module
