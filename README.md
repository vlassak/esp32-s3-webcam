# ESP32-S3 Webcam

Firmware that turns a Goouuu ESP32-S3-CAM v1.5 into a plug-and-play USB webcam (UVC, MJPEG).

- OTG USB-C port: the webcam (power + video over one cable)
- TTL USB-C port: flashing and log output (115200 baud)

## Flash it
Open the GitHub Pages site of this repository in Chrome or Edge and click Install.

## Settings
In `main/main.c`: `FLIP_VERTICAL`, `MIRROR`, `XCLK_MHZ`, JPEG quality.
Resolution: `sdkconfig.defaults` (640x480) and `sdkconfig.720p` (1280x720).

Built on Espressif's esp32-camera and usb_device_uvc components.
