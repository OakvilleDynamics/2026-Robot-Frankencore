# Getting Started

## Setting up your Pi

For conformity with the SystemCore project, it is recommended to use a Raspberry Pi 5 with at least 4GB of RAM. The official SystemCore specifications is a Raspberry CM5 module with 4GB of RAM, with a future spec of 2GB of RAM.

Other Pi models may work, but are not officially supported, this also includes other CM5 modules, such as the CM5 8GB module. More testing if this is viable to swap CM5 modules for different RAM sizes will be done in the future, but for now, it is recommended to use the official SystemCore specifications.

It is also recommended to use a 32GB or larger SD card for the Pi, as the SystemCore image is around 8GB in size, and the extra space will be used for logging and other data.

1. Download the ***latest*** SystemCore image from the [SystemCore GitHub repository](https://github.com/wpilibsuite/SystemcoreTesting).
2. Write the image to your SD card using [Raspberry Pi Imager](https://www.raspberrypi.com/software/) or [balenaEtcher](https://www.balena.io/etcher/).
3. Insert the SD card into your Pi and power it on. The Pi will automatically expand the filesystem to use the entire SD card on first boot.
   1. It is also optional to connect the Pi to a monitor and keyboard for `dmesg` output and other debugging information. This is not required for normal operation, but can be useful for troubleshooting.
4. Connect the Pi to your network via Ethernet or connect to the Pi's Wi-Fi broadcast (SSID: `SYSTEMCORE-[RANDOM-NUMBERS]`, password: `PASSWORD`) and configure the Pi to connect to your network via the web interface at `http://172.30.0.1` or `http://robot.local`.
   1. It is recommended to change the SSID and password of the Pi's Wi-Fi broadcast to something unique to your team, as well as configure the Pi to connect to your team's Wi-Fi network.
   2. Connecting to the Pi via Ethernet will take DHCP from your router and assign an IP address to the Pi. You can find the IP address of the Pi by checking your router's DHCP client list or by using a network scanning tool like `nmap`.
5. It is recommended to change the team number of the Pi to match your team's number. This can be done via the web interface.

SSH is available on the Pi by default, and can be used to connect to the Pi for debugging and other purposes. The default username and password is `systemcore` and `systemcore`, respectively.

This Pi now serves are your "FrankenCore" controller, and will be used to control your robot with official software.

## Setting up the CAN Hat

> [!NOTE]
> This section is still under development, and may change in the future.

There are two recommended CAN hats you can use on your FrankenCore Pi. The MCP2515 CAN controller from Waveshare and the MCP2518FD CAN controller from Waveshare.
