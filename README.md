# netbsd-rtw8821ce

Realtek RTL8821CE Wi-Fi driver for NetBSD, ported from Linux rtw88.

Station mode, 802.11b/g on 2.4 GHz channels 1-11, WPA with `wpa_supplicant`.
The card's firmware adapts the transmit rate. No 5 GHz, 802.11n or hardware
encryption.

Tested on NetBSD 11.1 amd64 (cut E card, firmware 24.11) on a WPA2 network,
on real hardware and in a VM with the card passed through (downloads of about
24 Mbit/s there). Suspend/resume and long-term use are untested.

## Build and load

With the kernel source in `/usr/src/sys`, as root:

    make
    mkdir -p /libdata/firmware/if_rtwce
    cp rtw8821c_fw.bin /libdata/firmware/if_rtwce/
    modload ./if_rtwce.kmod

`rtw8821c_fw.bin` is in linux-firmware, under `rtw88/`.

## Connect

In `/etc/wpa_supplicant.conf`:

    network={
            ssid="your network"
            psk="your password"
    }

Then:

    ifconfig rtwce0 up
    wpa_supplicant -B -i rtwce0 -c /etc/wpa_supplicant.conf
    dhcpcd rtwce0

For faster downloads, raise NetBSD's TCP window:

    sysctl -w kern.sbmax=1048576
    sysctl -w net.inet.tcp.recvspace=262144

## License

BSD-3-Clause. Register definitions, tables, power sequences and chip setup are
from Linux rtw88 (Realtek, GPL-2.0 OR BSD-3-Clause).
