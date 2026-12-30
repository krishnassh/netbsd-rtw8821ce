# netbsd-rtw8821ce

Realtek RTL8821CE Wi-Fi driver for NetBSD, ported from Linux rtw88.

Station mode, 802.11a/b/g on channels 1-11, 36-48 and 149-165, WPA with
`wpa_supplicant`. The card's firmware adapts the transmit rate, receiver gain
follows interference, and the card is restarted if transmission stalls. No
802.11n, hardware encryption, radio calibration or channels that need radar
detection.

Tested on NetBSD 11.1 amd64 (cut E card, firmware 24.11) on WPA2 networks, on
2.4 and 5 GHz, on real hardware and in a VM with the card passed through.
Suspend/resume and long-term use are untested.

## Build and load

With the kernel source in `/usr/src/sys`, as root in this directory (the
firmware download needs another network connection, or copy the file over):

    make
    mkdir -p /libdata/firmware/if_rtwce
    ftp -o /libdata/firmware/if_rtwce/rtw8821c_fw.bin \
        https://gitlab.com/kernel-firmware/linux-firmware/-/raw/main/rtw88/rtw8821c_fw.bin
    modload ./if_rtwce.kmod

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
