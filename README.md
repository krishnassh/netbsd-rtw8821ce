# netbsd-rtw8821ce

Realtek RTL8821CE Wi-Fi driver for NetBSD, ported from Linux rtw88.

Station mode, 802.11a/b/g on channels 1-11, 36-48 and 149-165, WPA with
`wpa_supplicant`. The card's firmware adapts the transmit rate. No 802.11n,
hardware encryption, radio calibration or channels that need radar detection.

Tested on NetBSD 11.1 amd64 (cut E card, firmware 24.11) on WPA2 networks:
2.4 GHz on real hardware and in a VM with the card passed through, 5 GHz
(channel 36) in the VM. Suspend/resume and long-term use are untested.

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
