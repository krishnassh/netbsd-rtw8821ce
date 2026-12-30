# netbsd-rtw8821ce

Realtek RTL8821CE driver for NetBSD, ported from Linux rtw88.

**Early stage: it does not provide Wi-Fi yet.** It attaches to the card,
powers it on and prints the MAC address. It builds and loads on NetBSD 11.1
amd64, but has not been run on real hardware.

## Build and load

With the kernel source in `/usr/src/sys`, as root:

    make
    modload ./if_rtwce.kmod
    dmesg | grep rtwce

## To do

- [ ] verify on hardware
- [ ] firmware loading
- [ ] TX/RX rings and interrupts
- [ ] PHY/RF setup
- [ ] net80211 (802.11a/g)

## License

BSD-3-Clause. Register definitions and power sequences are from Linux rtw88
(Realtek, GPL-2.0 OR BSD-3-Clause).
