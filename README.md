# netbsd-rtw8821ce

Realtek RTL8821CE driver for NetBSD, ported from Linux rtw88.

**Early stage: it does not provide Wi-Fi yet.** It attaches to the card,
prints the MAC address and loads the firmware. On NetBSD 11.1 amd64 with a cut E
card, attach and MAC address are tested; firmware loading is not tested yet.

## Build and load

With the kernel source in `/usr/src/sys`, as root:

    make
    mkdir -p /libdata/firmware/if_rtwce
    cp rtw8821c_fw.bin /libdata/firmware/if_rtwce/
    modload ./if_rtwce.kmod
    dmesg | grep rtwce

`rtw8821c_fw.bin` is in linux-firmware, under `rtw88/`.

## To do

- [x] verify on hardware
- [ ] firmware loading (written, untested)
- [ ] TX/RX rings and interrupts
- [ ] PHY/RF setup
- [ ] net80211 (802.11a/g)

## License

BSD-3-Clause. Register definitions, power sequences and chip setup are from Linux rtw88
(Realtek, GPL-2.0 OR BSD-3-Clause).
