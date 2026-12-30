# netbsd-rtw8821ce

Realtek RTL8821CE driver for NetBSD, ported from Linux rtw88.

**Early stage: you cannot connect to Wi-Fi with it yet.** When loaded, it
prints the MAC address, loads the firmware and lists the nearby networks it can
hear. It does not transmit. Tested on NetBSD 11.1 amd64 with a cut E card and
firmware 24.11, on 2.4 GHz. 5 GHz is untested.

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
- [x] firmware loading
- [x] receive on 2.4 GHz
- [ ] receive on 5 GHz (untested)
- [ ] interrupts
- [ ] transmit
- [ ] TX power and RF calibration
- [ ] net80211: join networks, WPA2 (802.11a/g)

## License

BSD-3-Clause. Register definitions, tables, power sequences and chip setup are from Linux rtw88
(Realtek, GPL-2.0 OR BSD-3-Clause).
