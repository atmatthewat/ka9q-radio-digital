# dstard

*dstard* decodes D-STAR voice (DV) from I/Q channels that *radiod* sends. It works as [p25d](p25d.md), [dmrd](dmrd.md) and [nxdnd](nxdnd.md) do: it logs every call with its callsigns, and sends the speech as RTP streams that *monitor* plays and *pcmrecord* records. *radiod* is not changed. The options are in the manual page, [dstard.8](dstard.8).

## radiod configuration

| | |
|---|---|
| **mode** | iq |
| **samprate** | 19200 |
| **low**, **high** | -6250, +6250 |
| **encoding** | f32le |
| **agc** | no, with a fixed **gain** (60 does; *dstard* finds the level itself) |

on a multicast group of its own: [dstar.conf](../config/examples/fragments/dstar.conf). A channel at any other sample rate is reported once and not decoded. D-STAR is conventional, so every frequency to be decoded needs a channel.

**Or let *dstard* ask for its channels.** With a [global] section that names a *radiod*, a file given with **-f** says which channels to ask it for, and *radiod*'s configuration needs nothing for D-STAR but **data =** and **ttl =** in its own [global] section:

```
[global]
radio = airspy.local
data = dstar-iq.local

[Repeaters]
freq = "145m6700 446m5750"
```

**radio** is *radiod*'s status group, the **status =** of its [global] section, and **data** the group the channels go to, which *dstard* then listens to without its being on the command line. Every frequency listed is asked for unless the section has **request**: a list of some of them, or **no**. The file's other keys (**samprate**, **low**, **high**, **encoding**, **gain**), and what happens when *radiod* already has a channel or restarts, are as for *p25d*: see **Or let *p25d* ask for its channels** in [p25d.md](p25d.md).

## The signal

GMSK (BT 0.5) at 4800 bit/s, ±1200 Hz. A transmission is a preamble (1010...), a header sync, the radio header (660 bits: 41 octets with a CRC, a rate 1/2 convolutional code, interleaving and scrambling), then voice frames of 96 bits every 20 ms until an end pattern. A frame is 72 bits of AMBE and 24 of slow data; every 21st frame's slow data is a frame sync, and the frames between two are a superframe (0.42 s). A rise in frequency is a 1. A signal the other way up (its spectrum inverted, a fault in the tuning, not the transmitter) is not decoded, so that the fault shows and is fixed where it is.

*dstard* finds a transmission by its header, which passes its CRC and its code's own check (a header sync one bit wrong will do, as will none of the preamble: some radios send little or none), or, joining one late, by two frame syncs a superframe apart. It holds on by counting bits from each frame sync, and lets go at the end pattern, after three frame syncs missed, or when, after three frames in a row that look like noise, the next frame sync isn't there. A frame looks like noise when the AMBE's second Golay word needs three corrections or more, which noise nearly always does (every 23 bits are within three of a codeword) and a signal of any use nearly never. Such frames are not taken as voice, and the next frame sync is looked for up to 12 bits either side of its place: a transmitter can slip (an IC-705 was seen to drop 5 bits in the middle of a transmission, after which every frame counted from the last sync is off), and the sync found off its place sets the count again, the frames before it lost but the call kept. So a transmission that stops without its end, to noise or to a repeater's unmodulated carrier, is usually over within half a second, now and then up to about two thirds of a second: three noisy frames to notice (more, if a noise frame happens to need fewer corrections), then the hunt to the sync's next place. A frame that looks like noise, or whose first Golay word is known wrong, is never taken as speech: the vocoder conceals it as a lost frame (repeating the last, or silent). A call's voice ends at its last good frame. A header is looked for while locked too, so a transmission straight after one whose end was lost starts with its own header.

## Calls

A call starts at a header, with the callsigns it carries: the source (**src**, MY, and its four-character suffix, **suffix**, left out when blank), the destination (**dst**, UR: `CQCQCQ` for everyone, or a callsign, or a command such as `       E`, the echo test, logged as `E`), and the repeaters (**rpt1**, **rpt2**: `DIRECT` both, on simplex). A call joined late starts at its first frame with `src=? dst=?`; the slow data carries the header again, which fills them in within a superframe or two (a copy whose source is blank is ignored: it names no station). A call that had its own header keeps its, as a repeater may send other RPT1 and RPT2 in the slow data's copy.

The slow data also carries a text message of 20 characters, in four blocks, and positions, as lines of characters in blocks of up to five: D-PRS (an APRS packet behind `$$CRCxxxx,`, its CRC over the packet and the CR that ends it) or NMEA (`$GPRMC`, `$GPGGA`, any talker, with their checksums), as the radio's GPS mode selects. Each must pass its check. A message is taken only when its four blocks came within two superframes and none changed meanwhile, which keeps out most mixtures of an old and a new message, though not every one (a block that changes back, say). The GPS's are taken only with a fix: RMC's status A, GGA's fix quality 1 to 8, coordinates all digits with their minutes under 60 and the hemispheres their own. Each call's slow data starts afresh. A message or position is put in the call when a header in the slow data after it names the call's source, or when the call ends; one that a header naming another source follows (a missed end and header) is dropped, being either station's. One sent by a station whose header and the last call's end were both missed, and that ends before its slow data repeats its header, goes to the last call: nothing says it is another's, and dropping all that isn't confirmed would lose a short transmission's own. So a station's message and position come in the CALL_UPDATE after its next slow-data header, or at its CALL_END. A position is news when it differs, at the five decimals logged, from the one last logged. A D-PRS packet names its sender (`N0CALL-9>...`): a position whose sender is not the call's source (the callsign before any SSID against the header's MY) is not the call's, and is dropped. NMEA names nobody, and its positions go by the headers alone. In NMEA mode Icom radios also send a line of their own, the callsign in 8 characters, a comma, and the radio's GPS message in 20 (`N0CALL  ,hello               `). It has no checksum, so it is taken only when it is exactly that, and only when its callsign is the call's source, known; it is logged as **gpsmsg**. A D-PRS position is taken likewise only when the call's source is known (from a header) and is its sender. A report naming another station does not displace the caller's while that waits for the next header.

A call ends at the end pattern, when the frame lock is lost, at a new header, when the slow data's header has another source (another station: its header and the last call's end both missed; the new call is logged from that header, and the voice heard before it belongs to the last call), or when the channel is retuned or closed. A call's length, and how much of it was voice, count its frames that are taken as speech (not noise, and no word known wrong).

## The log

One line per event on standard output, with the time of the signal and the channel's SSRC and frequency:

```
Wed 30 Dec 2026 02:41:20.083771 UTC ssrc 446575 446.575000 MHz CALL_START src="N0CALL" suffix="TEST" dst="CQCQCQ" rpt1="DIRECT" rpt2="DIRECT"
Wed 30 Dec 2026 02:41:20.903771 UTC ssrc 446575 446.575000 MHz CALL_UPDATE src="N0CALL" suffix="TEST" dst="CQCQCQ" rpt1="DIRECT" rpt2="DIRECT" msg="Hello from N0CALL" lat=-45.00000 lon=-78.00000
Wed 30 Dec 2026 02:41:28.243771 UTC ssrc 446575 446.575000 MHz CALL_END src="N0CALL" suffix="TEST" dst="CQCQCQ" rpt1="DIRECT" rpt2="DIRECT" msg="Hello from N0CALL" lat=-45.00000 lon=-78.00000 end after 8.2 s, 8.1 s of voice
```

**CALL_START** is logged at a call's header or first frame with what is known then, **CALL_UPDATE** when the callsigns, the message or the position are first learned or change, and **CALL_END** with the reason (**end**: the end pattern; **lost**; **new header**; **new source**; **retuned**; **closed**), how long the call lasted and how much of it was voice. The callsigns and the suffix are quoted, as they may hold blanks (a repeater's module: `"W1ABC  B"`) or a `/`; one not known yet is `?`. The suffix is left out when blank, **rpt1** and **rpt2** when both are, **flags** (the header's three flag octets, in hex: the first's 0x80 data, 0x40 through a repeater, 0x20 interrupted, 0x10 control, 0x08 urgent, and its low three bits the repeater's control code) when all are zero, **msg** when no message has come, **gpsmsg** when no GPS message has, and **lat** and **lon** (degrees, north and east positive) when no position has. Text from the air is logged as sent with its padding dropped, anything but printable ASCII as `?` and a quote as `'`.

With **-v** each channel's status is logged every 10 seconds (**-u**): its headers and frames, the frames that looked like noise or had a word known wrong (**erased**), the frame syncs seen and missed, the runs of noisy frames after which the next sync was hunted for (**hunts**), the syncs found off their place by the wider search, after a hunt or when none was within the two bits either way that follow the timing's drift, the count moved (**slips**), and the losses to noise (**faded**). With **-vv** also each gain and loss of frame sync.

## Voice

Speech needs a vocoder that has D-STAR's AMBE (2400 bit/s, 3600 with its FEC; not the AMBE+2 of DMR, NXDN, YSF and P25 Phase 2): the back end chosen with **make VOCODER=** when *dstard* is built, mbelib by default when it is found (see *p25d.md*, **The vocoder**). Each frame's two Golay (24,12) words are decoded and the second's mask removed, and the 48 bits go to the vocoder, which repeats a frame with too many errors, mutes after three repeats, and mutes D-STAR's silence frame (which radios send when there is nothing to say) and the others like it. A channel's speech goes out on one stream with the channel's SSRC, its description the call's source (`D-STAR N0CALL`). D-STAR has no encryption.

## Not done, and not tested

- Data: DV fast data and the slow data's other uses (code squelch, and whatever a radio sends in blocks of a type not listed above) are not decoded, nor DD, the 128 kbit/s data mode of 1.2 GHz.
- Tested on the air with a DM32UV handheld and an IC-705: headers with a suffix and other destinations, the text message, positions as D-PRS (both radios, their sender the caller) and as NMEA GGA with the GPS message (the IC-705), two transmissions back to back, and the IC-705's slip of 5 bits; every frame clean but the slip's. And on generated signals: noise, carrier offset, symbol clock error, no preamble, inversion (not decoded), joining late, no end pattern, back to back, slips of 1 to 12 bits either way, and the slow data's header, message and positions. Not tested: a repeater, and radios that send RMC.

## Credits

The air interface is the JARL's D-STAR specification. The AMBE frame's interleaving follows OP25's table (boatbod/op25, GPL-3), and the second word's mask and the parameters' layout are AMBE's as mbelib (ISC) and OP25 decode them; mbelib does the speech. D-PRS is APRS (APRS Protocol Reference 1.0.1) behind D-STAR's CRC, its position forms written from that spec. The receiver's chain is *dmrd*'s and *nxdnd*'s, for D-STAR's GMSK, and the daemon's scaffolding and the voice output's timing are *nxdnd*'s (Matthew Kaufman, KA6SQG); the framer, header decoding, slow data and positions were written for *dstard*, after the author's own earlier C++ D-STAR receiver in the digital branch of ka9q-radio (`contrib/digital-voice/dstar_rx.cpp` and `dstar_gps.h`, GPL-3.0-or-later).
