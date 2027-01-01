# ysfd

*ysfd* decodes Yaesu System Fusion (YSF, C4FM) from I/Q channels that *radiod* sends. It works as [p25d](p25d.md), [dmrd](dmrd.md) and [nxdnd](nxdnd.md) do: it logs every call with its callsigns, and sends the speech of DN and VW calls as RTP streams that *monitor* plays and *pcmrecord* records. *radiod* is not changed. The options are in the manual page, [ysfd.8](ysfd.8).

## radiod configuration

| | |
|---|---|
| **mode** | iq |
| **samprate** | 19200 |
| **low**, **high** | -6250, +6250 |
| **encoding** | f32le |
| **agc** | no, with a fixed **gain** (60 does; *ysfd* finds the level itself) |

on a multicast group of its own: [ysf.conf](../config/examples/fragments/ysf.conf). A channel at any other sample rate is reported once and not decoded. YSF is conventional, so every frequency to be decoded needs a channel.

**Or let *ysfd* ask for its channels.** With a [global] section that names a *radiod*, a file given with **-f** says which channels to ask it for, and *radiod*'s configuration needs nothing for YSF but **data =** and **ttl =** in its own [global] section:

```
[global]
radio = airspy.local
data = ysf-iq.local

[Repeaters]
freq = "145m3750 446m9000"
```

**radio** is *radiod*'s status group, the **status =** of its [global] section, and **data** the group the channels go to, which *ysfd* then listens to without its being on the command line. Every frequency listed is asked for unless the section has **request**: a list of some of them, or **no**. The file's other keys (**samprate**, **low**, **high**, **encoding**, **gain**), and what happens when *radiod* already has a channel or restarts, are as for *p25d*: see **Or let *p25d* ask for its channels** in [p25d.md](p25d.md).

## Calls

A transmission is a header, the frames that carry the voice or data, and a terminator. The header and terminator carry four callsigns: the destination (`**********` for everyone), the source, and the downlink and uplink of a repeater or gateway. In DN (V/D mode 2) the frames repeat them, and in a superframe's sixth frame the radio's own five-character ID, so a call whose header was missed gets its callsigns within 0.7 s. A radio with a position (from GPS, or set by hand) sends eight frames a superframe instead of seven, and the position in the seventh and eighth, as an APRS Mic-E position, ending with a sum of the message that must match. A Yaesu FTX-1 sends the longitude's degrees and minutes in a form of its own (degrees always as if over 100, wrapped to 8 bits; minutes under 10 without Mic-E's offset), which is read too; a position sent as the spec says is read as before. What a superframe says (its DG-ID too) is the call's when the superframe ends (so up to 0.8 s after it is sent), and only if the superframe has the call's source or radio ID, or the call knows neither and it has one: a station whose header and the last call's terminator were both missed never gets the last station's radio or position, nor the last station its destination, and a position sent without a callsign or radio ID is no one's. For the same reason a terminator's callsigns are not taken by a call that has a radio ID but no source yet. VW (voice full rate) frames carry none, so there the header is the only source of them; VW's first frame after the header (frame 0 of a superframe of two) carries data in its first three blocks and voice only in its last two: the spec (section 4.4, Figures 4-20 and 4-21) gives that frame alone a structure of its own: five data channel blocks with CSD3 (the radio IDs), 72 bits reserved, then two voice blocks, as MMDVMHost reads it too. That CSD3 is not decoded.

A call ends at its terminator, when the signal is lost (half a second of frames that don't decode), when another header comes, when another station's callsign or radio ID comes (its header and the last call's terminator both missed: what the last call knew, its radio and position among it, is not carried over), or when the channel is retuned or closed. A frame whose FICH fails within a call, but whose sync word is there, is taken to carry what the last one did, up to three frames after the last good one; after that no voice is decoded until a FICH passes again. A call's length and its voice's timing come from the receiver's samples, so they hold when *radiod*'s clock is found or lost during it.

## The log

One line per event on standard output, with the time of the signal and the channel's SSRC and frequency:

```
Tue 29 Dec 2026 14:26:47.517638 UTC ssrc 446900 446.900000 MHz CALL_START src="N0CALL" dst="**********" down="N0CALL" up="N0CALL" dgid=0 DN
Tue 29 Dec 2026 14:26:48.317639 UTC ssrc 446900 446.900000 MHz CALL_UPDATE src="N0CALL" dst="**********" down="N0CALL" up="N0CALL" radio="AB1CD" lat=-45.00000 lon=-78.00000 dgid=0 DN
Tue 29 Dec 2026 14:26:57.817643 UTC ssrc 446900 446.900000 MHz CALL_END src="N0CALL" dst="**********" down="N0CALL" up="N0CALL" radio="AB1CD" lat=-45.00000 lon=-78.00000 dgid=0 DN end after 10.4 s, 10.2 s of voice
```

**CALL_START** is logged at a call's first frame with what is known then, **CALL_UPDATE** when a callsign, the radio's ID, its position, the DG-ID or the mode is first learned or changes. The callsigns and the radio's ID are quoted, since they may hold a blank; one not known yet is `?`, and **CALL_END** with the reason (**end**: the terminator; **lost**; **new header**; **new source**; **retuned**; **closed**), how long the call lasted and how much of it was voice. **down** and **up** are left out when both are blank, **lat** and **lon** (degrees, north and east positive) when the radio sends no position. **dgid** is the frame's DG-ID, and the last word is the mode: **DN**, **VW**, **V/D1** or **data-FR**. A field of text from the air with a character other than letters, digits, space and `*/-.#` is not taken: garbage passes the data channel's CRC now and then. Padding (spaces or NULs) is dropped, and a destination of five `*` and a radio's ID is logged as ten `*`, everyone.

With **-v** each channel's status is logged every 10 seconds (**-u**); with **-vv** also each gain and loss of frame sync.

## Voice

Speech needs a vocoder built in: the back end chosen with **make VOCODER=** when *ysfd* is built, mbelib by default when it is found (see *p25d.md*, **The vocoder**). DN voice is AMBE+2 half rate and VW voice IMBE full rate, coded as P25 Phase 1 codes it; both are decoded. A channel's speech goes out on one stream with the channel's SSRC, its description the call's source (`YSF N0CALL`). YSF has no encryption.

## Not done, and not tested

- V/D mode 1 voice, and its data channel, and data FR: the calls are logged, but not heard.
- The rest of DN frames 6 and 7 (speed, course, and what a radio without a position sends there) and Wires-X messages are not decoded. The position's layout is checked against two radios, a DM32UV and a Yaesu FTX-1; the FTX-1's own longitude form at 5 W, 55 E and W, and 99, 100, 109, 110 and 179 E, north and south.
- Tested live on a *radiod* channel and on recordings: a DM32UV handheld in DN (five transmissions, header to terminator, three with a position), and a Yaesu FTX-1 in DN (with and without a position) and in VW, whose first frame after the header has data in its first three blocks; and on generated signals: noise, carrier offset, deviation and clock error. V/D mode 1 has not been heard from a radio here, and data FR only as one short burst from the FTX-1 (logged).

## Credits

Yaesu published the air interface: "Amateur Radio Digital Standards", Yaesu Musen, version 1.0 of 15 January 2013, revised since. Revision 1.01 (18 April 2013) was read for this: the symbol map (Table 3-1, outer symbols at 2700 Hz), the FICH (Figure 4-9, Table 4-1; its coding in section 4.5 (1)), the data channels, their whitening and CRC (section 4.5 (2)), DN voice (section 4.5 (3), Figure 4-32), VW voice (Figure 4-23) and VW's first frame (section 4.4, Figures 4-20 and 4-21), and the Golay and convolutional codes (Appendices A and B). In that revision the FICH bit some decoders read as narrow deviation is reserved; *ysfd* doesn't use it, as the framer reads each frame's level (from a third to one and a half times nominal). Where a drawing left the bit order open, OP25 (boatbod/op25, GPL-3.0-or-later; its YSF receiver after gr-ysf by Mathias Weyland) and MMDVM and MMDVMHost (Jonathan Naylor, G4KLX; GPL-2.0: some of their files allow later versions, others, MMDVMHost's YSFControl.cpp and YSFPayload.cpp among them, do not) were read, and MMDVMHost agrees on VW's first frame. Nothing of theirs was copied: no code of theirs is in *ysfd*. The position is APRS Mic-E (APRS Protocol Reference 1.0.1, chapter 10), written from that spec. What DN uses (the FICH, the data channels, the header's CSD, the whitening, the voice and the position) was checked against recordings of a DM32UV and a Yaesu FTX-1, and VW (its frame layout and voice) against the FTX-1's. The framer and receiver are *nxdnd*'s, for YSF's frame.
