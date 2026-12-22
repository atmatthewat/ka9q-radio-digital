# nxdnd

*nxdnd* decodes NXDN (NXDN TS 1-A), at 4800 or 9600 bps, from I/Q channels that *radiod* sends: conventional channels, and trunked Type-C systems, whose calls it follows by asking *radiod* for their traffic channels. It works as [p25d](p25d.md) and [dmrd](dmrd.md) do: it logs every call, and sends the speech of clear calls as RTP streams that *monitor* plays and *pcmrecord* records. *radiod* is not changed. The options are in the manual page, [nxdnd.8](nxdnd.8).

## radiod configuration

| | 9600 bps | 4800 bps |
|---|---|---|
| **samprate** | 19200 | 9600 |
| **low**, **high** | -6250, +6250 | -4500, +4500 |

Everything else is the same: **mode = iq**, **encoding = f32le**, **agc = no** and a fixed **gain** (60 does; *nxdnd* finds the level itself), on a multicast group of its own. The sample rate tells *nxdnd* which rate a channel is. A channel at any other sample rate is reported once and not decoded. [nxdn.conf](../config/examples/fragments/nxdn.conf) has both.

For a trunked site, only the control channel has to be configured. For a conventional system, every channel does.

**Or let *nxdnd* ask for its channels.** With a [global] section that names a *radiod*, the sites file (**-f**, below) also says which channels to ask it for, and *radiod*'s configuration needs nothing for NXDN but **data =** and **ttl =** in its own [global] section:

```
[global]
radio = airspy.local
data = nxdn-iq.local

[Example 1]
freq = "851m0125 851m5125 852m2625"
channel = "677 678 72"
request = 852m2625

[Conventional]
freq = 447m1000
samprate = 9600
```

**radio** is *radiod*'s status group, the **status =** of its [global] section, and **data** the group the channels go to, which *nxdnd* then listens to without its being on the command line. Every frequency listed is asked for unless the section has **request**: a list of some of them (here the control channel), or **no**. **samprate = 9600** makes a section 4800 bps; the filter follows. The file's other keys, and what happens when *radiod* already has a channel or restarts, are as for *p25d*: see **Or let *p25d* ask for its channels** in [p25d.md](p25d.md). A sites file without **radio** asks for nothing, as before.

## Trunked sites

A Type-C site has a control channel that grants calls on its traffic channels. *nxdnd* recognises one by what it decodes. A grant names its channel in one of two ways, and the site says which:

- **By frequency.** Nothing needs to be configured: *nxdnd* follows the site's calls as soon as it has heard the site's information.
- **By channel number.** What a number means is never sent, so it has to be in a sites file (**-f**). A call on a number that isn't there is logged with its number and not followed, so a list can be completed from the log.

### The sites file

```
[Example 1]
system = Example
site = 1
freq = "851m0125 851m5125 852m2625"
channel = "677 678 72"
```

**channel** gives the channel numbers in the order of **freq**, 0 for one that is not known. Every channel on one of these frequencies belongs to the site, whichever *radiod* sends it, so a site may have two control channels, or be spread over two front ends. The other keys are for systems with a rule of their own: **frequency-base** and **frequency-step** (frequency = base + step × number), **dfa-base** and **dfa-step** (the same for a site that names frequencies), and **ran**. Frequencies are written as in *radiod*'s configuration.

### Following

When a call is granted, *nxdnd* asks *radiod* for its frequency at the call's own rate, so a site may mix 4800 and 9600 bps. The channel is kept for the hang time (**-H**, 30 seconds) after its last call, so that a reply there finds a receiver already locked, and released after that. With **-H forever** it is kept for as long as *nxdnd* runs. If *nxdnd* stops without releasing one, *radiod* lets it go after 10 seconds.

- **Which calls.** All of them, unless **-g**, **-x** or **-m** say otherwise. Those options also decide what is heard on channels configured in *radiod*.
- **Encrypted calls.** A grant does not say whether a call is encrypted; only the traffic channel does. So every wanted call is followed until its own header says it is encrypted, and is then dropped. The site goes on repeating the grant, and *nxdnd* remembers not to follow it again. **-e** follows such calls to their end, for the log.
- **Channels configured in radiod** are used as they are and never changed or released. Configuring all of a site's frequencies means that no call's beginning depends on a new channel being made.
- **Beyond the front end's coverage.** Each *radiod* that *nxdnd* hears is asked in turn. A frequency none of them covers is logged once.
- Nothing is asked of a *radiod* until all the channels it already has are known, which takes under a second (longer with hundreds of channels). None of them is ever changed or released: where one has the usual SSRC (the frequency in kHz), the next free one is used (see *p25d.md*, **Your other channels are left alone**).

### Radio access number

Every channel of a site sends the site's radio access number (RAN) in its frames. *nxdnd* learns it from the site and drops frames with another, which keeps a distant site on the same frequency out. On a conventional channel **-a** sets the one to accept; without it any is.

## Voice and encryption

Speech needs a vocoder built in: the back end chosen with **make VOCODER=** when *nxdnd* is built, mbelib by default when it is found (see *p25d.md*, **The vocoder**, for how to choose or supply one). Half rate (EHR) and full rate (EFR) voice are both decoded. A group call's stream has its talkgroup as SSRC, so a listener sees one stream per talkgroup whichever channel carries the call; any other call's stream has the channel's SSRC. Talkgroups are unique only within a system, so run one *nxdnd* and one output group for each.

Encrypted voice is never decoded. The rule is that of *p25d* and *dmrd*: a transmission starts clear, the last word wins, and nothing is held back to be confirmed. The word is the cipher type in the call's header, repeated through the call. If the header is missed, encrypted voice is decoded as noise until the next one: up to about 0.3 seconds at 9600 bps and twice that at 4800, or a little longer with DES or AES.

## The log

One line per event on standard output, with the time of the signal, the channel's SSRC and frequency, and the site's name if it has one:

```
Mon 21 Dec 2026 22:48:14.810000 UTC ssrc 770256 770.256250 MHz Test/1 call 1 CALL_UPDATE group tg=200 src=1001 chan 101 770.256250 MHz 9600/EHR cipher=none key=0 follow
Mon 21 Dec 2026 22:48:18.910000 UTC ssrc 770256 770.256250 MHz Test/1 call 1 CALL_END group tg=200 src=1001 chan 101 770.256250 MHz 9600/EHR disc after 4.0 s of clear voice
```

**CALL_START**, **CALL_UPDATE**, **CALL_TALKER**, **CALL_ALIAS** and **CALL_END** follow a call; its number is unique within the site. *follow* means that it is received and may be heard, *not followed* gives the reason. Other lines report the site, its neighbours, and its control channel being found or lost. With **-v** each control and traffic channel message is logged too, one that repeats at most once a minute, and each channel's status.

Noise on an idle channel passes for an NXDN frame once in a few hours. One such frame starts no call and is not heard; a transmission whose beginning was missed is therefore taken up at its second frame, 80 ms later at most.

## Not done, and not tested

- Type-D trunking (no control channel).
- Short data, status messages and data calls are logged as messages; their contents are not decoded.
- Voting between sites, as *dmrd* has.
- Tested on recordings off the air at both rates: a control channel, and conventional half rate voice. Following, encrypted calls and mixed rates are tested with a real *radiod* on a generated site only. Full rate voice is tested only on the specification's own examples.

## Credits

The talker alias follows sdrtrunk (Dennis Sheirer, GPL-3) and dsd-neo (arancormonk, GPL-3), and so, after sdrtrunk, does the rule that a repeated grant names the radio that began the conversation, not the one talking. The rest was written from the NXDN Technical Specifications, part 1-A and 1-B.
