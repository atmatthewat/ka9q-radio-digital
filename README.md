ka9q-radio-digital
==================

Digital voice decoders for [ka9q-radio](https://github.com/ka9q/ka9q-radio). Each one reads the I/Q
channels that ka9q-radio's *radiod* sends, logs what it decodes as text, follows trunked calls by asking
*radiod* for their voice channels, and sends the speech of clear calls as ka9q-radio RTP audio streams,
which *monitor* plays and *pcmrecord* records. There is one daemon per mode:

- **p25d**: APCO P25, Phase 1 (C4FM and simulcast) and Phase 2 (TDMA), conventional and trunked
- **dmrd**: DMR (ETSI TS 102 361), conventional, Capacity Plus, Tier III, Connect Plus, Capacity Max and
  Hytera, with voting between repeaters that carry the same call
- **nxdnd**: NXDN (TS 1-A), 4800 and 9600 bps, conventional and Type-C trunked
- **ysfd**: Yaesu System Fusion (C4FM), DN and VW voice, conventional
- **dstard**: D-STAR voice (DV), with the slow data's text message and position, conventional
- **m17d**: M17, voice streams and packets, with the link setup's text, position and extended callsigns

Recording and uploading are left to other tools (*pcmrecord*, for one). More digital modes may follow,
each as a daemon of its own.

The daemons install alongside ka9q-radio and use its conventions: the `radio` user, `/etc/radio`,
systemd template units named after the input group, and ka9q-radio's own status and RTP formats.

## What it needs

- **ka9q-radio** of 2026-12-23 or later, built or installed: the headers and the libraries `libstatus.a`,
  `libdsp.a` and `libradio.a`, and what those need (iniparser, opus and fftw; libbsd on Linux). The date is
  when `client_status.h` came in, which the decoders read *radiod*'s status with; the build says so when
  ka9q-radio is older.
- A vocoder, optional: the IMBE, AMBE+2 and AMBE (D-STAR) speech decoding, a back end chosen at build time (see
  [The vocoder](#the-vocoder)). The default is **mbelib** (https://github.com/szechyjs/mbelib) when its
  header `mbelib.h` is found. Without a vocoder the daemons still decode and log everything, and *p25d*
  can still send the vocoder frames themselves (`-F`) for a vocoder of your own.
- Codec 2, optional, for M17's speech: the library (https://github.com/drowe67/codec2, libcodec2 in most
  distributions), used when its header `codec2/codec2.h` is found (`make CODEC2=no` to build without it).
  It is *m17d*'s own, apart from the vocoder above. Without it *m17d* still decodes and logs everything.
- GNU make and a C compiler (gcc or clang); Linux or macOS.

## Building

Next to a ka9q-radio source checkout (the default looks for `../ka9q-radio`):

    git clone https://github.com/ka9q/ka9q-radio.git
    git clone https://github.com/atmatthewat/ka9q-radio-digital.git
    cd ka9q-radio-digital
    make                        # or: make KA9Q_RADIO=/path/to/ka9q-radio
    make test

ka9q-radio's libraries are made in its tree, by its own makefile, if they are not there yet.

Against an installed ka9q-radio that provides `ka9q-radio.pc` (its development files: `make install`
there, or its `ka9q-radio-dev` package), nothing has to be said: when `pkg-config ka9q-radio` works and
`KA9Q_RADIO` is not given, the headers, libraries and install directories come from there.

    make
    make test

For mbelib in a place the compiler doesn't search, add for example
`CPPFLAGS=-I/opt/mbelib/include LDFLAGS=-L/opt/mbelib/lib`. `make BUILD=debug` builds for debugging,
`make SANITIZE=1` with ASan and UBSan, and `make NATIVE=0` without `-march=native`, as in ka9q-radio.

### The vocoder

Speech comes from one vocoder back end, chosen when the daemons are built, with `VOCODER`:

    make                        # mbelib if mbelib.h is found, else none
    make VOCODER=mbelib         # mbelib (src/vocoder_mbelib.c)
    make VOCODER=none           # no speech; everything else works (src/vocoder_none.c)
    make VOCODER=/path/to/myvocoder.c VOCODER_CPPFLAGS=-I/path/to/include \
         VOCODER_LIBS="-L/path/to/lib -lmyvocoder"

A back end of your own is one C file, kept wherever you like, that includes `vocoder.h` and defines the six
functions it declares. `src/vocoder.h` says exactly what each one gets and must do: the error-corrected
information bits of a frame and their order, the error counts, the 160 samples of 8 kHz speech to make,
and which rules (repeating and muting frames) stay with the decoders. `VOCODER_CPPFLAGS` is used to compile
it and `VOCODER_LIBS` to link the daemons and tests; for mbelib `VOCODER_LIBS` is `-lmbe` unless given. A
relative path is taken from the directory `make` runs in. Nothing else in the tree changes, and `make test`
runs every test against it. `tests/vocoder/vocoder_pattern.c` is a small example, a stand-in that makes a
recognisable pattern instead of speech.

Changing `VOCODER` (or its flags) rebuilds the back end and relinks, so give the same one to `make test` and
`make install`.

`make test` runs the self-tests: message decoders, trackers and encryption rules, FEC, the NXDN receiver on
generated signals, and the daemons' following policy. They need no recording and no *radiod*. A few send
multicast to an unused group; on Linux the loopback interface must allow multicast, as it must for
ka9q-radio itself (`sudo ip link set dev lo multicast on`).

## Installing

    sudo make install
    sudo make uninstall         # to remove it again

This installs `p25d`, `dmrd`, `nxdnd`, `ysfd`, `dstard` and `m17d` in `/usr/local/sbin`, their man pages in
section 8, the systemd units `p25d@.service`, `dmrd@.service`, `nxdnd@.service`, `ysfd@.service`,
`dstard@.service` and `m17d@.service` in `/etc/systemd/system`, and the example *radiod* sections and sites
files under `/usr/local/share/ka9q-radio/examples` (where ka9q-radio puts its own). With ka9q-radio's
`pkg-config` file the directories are the ones ka9q-radio was installed with. `DESTDIR` works for staged
installs.

## Quick start

Each decoder wants complex baseband from *radiod* at 19.2 kHz (9.6 kHz for 4800 bps NXDN), with the AGC off
and a fixed gain, on a multicast group of its own. For a trunked system only the control channel has to be
set up; the decoder asks *radiod* for the voice channels. There are two ways to set the channels up:

### With a file of the decoder's own

The decoder asks *radiod* for the channels a file lists, keeps them while it runs and releases them when it
stops. All *radiod* needs is a group and a TTL for channels made on request, in its `[global]` section, if they
are not there already:

    [global]
    status = airspy.local
    data = p25-iq.local
    ttl = 0

and the file, say `/etc/radio/p25d.conf`, names that *radiod* and the channels:

    [global]
    radio = airspy.local
    data = p25-iq.local

    [County]
    freq = "857m98125"

    [Fire dispatch]
    freq = 154m250
    nac = 293

Then decode them and send the speech of clear calls to `p25-pcm.local`:

    p25d -f /etc/radio/p25d.conf -R p25-pcm.local

*dmrd*, *nxdnd*, *ysfd*, *dstard* and *m17d* take the same file with `-f`; *dmrd*'s and *nxdnd*'s can also
describe trunked sites. Examples: `config/examples/p25d.conf`, `dmrd-sites.conf`, `nxdnd-sites.conf`,
`ysfd.conf`, `dstard.conf` and `m17d.conf`. The front end must cover all of the channels at once. Channels
*radiod* has already, yours or another program's, are never changed.

### In *radiod*'s configuration

Or give *radiod* the channels itself, in a section of its configuration, and the decoder just the group.
Complete examples are in `config/examples/fragments/`.

**P25.** A *radiod* section:

    [P25]
    data = p25-iq.local
    mode = iq
    samprate = 19200
    low = -5k
    high = +5k
    encoding = f32le
    agc = no
    gain = 60
    freq = "857m98125"

Then decode it and send the speech of clear calls to `p25-pcm.local`:

    p25d -R p25-pcm.local p25-iq.local

or as a service, logging to `/var/log/p25d.log`:

    sudo systemctl enable --now p25d@p25-iq.local

**DMR.** The same section with `data = dmr-iq.local` and every repeater output you want decoded (see
`config/examples/fragments/dmr.conf`; for a multi-site system also write a sites file like
`config/examples/dmrd-sites.conf` and give it with `-f`):

    dmrd -R dmr-pcm.local dmr-iq.local
    sudo systemctl enable --now dmrd@dmr-iq.local

**NXDN.** `samprate = 19200` with `low = -6250`, `high = +6250` for 9600 bps, or `samprate = 9600` with
`low = -4500`, `high = +4500` for 4800 bps (see `config/examples/fragments/nxdn.conf`):

    nxdnd -R nxdn-pcm.local nxdn-iq.local
    sudo systemctl enable --now nxdnd@nxdn-iq.local

**YSF.** The P25 section with `low = -6250`, `high = +6250` and `data = ysf-iq.local` (see
`config/examples/fragments/ysf.conf`):

    ysfd -R ysf-pcm.local ysf-iq.local
    sudo systemctl enable --now ysfd@ysf-iq.local

**D-STAR.** The P25 section with `low = -6250`, `high = +6250` and `data = dstar-iq.local` (see
`config/examples/fragments/dstar.conf`):

    dstard -R dstar-pcm.local dstar-iq.local
    sudo systemctl enable --now dstard@dstar-iq.local

**M17.** `samprate = 19200` with `low = -6250`, `high = +6250` and `data = m17-iq.local` (see
`config/examples/fragments/m17.conf`):

    m17d -R m17-pcm.local m17-iq.local
    sudo systemctl enable --now m17d@m17-iq.local

Play the speech with ka9q-radio's `monitor p25-pcm.local`, or record it with `pcmrecord`.

## Documentation

- [docs/p25d.md](docs/p25d.md): *radiod* configuration, call following, Phase 2 control channels, the
  encryption rule, the vocoder frame stream's format, the log, and what has been tested
- [docs/dmrd.md](docs/dmrd.md): the same for DMR, with sites files, voting and the packet data stream
- [docs/nxdnd.md](docs/nxdnd.md): the same for NXDN
- [docs/ysfd.md](docs/ysfd.md): the same for YSF
- [docs/dstard.md](docs/dstard.md): the same for D-STAR
- [docs/m17d.md](docs/m17d.md): the same for M17
- the man pages `p25d(8)`, `dmrd(8)`, `nxdnd(8)`, `ysfd(8)`, `dstard(8)` and `m17d(8)` (in `docs/`)

## Stability

The log lines, the metadata and the vocoder frame and packet data streams are documented, but until a
version 1.0 they may change from one version to the next. [CHANGES.md](CHANGES.md) says what changed.

## Contributing

Issues and pull requests are welcome; [CONTRIBUTING.md](CONTRIBUTING.md) says what a change or a new mode
needs.

## Licence and credits

GPL-3.0-or-later, as ka9q-radio; see [COPYING](COPYING).

Written by Matthew Kaufman, KA6SQG. The decoders began inside ka9q-radio and moved here so that it can stay
small. Parts follow sdrtrunk (Dennis Sheirer) and OP25 (Max H. Parke KA1RBI, Graham J. Norbury and others),
both GPL-3, with a credit beside each borrowed detail in the source; the docs list them.
