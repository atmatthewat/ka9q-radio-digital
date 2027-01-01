Changes
=======

What changed in the log lines, the metadata and the streams other programs read, newest first. Until a
version 1.0 these may change from one version to the next.

## Not yet released

- *ysfd* (new): Yaesu System Fusion. Its log lines are **CALL_START**, **CALL_UPDATE** and **CALL_END** with
  the callsigns (**src**, **dst**, **down**, **up**) and the radio's ID (**radio**), each quoted (they may
  hold a blank), its position if it sends one (**lat**, **lon**), the DG-ID (**dgid**) and the mode, a change
  of either a **CALL_UPDATE**; its speech streams are those of the other
  decoders, described `YSF` and the call's source.
- *dstard* (new): D-STAR voice. Its log lines are **CALL_START**, **CALL_UPDATE** and **CALL_END** with the
  header's callsigns, quoted (**src**, its **suffix**, **dst**, **rpt1** and **rpt2**), its **flags** when
  any is set, and from the slow data the text message (**msg**), an Icom radio's GPS message (**gpsmsg**) and the
  position (**lat**, **lon**; a D-PRS position whose sender is not the caller is dropped); its speech
  streams are those of the other decoders, described `D-STAR` and the call's source.
- `vocoder.h` has a third codec, **VOCODER_AMBE**: D-STAR's AMBE, 48 information bits a frame, which the
  mbelib back end decodes. A back end of your own that lacks it says so as for any codec it lacks: NULL from
  `vocoder_name()` and `vocoder_create()`. Nothing else in the seam changes.
- *m17d* (new): M17 voice streams and packets. Its log lines are **CALL_START**, **CALL_UPDATE** and
  **CALL_END** with the link setup's addresses (**src**, **dst**, quoted), its type (**voice**, **voice+data**,
  **data**; **can**, **cipher**, **signed**), and from its META the text message (**msg**), the position
  (**lat**, **lon**, **alt**, **speed**, **bearing**) or extended callsigns (**orig**, **refl**), and a
  signed stream's **signer**; and **PACKET** with the addresses, **proto**, and an SMS's **msg** (an encrypted packet's **cipher** and
  **bytes** only). Its speech
  streams are those of the other decoders, described `M17` and the call's source. It decodes speech with
  Codec 2 when built with it (`CODEC2=`), whatever the vocoder.
- `p25audio.h` has `p25_audio_create_pcm()`: a speech stream fed by `p25_audio_pcm()` alone, for a mode with a
  vocoder of its own, whether or not the build has P25's.
- *dmrd* no longer misses a repeater's short transmissions after another carrier has been heard on the frequency
  some hundreds of Hz away.
- *dmrd* no longer counts silence (samples of zero) as voice, or keeps a transmission open on it.
- Building needs a ka9q-radio of 2026-12-23 or later. The decoders now read *radiod*'s status with its
  `client_status.h` and no longer include `radio.h`. No log line, metadata or stream changes with this.
- A followed call's voice channel no longer always has the frequency in kHz as its SSRC: where another
  channel of *radiod*'s has that number, on any group, it has the next free one, in the log lines and as the
  SSRC of the speech streams that take the channel's.
- *p25d*: a call may be logged **not followed: radiod's channels not known yet** in the first second. **that
  SSRC is another channel; not asking for it again** is no longer logged: another SSRC is used.
- *p25d* with **-H forever** (new) logs a kept voice channel as **kept for good**, in place of **kept for** a number
  of seconds.
- *nxdnd*: a single frame that names nobody, on a channel with no call, no longer starts one. Noise makes such
  a frame now and then, and it was logged as a **CALL_START** with **tg=0**. The next frame starts the call.
- *nxdnd*: a call granted on a second channel is logged as moved there (**CALL_UPDATE** ... **moved**) only when
  nothing had been heard of it and its grants had only just begun. Otherwise it is another call, with a
  **CALL_START** of its own.
- *nxdnd*: **can't follow calls on ... MHz** no longer mentions the SSRC, for the same reason.
- *p25d*, *dmrd* and *nxdnd* can ask *radiod* for all of their channels, listed in a file (**-f**), instead of
  finding them in *radiod*'s configuration. *p25d*: a NAC the file doesn't allow on a channel is logged as **not
  one of this channel's** (**not one of --nac** is as before).
- First public version: *p25d*, *dmrd* and *nxdnd*, moved here from ka9q-radio.
- The vocoder frame stream uses RTP payload type 97 and ka9q-radio encoding number 12.
