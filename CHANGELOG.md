# Changelog

All notable changes to kat-core are documented here. What changed before it was a library of its own is in
[KAT's changelog](https://github.com/KaraZajac/KAT/blob/main/CHANGELOG.md).

## [Unreleased]

### Added

- **BMW Keyless Call and Ford Keyless Call** (read only): the call a car with keyless entry sends to find its key, from
  recordings of a 2019 BMW 7 Series and a 2018 Ford Raptor. The car calls on 125 kHz, which neither a HackRF nor an RTL-SDR
  nor a Flipper's radio receives; these recordings have it from a device that passed it on by radio near 869.5 MHz, as a
  keyless relay does. The BMW's call has the car's ID and a challenge, ten bytes in all. It has no checksum, so it is listed
  with its numbers only if every edge of it was seen, in one of its two sends or the other, and else as `[incomplete]`. Three
  of the nine BMW calls are whole. None of the Ford's is, so the reading of its seven bytes was tested on made-up calls only.
  KAT has no encoder for either. `protocols::is_car_call` tells a program that a signal is a car's and not a key's.

## [2.5.2] - 2026-12-31

What a strong key does to the receiver: its echoes are no signals of their own, and a weaker key beside it is received. The
decoders are as in 2.5.1.

### Added

- **The RTL-SDR driver's tuner probe and its E4000, FC0012, FC0013 and FC2580 drivers work without libusb**, for a program
  with a way of its own to the dongle: `rtl-sdr-rs` without its default feature `usb`. KAT Mobile, which lacked three of these
  tuners, uses them over Android's USB interface. The desktop programs open dongles as before.

### Fixed

- **A weaker key beside a strong one is received.** Pressed while a strong one was on within some 400 kHz, it was looked for
  on that one's frequency, and was lost there or came out as a second copy of the strong one. What is at the weaker one's own
  place is looked at now, and is a signal if it goes on while the strong one pauses. Of made-up scenes with a second key
  220 to 400 kHz away 86 to 93 % give both (17 to 21 % before), and false signals are as rare as they were. In a recording
  from rtl_433's tests it brings out a transmitter that sends between the presses of a remote.
- **A key close to the receiver is one signal, not several.** Weak echoes of it came out as signals of their own, unread:
  bumps in the noise that a strong signal makes in the whole band, its mirror image where that is hardly detected, and, from a
  key that overloads the receiver, copies of it on other frequencies. A signal is dropped now if it was on only while one at
  least 10 dB stronger was and stands less than 5 dB over the noise of that time (the weakest of 60 remotes needs 5.6 dB to
  decode), or if it has the pulses of one at least 3 dB stronger. Of made-up presses 8 % gave a signal too many before and
  0.6 % do now. It came up in a capture sdebby gave the [FOB Research Library](https://github.com/KaraZajac/FOB_Research_Library/pull/2): its pulses were an echo's.

## [2.5.1] - 2026-12-26

For KAT Mobile on 32-bit phones; the decoders and the radios are as in 2.5.0.

### Added

- CI runs the core's tests as a 32-bit program too: KAT Mobile runs on 32-bit phones now.

### Fixed

- On a 32-bit Android the OpenCL search looks for the phone's library in its 32-bit folders (`/vendor/lib`, not
  `/vendor/lib64`).

## [2.5.0] - 2026-12-26

The key of a 2019 Hyundai Ioniq is read, and two recordings of Kia keys give all their presses.

### Added

- **Kia Mobis reads the key of a 2019 Hyundai Ioniq** (Europe), from three presses sdebby gave the
  [FOB Research Library](https://github.com/KaraZajac/FOB_Research_Library): the same frame as the Kia keys' behind another word
  (`AEC2`), 4 % slower. The captures say which button is which: 1 Lock and 2 Unlock, as KAT took them to be, and 7 Trunk.

### Fixed

- Kia Mobis: a burst that gives no frame is read once more with more room for each pulse. The recordings of a Kia Niro and of a
  Kia Sportage give all ten presses, one more each.
- `Recording::save_sub` keeps the preset of an opened `.sub` or `.fob`; a 2-FSK recording was written as an on-off keyed one.

## [2.4.0] - 2026-12-26

Nothing in the decoders or the radios changed since 2.3.1: KAT, KAT-GUI, KAT Mobile and kat-core keep one version number, and
KAT Mobile 2.4.0 is out.

## [2.3.1] - 2026-12-26

Hopping goes on where a receiver hears noise all the time.

### Fixed

- **Hopping no longer stays on one frequency for good where noise keeps the squelch open**, as at a high gain
  ([#1](https://github.com/KaraZajac/kat-core/pull/1)). Activity that nothing decodes holds a frequency for four seconds at
  most, or for the dwell if that is longer; before, each new burst of noise began the wait again. The pause after a decode
  runs on in noise too.
- The same hop plan given again, as KAT-GUI does whenever a gain is changed, no longer starts the wait on a frequency over
  ([#1](https://github.com/KaraZajac/kat-core/pull/1)).

## [2.3.0] - 2026-12-25

Nothing in the decoders or the radios changed since 2.2.0: KAT, KAT-GUI, KAT Mobile and kat-core keep one version number, and KAT-GUI 2.3.0 is out.

## [2.2.0] - 2026-12-24

Copies that read alike say whether a press came in whole, PSA no longer reads Kia V0 presses as Peugeot ones, and Miller
code (Honda V6) is read into bits.

### Added

- **`Recording::copies_alike`**: how many copies of a press read as its frame does, of how many were read. Where a frame has no
  checksum, copies that read alike are what says that a press came in whole.
- **`ProtocolDecoder::copies`**: the copies in the pulses of one reported frame, for a decoder that reports a burst once
  although the remote sent several copies in it; empty for the others, whose copies are frames of their own. Subaru V2 has it:
  its copies follow each other without a pause and its decoder reports one of them. All are given, also the first, which has the
  preamble before it, and the last, whose final half-bit a recording merges into the silence behind it. What is decoded does
  not change.
- **Miller code** (delay modulation, Honda V6's): the bits of a frame are laid on its pulses ([`lines`]), and the bench reads
  and writes it ([`analysis::reverse::Code::Miller`]), where a protocol is known to use it. Of Honda V6's 1,063 presses in the
  library none had a line; each has its 64 bits now, the decoder's own.
- **HondaV2&V3** gives V3's timing (250/500 µs) as a variant: a V3 frame's bits are read with it, as sent (its data is made of
  fields that are no neighbours on the air), and Analyze knows the timing.

### Fixed

- A Miller frame's place in the pulses is found by half a bit, the clock of its pulses: a pulse of one and a half bits looked
  off the clock and cut the frame short, so that its line lacked its first bits.

- **PSA no longer reads other remotes' presses as Peugeot ones.** Its doctor-firmware machine completes a frame at the 80th
  bit, whatever follows. 6 of 400 made-up Kia V0 presses were read so, and passed the four-bit XOR checksum, with a serial,
  a button and a counter of their own. A frame whose Manchester half-bits go on after the 80th bit is dropped now: those
  were not 80 bits. ProtoPirate's machines, which held the same bits waiting for an end pulse, start again with it, so that
  they do not take the next press's end pulse for theirs. In the library a damaged press of a Peugeot 307, cut off by the
  next press's preamble, is no longer listed. A frame that ends, with an end pulse of any length or none, is read as before.
  A test sends 800 made-up Kia, Suzuki, Honda and Mitsubishi V0 presses through every decoder.

### Known issues

- Ford V3's EU frame has no check, and also reads a few Suzuki V0 presses (6 of 200 made-up ones). Nothing found in a
  genuine Ford frame tells them apart (Ford V3's module doc).

## [2.1.0] - 2026-12-24

Subaru V2 is read from recordings with an FSK preset too, with its button. Everything else is as in 2.0.1.

### Added

- **Subaru V2: the button is read.** Byte 3 of the plain frame is the command in clear (`0x81` Lock, `0x83` Unlock,
  `0x87` Trunk, confirmed on the owner's labelled 2016 BRZ presses and read the same way on the Australian key), so KAT
  now shows Lock / Unlock / Trunk for these frames instead of nothing. The counter stays unread: it is inside the
  frame's encrypted 64-bit rolling payload, which has a cipher-like press-to-press avalanche and no plaintext counter
  ([subaru_v2.md](https://github.com/KaraZajac/KAT/blob/main/docs/subaru_v2.md#validation)).

### Fixed

- **Subaru V2: a recording made with an FSK preset is read.** A 2016 Subaru BRZ key (North America) sends Subaru V2's
  frames at 314.35 MHz with 2-FSK, but the protocol was listed for on-off keying only (the Australian key's 433.92 MHz),
  so the preset gate a Flipper `.sub` goes through kept such a file from it: a recording saved by KAT-GUI read nothing in
  KAT, KAT Mobile or KAT-GUI itself, although KAT-GUI had read it live. Subaru V2 is listed for both now, with the
  presets AM650 and FM476. A live press received over FSK without a preset is replayed with FSK too, as it was heard,
  where it went out with on-off keying. The library's recordings decode as before.

## [2.0.1] - 2026-12-24

A key search no longer takes hours on a GPU that is slower than the CPU beside it. The decoders, encoders and radios are
those of 2.0.0.

### Changed

- **A key search runs on the faster of GPU and CPU** (HiTag2 and KeeLoq magic serial). It always ran on the GPU when there
  was one, but a phone's or an integrated GPU can be much slower than the CPU beside it: a HiTag2 search needs up to 2 h
  54 min on a Snapdragon 8 Gen 3's GPU and up to 51 min on its CPU
  ([KAT-Mobile #15](https://github.com/KaraZajac/KAT-Mobile/issues/15)), and an Intel UHD 630 needs two to three times as
  long as the CPU it is built into. The CPU now takes the first candidates for a few seconds (5 for HiTag2, 2 for KeeLoq),
  the GPU goes on from there and is timed for as long once its dispatches have settled, and hands the rest back if the CPU
  is more than a quarter faster. Both search while they are timed. A backend that was chosen (`Backend::Vulkan`,
  `Backend::OpenCl`, `KAT_GPU_BACKEND`) is used without being timed.

### Added

- `key_search::ENGINE_CPU_TIMED` and `ENGINE_CPU_FASTER`, for a search's progress line: the CPU being timed, and the CPU
  doing the rest because it is the faster one. A program that does not know them can show them as the CPU.
- `rates` in both searches' controls (`key_search::Rates`): how many candidates a second each engine tried.

## [2.0.0] - 2026-12-24

One number for all of KAT: this library, [KAT](https://github.com/KaraZajac/KAT/releases/tag/v2.0.0),
[KAT-GUI](https://github.com/KaraZajac/KAT-GUI/releases/tag/v2.0.0) and
[KAT Mobile](https://github.com/KaraZajac/KAT-Mobile/releases/tag/v2.0.0) are 2.0.0 together, and these are the first releases
of the programs that are built on it. The libraries are those of 1.8.0: nothing was changed or taken out, and a program
moves from 1.8.0 by naming the new tag.

## [1.8.0] - 2026-12-24

### Added

- **The PSA (Peugeot / Citroën) TEA decrypt is public**, so a program can decrypt a remote's presses once its key is
  found: `psa_tea_decrypt_with_serial` (O(1) once the serial is known, from a brute force), `psa_with_recovered_fields`
  and `PsaFields` are re-exported at `protocols::`. No decoder or encoder changed. KAT-GUI uses it to show PSA presses'
  button and counter, searching a remote's key once and decrypting the rest.

## [1.7.0] - 2026-12-23

### Added

- **Chevrolet V0: the frame's sum is checked.** The references know no checksum in this frame. As it is sent, every bit the
  other way round and three bits earlier than they read it, its last byte is the sum of the 12 bytes before it. In the
  recordings of seven cars it holds in every frame that came in whole, 492 of them. The decoder reads the three bits
  behind the reference's 96 for it and reports the frame then. Bit 32 of `extra`, above the seed, marks a frame whose sum
  is wrong. A key file ends within the sum and is not checked, unless what it has of it is wrong.
- **BMW: the frame's CRC is checked.** What was the end of a 47-bit hop is a CRC-8 (polynomial 0x1D, start 0xFF) of the 14
  bytes before it: 173 of 173 frames, 44 presses of all three buttons, of the one key there is a recording of. Up to now
  `crc_valid` was the gate alone. Frames of a file with only their first half are not checked. The encoder is unchanged:
  it sends the reference's 128 bits, without the CRC's last one.

### Fixed

- Chevrolet V0: where the sum does not hold, or the frame broke off, the burst is read once more as a whole. Two frames
  that the reference reads wrong are read right, one of them as the copy behind it has the code. Of the library's 514
  frames 510 hold their sum, 3 are shown to be damaged, and one broke off.

## [1.6.0] - 2026-12-23

### Added

- **Fiat V1: "Release".** Many remotes with this frame (Audi, VW Touareg, Fiat, Ford Ka, Opel Vectra) send one more when the
  button is let go: the press's counter and button 0. The references drop it, and so did this decoder: 1,014 in 28
  recordings of the library. It is not encoder-capable, makes no key file, and `hitag2_hell::frame_of` refuses it.
- `protocols::RELEASE`, `Capture::is_release` and `Frame::is_release`: whether a frame is one of these, also of BMW/Mini V3
  and BMW FZV.

### Fixed

- **Fiat V1: a frame whose beginning was damaged is read from its end.** The first 16 bits are the same in every frame. When
  the 88 behind them are whole, the XOR is right and the last 4 of the 16 came through, it is that frame. Of the 300
  presses in three recordings 231 are read (185 before), each new one with a counter that was missing between its
  neighbours, and no recording of another remote gives a frame.
- `recording`: a frame stands where it was sent, for as long as its bits take. The place of 1,583 frames in the library was a
  few pulses at their end: the decoder reported them from inside the next copy, has another timing than the one they came
  in, or they have long pauses in them (Honda V6, a third of Fiat V1, MegaCode, Fiat V0). Three are left. Where a decoder
  is done before the burst ends, the frame's place runs on to the pause.
- `Recording::line`: the last bit of a frame is found when its last half is in the pause behind the frame. All bits of
  34,980 frames are found now (26,838 before).
- `lines`: a frame whose first bits came in damaged is found by its end, and `Line::missing` says how many bits it lacks.
- `analysis::reverse::read_by` and `parts::frames_at`: bursts are lined up by the frames that a decoder has read in them, bit
  by bit, no longer by what they seem to share. The table begins with the frame's first bit, and bits that came in damaged
  are known by what the decoder read (`Row::bit`). Bursts are cut where the frames begin when a receiver's noise fills the
  pauses. Of the copies of a press one whose check holds, and in which the most bits are right, stands for it.
- `analysis::reverse`: a pulse that came in far too long spoils two bits of a Manchester signal. They were one unknown bit in
  the table, and everything behind them stood one column off. A stray burst beside single copies no longer decides which
  line code a signal has, and frames are compared up to where most of them end, not where nearly all still reach.
- `analysis::check`: `find_in` looks in frames of two lengths, and in parts of them: one damaged frame hid the checksum of
  all others. Four different frames are needed now; in three it found some that are none.
- `edit::press`: a burst that holds several copies was written once for each of them, and the signal was up to three times
  as long as the recorded one. Copies that are sent inverted, that slipped, or that stand behind a long wake-up kept the
  old bits. (Copies that count themselves and have a checksum that is not found still can: ask the decoders.)
- With all of these the checksum finder is sure of the checksum of 147 of the library's remotes (87 before), among them those
  of Audi V3 and Ford V1 (JLR), which the decoders know, and two that they do not: Chevrolet V0 (the sum of the 11 bytes
  before it and 0x68) and BMW (CRC-8, 0x1D). Of 1,165 presses that are written anew the decoders read 1,092 as they were
  (1,041 of 1,155 before).

## [1.5.1] - 2026-12-23

### Fixed

- **BMW FZV: almost half of all presses were not read.** A frame whose last bit is a 0 ends low, and its last half bit
  runs into the pause behind it. The decoder did not count that half, had 63 bits and dropped the frame. Of the 160
  presses in the five recordings it read 85; now it reads every one, 700 frames, and all of them hold their check.
- BMW FZV: a frame that comes once is read, if its check holds. The trunk button of one car sends its code again with the
  check turned over, most likely when it is let go, and often only once. That frame is called "Release".
- `recording`: a damaged copy, which fails its check or was cut off before it, is counted to the press it stands in. It read
  as another code or another remote, and so was a press, or a remote, of its own.
- `parts::slices`: where a recording has many bursts of another sender, or of another kind, beside a remote's presses, the
  bits are lined up by the remote's frames and no longer by those.
- `analysis::reverse`: the wake-up of a Manchester signal reads as ones or as zeros, by the half bit the reading began with.
  Bursts of either kind are lined up now. With these two the checksum finder is sure of the checksum of 87 of the
  library's remotes (76 before), and of 374 frames that were changed and got their checksum anew the decoders take 357
  (314 of 340).

## [1.5.0] - 2026-12-23

### Added

- **BMW FZV, Kia Mobis, Kia Forte and iDo 117/111: the frame's check is checked.** KAT listed all four as protocols
  without one. BMW FZV ends in a sum, the other three carry an XOR. Every frame of the library holds: 168 of two cars,
  40 of three fobs, 20 of one fob and 12 of two remotes. A frame that fails is still reported, as failed.
- `protocols::check_of`: whether the check of a frame holds, fails, or is not there. `protocols::has_checksum` is public.
- `recording`: `Recording::press_copy`, the place of the frame that stands for a press.

### Changed

- **BMW/Mini V3: whether its check holds is shown.** The decoder has checked the byte since it was written, but the protocol
  stood in the list of those without a check. A frame that ended before the byte, and a key file, have none; a wrong
  byte is kept in `extra`. In the library 1,074 of 1,107 frames hold. The others are damaged or cut-short copies, each
  beside a right one of the same press.
- `Recording::press_frame`: a press is shown by the first copy whose check holds, no longer by the first copy.

### Fixed

- BMW/Mini V3: the copy after one that ended in the pause between them is read. The registry's reset made the decoder
  forget that pause, so of a press received without noise in the pauses only every second copy was read.

## [1.4.1] - 2026-12-23

### Fixed

- `protocols::catalogue`: GateTX's page in KAT's documentation. (KAT's `scripts/site_data.py` compares all of them now.)

## [1.4.0] - 2026-12-23

### Added

- **Mazda V1 and V2: the frame's checksum is checked.** The references know none, but 16 of the bits they call a rolling
  part are a CRC-16/XMODEM over the button, the remote and the counter. All 5,730 frames of the 28 Mazda recordings in
  the library have it right, and of 6,000 frames with one to three bits turned over none did. Mazda V2 shows a damaged
  frame as one that fails; Mazda V1's reader, which needs no preamble, no longer takes one for a frame.
- `recording`: opens KAT's `.fob` files, with what they say of the car.
- `save`: one press of a recording as a file of its own: a `.fob`, a Flipper RAW file or a Flipper key file. Of the first
  press of each of 575 remotes in the library every file reads back as the same press.
- `keystore::files`: the key files in the user's folder, what each is for and how many keys are in it, and `load`, which
  reads them all.
- `protocols::catalogue`: what there is to know of every protocol without a signal of it, for a program's pages.
- `analysis::values`: where in a remote's frames its number, its button and its counter stand, found by comparing the
  frames with what the decoder reads.
- `analysis::reverse::guess_as` and `parts::rules`: a signal that a decoder reads is read by the line code that gives the
  decoder's bits. Any Manchester signal can be read as differential Manchester too; a checksum of the one is not whole
  in the other, and half the frames made by it were wrong.

### Changed

- The line code KAT gives for Mazda V2 and Honda V1 is Manchester, and for Subaru V2 differential Manchester: those are the
  codes in which their decoders' bits are found in all recordings. The decoders read and send as before.

### Fixed

- `lines`: the bits of Mazda V1 and V2, Kia V6 and a few others are found where the decoder has them, at the top of its
  word or behind a sync word that is no bits: 33,522 of the library's 37,766 frames (27,775 before).

- `analysis::check`: with a stop bit behind it, a checksum could be placed one bit late when by chance one of its own bits
  never changed. A starting value that a usual one becomes after a few bits says where it is.

## [1.3.0] - 2026-12-23

### Added

- `analysis::check`: the checksum of a signal that nobody has described, found in a few of its frames. CRCs of 4 to 32
  bits with any polynomial, start value and order of the bits, sums, and XORed words, wherever in the frame they stand
  and whatever part of it they are over. `Found::is_sure` tells what is certain from what is only worth a try, and `Check`
  works the checksum out again for a frame that was changed.
- `edit`: a press with other bits in it, written back into pulses. The wake-up, the marks and the pauses stay, every copy
  of the frame gets the change and its checksum, and each pulse gets the length it was meant to have. Of 1,888 bits
  turned over in KAT's library 1,872 were read back as they were set.
- `analysis::reverse`: `write` (bits into pulses, by the rules they are read by), `places` (when each bit begins and
  ends), `Lengths`, `frames`, and `repeats` (a frame that is sent again without a pause).
- `parts::sent`: everything that was sent for a press, with its wake-up and without the noise beside it.
  `parts::cut_repeats`.
- `radio::tx::TxWatch`: how far a transmission is, and a way to end it; `RadioDevice::transmit_watched` in kat-radio, for a
  HackRF and for a Flipper Zero. A 2-FSK carrier can rest between two bursts (`generate_tx_iq_resting`), as remotes' do.
- `recording::Recording::of_pulses`: pulses that are in no file, read as a recording is.

### Changed

- `parts::slices`: the noise a receiver hears behind a signal is cut off.
- kat-radio says in words why a HackRF does not open.

### Fixed

- `analysis::reverse`: a short frame behind a long wake-up, as Honda V0 sends, was read in the wrong line code, and a
  wake-up was not told from the frame when some bursts held nothing else. One burst with two frames among others with one
  spoiled the columns of all. No bursts at all was a panic.

## [1.2.1] - 2026-12-22

### Fixed

- `lines`: where a decoder reports other bits than are sent (Mazda V1 and V2, Honda V0, VAG Polo and others), the bits
  as sent could be those of the wake-up before the frame.
- `lines`: Honda V1, Chrysler V0, Volvo S40, Subaru V2 and a few more read their pulses in a way of their own; their
  frames' bits are found and have their places now.
- `analysis::reverse::guess` tries one level per bit last: nearly any signal can be read that way.

## [1.2.0] - 2026-12-22

### Added

- `parts`: what a recording holds, one press or unknown signal at a time, each with its copies. A signal no decoder
  reads is told from noise by its pulses, which keep to a few lengths. `parts::measure` gives its pulse widths, its
  clock, its line code and the protocols with like timing.
- `analysis::clock`: a clock laid through pulses, with how far each change of level is off its tick and by how much
  the receiver made one level longer than the other.
- `analysis::reverse`: an unknown signal's pulses read by a clock, a line code and a place to begin, and its bursts
  lined up under each other. `guess` finds those by itself: for 125 protocols in KAT's library it gave the bits the
  decoder reads in 92 % of the frames, without being told anything about them. `columns` says which bits count,
  belong to the button, or change without a pattern.
- `analysis::signal::known_timings` and `similar`: protocols by the length of their pulses.

### Changed

- `recording`: a burst nothing reads no longer includes the noise before it and after it.

## [1.1.0] - 2026-12-22

### Added

- **kat-radio**, KAT's radios as a second library: HackRF, RTL-SDR, Flipper Zero and SoapySDR, hopping, recording
  and IQ files, with their history. Transmitting is behind the feature `transmit`: a program built without it
  holds no code that could.
- `kat_radio::rx::Tap`: a program sees the raw samples on their way in, on the clock of the captures.
  `LiveRx::at_offset` plays a recording through the same receive path.
- `recording::LiveRecording`: a recording that grows while a radio listens. `Recording::save_sub` writes one as a
  Flipper RAW file.
- `spectrum::LiveSpectrum` (rows of a spectrum as samples come, their level, and whether they are cut off) and
  `spectrum::trace` (a burst's frequency or level over time).
- `recording::Burst`: where in the band a burst was (`carrier_hz`), and whether it was read as AM or FM (`path`).

### Changed

- `spectrum::spectrogram` can leave out the spike a receiver has in the middle of its band.
- `capture::OnAir::signal_us`, and `am_lead_us` and `fm_lead_us` of the pipeline's `Burst`: where in a burst the
  signal begins.

### Fixed

- `recording`: the pulses of an IQ recording were placed up to a millisecond early, by the silence before a burst.
  They are within 40 µs of where they were sent.

## [1.0.0] - 2026-12-22

KAT's signal core as a library, for KAT, KAT-GUI and KAT Mobile: the code of KAT 1.61.0 and the fixes after it.

### Added

- `recording`, `lines` and `spectrum`, first written for KAT-GUI: a recording as presses, frames and bits on one
  time line, and an IQ recording's spectrum.
- `radio::pipeline::RxPipeline::keep_iq`: a program that does not store a burst's raw samples need not keep them.
- `storage::set_config_dir`: the program names the folder with the user's key files. The core looks for none itself.
- The feature `testing`, for the programs' own tests.
