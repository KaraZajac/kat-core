# kat-core

The signal core of [KAT](https://github.com/KaraZajac/KAT), the Keyfob Analysis Toolkit, as a library: it reads
the signals of car keys, gate remotes and other sub-GHz transmitters. Three programs are built on it:

| Program | What it adds |
|---|---|
| [KAT](https://github.com/KaraZajac/KAT) | A terminal interface, and the HackRF, RTL-SDR, Flipper Zero and SoapySDR radios |
| [KAT-GUI](https://github.com/KaraZajac/KAT-GUI) | A desktop interface that works like a logic analyzer |
| [KAT Mobile](https://github.com/KaraZajac/KAT-Mobile) | An Android app, and its radios over USB and Bluetooth |

The core has no interface, opens no radio and never goes online. A program hands it a recording or live samples
and gets back the bursts, the frames in them, and each remote's number, button and counter.

## What is in it

| Module | What it does |
|---|---|
| `protocols` | Every decoder and encoder (`ProtocolRegistry`), what is known about each protocol (`info`), key recovery |
| `radio` | The receive pipeline (IQ to bursts to pulses), filters, IQ file formats, CC1101 presets, transmit waveforms, a Flipper Zero's command line |
| `recording` | A recording opened for looking at: pulses, frames and button presses on one time line |
| `lines` | Where each bit of a frame lies in time |
| `spectrum` | An IQ recording's spectrum over time |
| `analysis` | The Analyze and Compare reports: pulse widths, clock, line coding, what changes between presses |
| `export` | Flipper `.sub` and KAT `.fob` files |
| `keystore` | Manufacturer keys, and the user's own key files |
| `capture`, `vuln_db` | A received signal with everything known about it, and the published vulnerabilities by car |
| `gpu` | Key recovery on the graphics card (feature `gpu`; `opencl` adds an OpenCL backend) |

What the protocols look like is described in KAT's [docs](https://github.com/KaraZajac/KAT/tree/main/docs) and on
[kat.karazajac.io](https://kat.karazajac.io). Where a comment in the code names `docs/….md`, it means that folder.

## Using it

```toml
[dependencies]
kat-core = { git = "https://github.com/KaraZajac/kat-core", tag = "v1.0.0" }
```

```rust
let recording = kat_core::recording::open(std::path::Path::new("fob.sub"))?;
for (i, press) in recording.presses.iter().enumerate() {
    if let Some(frame) = recording.press_frame(i) {
        println!("{:.2} s: {} {}", press.start_us as f64 / 1e6, frame.protocol, frame.button_label());
    }
}
```

A program stays on the version its `tag` names until that line is changed. `storage::set_config_dir` names the
folder with the user's own key files; without it the core uses the keys it carries.

## Changing it

A decoder is added or fixed here, once:

1. Change the code, with a test. A new decoder is a module in `src/protocols/`, registered in `mod.rs` and listed
   in `info.rs`.
2. Run the tests. If decodes of the recordings changed, and should have, write the lists again with
   `KAT_UPDATE_GOLDEN=1 cargo test --all-features imports_decode_golden` and read the difference. The recordings in
   `more/` folders have a list and a slower test of their own (`imports_more_decode_golden -- --ignored`).
3. Set the version in `Cargo.toml`, describe the change in `CHANGELOG.md`, and tag it (`v1.0.1`).
4. In each program, name the new tag in `Cargo.toml` and run `cargo update -p kat-core`. A new protocol also gets
   its page in KAT's `docs/`.

To work on the core and a program at once, without a tag in between, build the program with

```
cargo build --config 'patch."https://github.com/KaraZajac/kat-core".kat-core.path="../kat-core"'
```

## Tests

```
git submodule update --init --checkout IMPORTS
cargo test --all-features
```

`IMPORTS` is [KAT-Recordings](https://github.com/KaraZajac/KAT-Recordings), pinned to one commit: the tests decode
every recording and compare all fields with the lists in `testdata/`. The submodule is skipped unless it is asked
for as above, so that the programs do not download the recordings with the library. Tests that need recordings or
reference firmwares which are not there skip themselves.

The feature `testing` gives the programs' own tests the same lists and a few helpers.

## Security and legal disclaimer

**Use this only on systems and vehicles you own or have explicit, written permission to test.** Capturing, decoding
or transmitting keyfob and vehicle-access signals without authorization may be illegal in your jurisdiction. You are
solely responsible for ensuring your use complies with all applicable laws. The authors and contributors assume no
liability for misuse or damage arising from its use.

## Credits and license

The decoders are ported from [ProtoPirate](https://protopirate.net/ProtoPirate/ProtoPirate),
[Flipper-ARF](https://github.com/D4C1-Labs/Flipper-ARF), [The Doctor's firmware](https://github.com/thedoctorz/doctor-firmware),
[Momentum](https://github.com/Next-Flip/Momentum-Firmware), [RogueMaster](https://github.com/RogueMaster/flipperzero-firmware-wPlugins)
and [rtl_433](https://github.com/merbanan/rtl_433), or are KAT's own;
[KAT's credits](https://github.com/KaraZajac/KAT#credits) name everyone. The history here is KAT's, from before the
core became a library of its own.

Released under the [BSD 3-Clause License](LICENSE).
