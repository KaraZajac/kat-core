//! What there is to know of a protocol without a signal of it: for a program's pages about them.

use super::info::{self, Category};
use super::{ProtocolInfo, ProtocolRegistry, RTL433_PORTS};

/// A protocol KAT reads, or a kind of it that is shown by a name of its own.
#[derive(Debug, Clone)]
pub struct Entry {
    pub info: &'static ProtocolInfo,
    /// Its short and long pulses (µs), and the fewest bits of a frame.
    pub te_short: u32,
    pub te_long: u32,
    pub bits: usize,
    /// Where its remotes send (Hz).
    pub frequencies: Vec<u32>,
    /// KAT can make a frame of it, and does not only read it.
    pub sends: bool,
    /// Its frames have a checksum, or something else that says whether they are whole. (Some decoders: some of them.)
    pub check: bool,
    /// The buttons that have a name, with their codes.
    pub buttons: Vec<(u8, &'static str)>,
    /// The page about it at kat.karazajac.io.
    pub page: String,
}

impl Entry {
    pub fn is_car(&self) -> bool {
        self.info.category == Category::Vehicle
    }

    pub fn url(&self) -> String {
        format!("https://kat.karazajac.io/{}.html", self.page)
    }

    /// Whether any word about it has `text` in it, whatever the case.
    pub fn has(&self, text: &str) -> bool {
        let text = text.trim().to_lowercase();
        let i = self.info;
        text.is_empty() || [i.name, i.decoder, i.make, i.encryption].iter().chain(i.aliases).any(|w| w.to_lowercase().contains(&text))
    }
}

/// Every protocol the registry reads, by name.
pub fn catalogue() -> Vec<Entry> {
    let reg = ProtocolRegistry::new();
    let read = reg.list_protocols();
    let mut all: Vec<Entry> = info::ALL
        .iter()
        .filter(|i| read.contains(&i.decoder))
        .filter_map(|&i| {
            let decoder = reg.get(i.decoder)?;
            let timing = decoder.timing();
            let names = (0..=255u8).filter_map(|code| Some((code, i.button_name(i.name, code)?)));
            Some(Entry {
                info: i,
                te_short: timing.te_short,
                te_long: timing.te_long,
                bits: timing.min_count_bit,
                frequencies: decoder.supported_frequencies().to_vec(),
                sends: decoder.supports_encoding(),
                check: info::has_checksum(i.name),
                buttons: names.filter(|(_, n)| !n.is_empty() && !matches!(*n, "Other" | "Unknown") && !n.contains(';')).collect(),
                page: page(i.name),
            })
        })
        .collect();
    all.sort_by_cached_key(|e| e.info.name.to_lowercase());
    all
}

/// It was ported from rtl_433: KAT only reads it.
pub fn is_from_rtl_433(decoder: &str) -> bool {
    RTL433_PORTS.contains(&decoder)
}

/// Names whose page is not called like them.
const PAGES: [(&str, &str); 30] = [
    ("Suzuki V0", "kia_v0"),
    ("Honda V0", "kia_v0"),
    ("MARELLI", "fiat_marelli"),
    ("KingGates Stylo4k", "kinggates_stylo_4k"),
    ("Security+ 2.0", "secplus_v2"),
    ("Security+ 1.0", "secplus_v1"),
    ("Telcoma/Cardin EDGE", "telcoma_edge"),
    ("Hormann HSM", "hormann"),
    ("iDo 117/111", "ido"),
    ("Cham_Code", "chamberlain_code"),
    ("Cham_Tristate", "chamberlain_code"),
    ("GateTX", "gate_tx"),
    ("LinearDelta3", "linear_delta3"),
    ("Honeywell Sec", "honeywell"),
    ("Honeywell", "honeywell_wdb"),
    ("SantaFe 13-16", "santa_fe"),
    ("Hitag2", "hitag2_rke"),
    ("Renault/xHorse V4", "renault_v4"),
    ("Fiat Ducato V0", "ducato_v0"),
    ("Renault 1-Button", "renault_one_button"),
    ("PSA 2-Button", "psa_two_button"),
    ("HondaV2&V3", "honda_v2_v3"),
    ("BMW/Mini V3", "bmw_v3"),
    ("CodeAlarm-FRDPC2002", "code_alarm_frdpc2002"),
    ("Chrysler-CarRemote", "chrysler_car_remote"),
    ("Audiovox-PROOE3B", "audiovox_pro_oe3b"),
    ("MIC6SC2-CarRemote", "mic6sc2"),
    ("RojaFlex-Remote", "rojaflex"),
    ("BMW Keyless Call", "keyless_call"),
    ("Ford Keyless Call", "keyless_call"),
];

/// The page about the protocol of this name in KAT's documentation (its file there, without `.md`).
pub fn page(name: &str) -> String {
    if let Some((_, page)) = PAGES.iter().find(|(n, _)| *n == name) {
        return page.to_string();
    }
    let mut out = String::new();
    for c in name.chars() {
        match c.to_ascii_lowercase() {
            c if c.is_ascii_alphanumeric() => out.push(c),
            _ if !out.ends_with('_') => out.push('_'),
            _ => {}
        }
    }
    out.trim_matches('_').to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_protocol_that_is_read_is_in_it() {
        let all = catalogue();
        let reg = ProtocolRegistry::new();
        for name in reg.list_protocols() {
            assert!(all.iter().any(|e| e.info.decoder == name), "{name}");
        }
        assert!(all.windows(2).all(|w| w[0].info.name.to_lowercase() <= w[1].info.name.to_lowercase()));
        for e in &all {
            assert!(e.te_short > 0 && e.te_long >= e.te_short && !e.frequencies.is_empty() || e.info.name == "MARELLI", "{e:?}");
            assert!(!e.page.is_empty() && e.page.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_'), "{e:?}");
        }
        let find = |name: &str| all.iter().find(|e| e.info.name == name).unwrap();
        let mazda = find("Mazda V2");
        assert!(mazda.check && mazda.sends && mazda.is_car() && mazda.has("mazda") && mazda.has("ROLLING") && !mazda.has("ford"));
        assert_eq!((mazda.page.as_str(), mazda.te_short, mazda.te_long, mazda.bits), ("mazda_v2", 500, 1000, 63));
        assert!(mazda.buttons.contains(&(0x04, "Lock")));
        assert!(!find("CAME").check && !find("CAME").is_car() && !find("Subaru V2").sends);
        assert_eq!(find("Security+ 2.0").url(), "https://kat.karazajac.io/secplus_v2.html");
        assert_eq!((find("GateTX").page.as_str(), find("Mazda V2").page.as_str()), ("gate_tx", "mazda_v2"));
        assert!(PAGES.iter().all(|(n, _)| info::ALL.iter().any(|i| i.name == *n)));
    }
}
