//! The key files in the user's folder, which KAT's programs share: what each is for, how a line of it is written, and how
//! much is in it. The keys themselves are not given out here.

use super::*;
use crate::protocols::{hitag2_keys, remote_tags};
use std::path::Path;

/// A file with keys of the user's own.
#[derive(Debug)]
pub struct KeyFile {
    pub file: &'static str,
    /// What it holds.
    pub what: &'static str,
    /// What KAT does with it.
    pub does: &'static str,
    /// How a line of it is written.
    pub line: &'static str,
    read: fn(&[u8]) -> Held,
}

impl KeyFile {
    /// Its keys are lines of text, and [`add`] can write another.
    pub fn has_lines(&self) -> bool {
        !self.file.ends_with(".bin")
    }

    /// Whether `line` is one it can hold.
    pub fn takes(&self, line: &str) -> bool {
        let held = (self.read)(line.trim().as_bytes());
        self.has_lines() && !line.trim().contains('\n') && held.keys == 1 && held.wrong.is_empty() && held.problem.is_none()
    }
}

/// Write one more line to a key file in `dir`, which only its owner can read. The error is for the person who adds it.
pub fn add(dir: &Path, file: &KeyFile, line: &str) -> Result<(), String> {
    use std::io::Write;
    let line = line.trim();
    if !file.takes(line) {
        return Err(format!("This is not a line for {}. It is written so: {}.", file.file, file.line));
    }
    let path = dir.join(file.file);
    let before = text(&std::fs::read(&path).unwrap_or_default());
    if before.lines().any(|l| l.trim() == line) {
        return Err("It is in the file already.".into());
    }
    let write = || -> std::io::Result<()> {
        std::fs::create_dir_all(dir)?;
        let mut f = open_key_file_append(&path)?;
        if before.is_empty() && file.file == USER_KEYSTORE_FILE {
            writeln!(f, "Filetype: Flipper SubGhz Keystore File\nVersion: 0\nEncryption: 0")?;
        } else if !before.is_empty() && !before.ends_with('\n') {
            writeln!(f)?;
        }
        writeln!(f, "{line}")
    };
    write().map_err(|e| format!("{} could not be written: {e}", path.display()))
}

/// What is in a key file.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Held {
    pub keys: usize,
    /// What the keys are called in the file, as far as it says so.
    pub names: Vec<String>,
    /// The lines (from 1) that cannot be read.
    pub wrong: Vec<usize>,
    /// Why nothing of it can be used.
    pub problem: Option<String>,
}

fn text(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).into_owned()
}

fn numbers(errors: Vec<(usize, String)>) -> Vec<usize> {
    errors.into_iter().map(|e| e.0).collect()
}

/// Lines with a number and more behind it, read one by one.
fn lines<T>(bytes: &[u8], line: impl Fn(&str) -> Option<T>, is_key: impl Fn(&T) -> bool) -> Held {
    let mut held = Held::default();
    for (i, l) in strip_bom(&text(bytes)).lines().enumerate().filter(|(_, l)| !l.trim().is_empty() && !l.trim().starts_with('#')) {
        match line(l) {
            Some(v) => held.keys += usize::from(is_key(&v)),
            None => held.wrong.push(i + 1),
        }
    }
    held
}

/// One table of 16 bytes.
fn table(bytes: &[u8]) -> Held {
    let (key, wrong) = parse_psa_bsi_key(&text(bytes));
    Held { keys: usize::from(key.is_some()), problem: key.is_none().then(|| "There is no key of 32 hex digits in it. KAT uses its own.".into()), wrong, ..Held::default() }
}

/// 32 bytes as they are.
fn raw(bytes: &[u8]) -> Held {
    let fits = bytes.len() == 32;
    Held { keys: usize::from(fits), problem: (!fits).then(|| format!("It has {} bytes instead of 32.", bytes.len())), ..Held::default() }
}

/// Every key file there can be, the most used first.
pub const FILES: [KeyFile; 12] = [
    KeyFile {
        file: USER_KEYSTORE_FILE,
        what: "KeeLoq keys of manufacturers",
        does: "Reads the number, the button and the counter of remotes whose maker's key KAT does not come with",
        line: "KEY:TYPE:NAME, as a Flipper has them: 16 hex digits, the learning type (1 simple, 2 normal, 6 to 8 magic serial), the maker",
        read: |b| match parse_user_keystore(&text(b)) {
            Ok((entries, errors)) => Held { keys: entries.len(), names: entries.into_iter().map(|e| e.0).collect(), wrong: numbers(errors), problem: None },
            Err(e) => Held { problem: Some(format!("{}{}.", e[..1].to_uppercase(), &e[1..])), ..Held::default() },
        },
    },
    KeyFile {
        file: hitag2_keys::FILE_NAME,
        what: "HiTag2 keys of remotes",
        does: "Checks the frames of Fiat V1, Renault V1 and Fiat V2 remotes, one key for each",
        line: "UID KEY EPOCH SEED: 8 and 12 hex digits, a number, and 8 hex digits; - for what is not known",
        read: |b| lines(b, hitag2_keys::parse_line, |(_, r)| r.key.is_some()),
    },
    KeyFile {
        file: JLR_KEYS_FILE,
        what: "Jaguar and Land Rover car keys",
        does: "Reads the button and the counter of the remotes that belong to the car (Ford V1, JLR)",
        line: "KEY:NAME: 32 hex digits, and a name if you like",
        read: |b| {
            let (keys, errors) = parse_jlr_keys(&text(b));
            Held { keys: keys.len(), names: keys.into_iter().map(|k| k.0).collect(), wrong: numbers(errors), problem: None }
        },
    },
    KeyFile {
        file: FAAC_SLH_SEEDS_FILE,
        what: "FAAC SLH seeds",
        does: "Reads the counter of FAAC SLH gate remotes",
        line: "SERIAL:SEED:NAME: up to 7 and up to 8 hex digits, and a name if you like",
        read: |b| {
            let (seeds, errors) = parse_faac_slh_seeds(&text(b));
            Held { keys: seeds.len(), names: seeds.into_iter().map(|s| format!("{:07X}", s.0)).collect(), wrong: numbers(errors), problem: None }
        },
    },
    KeyFile {
        file: AUDI_BCM2_KEYS_FILE,
        what: "Audi BCM2 car keys",
        does: "Checks the frames of the car's remotes (Audi V3)",
        line: "KEY VALUE ID ... : NAME: 32 hex digits, 8, and 8 for each remote",
        read: |b| {
            let (cars, errors) = parse_audi_bcm2_keys(&text(b));
            Held { keys: cars.len(), names: cars.into_iter().map(|c| c.name).collect(), wrong: numbers(errors), problem: None }
        },
    },
    KeyFile {
        file: BMW_CAS3_KEYS_FILE,
        what: "BMW and Mini CAS3 remotes",
        does: "Checks the frames of BMW/Mini V3 remotes",
        line: "ID UID KEY COUNTER NAME: 4, 8 and 12 hex digits, and a counter and a name if you like",
        read: |b| {
            let (fobs, errors) = parse_bmw_cas3_keys(&text(b));
            Held { keys: fobs.len(), names: fobs.into_iter().map(|f| f.name).collect(), wrong: numbers(errors), problem: None }
        },
    },
    KeyFile {
        file: BMW_CAS4_KEYS_FILE,
        what: "BMW CAS4 car keys",
        does: "Checks the frames of BMW remotes with a key of their own",
        line: "KEY NAME: 32 hex digits, or - and NUMBER=KEY for single remotes",
        read: |b| {
            let (cars, errors) = parse_bmw_cas4_keys(&text(b));
            Held { keys: cars.len(), names: cars.into_iter().map(|c| c.name).collect(), wrong: numbers(errors), problem: None }
        },
    },
    KeyFile {
        file: remote_tags::FILE_NAME,
        what: "Notes on single remotes",
        does: "Tells Nissan remotes from Fiat ones, which send the same frames",
        line: "UID TAG: 8 hex digits, and nissan",
        read: |b| lines(b, remote_tags::parse_line, |_| true),
    },
    KeyFile {
        file: "nice_flor_s.bin",
        what: "Nice FloR-S table",
        does: "Takes the place of the table KAT comes with",
        line: "32 bytes",
        read: raw,
    },
    KeyFile {
        file: "alutech_at_4n.bin",
        what: "Alutech AT-4N table",
        does: "Reads the number, the button and the counter of Alutech remotes",
        line: "32 bytes",
        read: raw,
    },
    KeyFile {
        file: PSA_BSI_KEY_FILE,
        what: "Peugeot and Citroën table, older remotes",
        does: "Takes the place of the table KAT comes with",
        line: "32 hex digits",
        read: table,
    },
    KeyFile {
        file: PSA_2BUTTON_KEY_FILE,
        what: "Peugeot and Citroën table, two buttons",
        does: "Takes the place of the table KAT comes with",
        line: "32 hex digits",
        read: table,
    },
];

/// What is in each key file of `dir`; None: there is no such file.
pub fn look(dir: &Path) -> Vec<(&'static KeyFile, Option<Held>)> {
    FILES.iter().map(|f| (f, std::fs::read(dir.join(f.file)).ok().map(|b| (f.read)(&b)))).collect()
}

/// Use the keys in `dir`: once, before anything is decoded. A line on each file that was there.
pub fn load(dir: &Path) -> Vec<String> {
    crate::storage::set_config_dir(dir.to_path_buf());
    crate::protocols::keys::load_keystore_from_embedded();
    [
        load_user_keystore(dir),
        hitag2_keys::load(dir),
        load_faac_slh_seeds(dir),
        load_jlr_keys(dir),
        load_audi_bcm2_keys(dir),
        load_bmw_cas3_keys(dir),
        load_bmw_cas4_keys(dir),
        load_psa_bsi_key(dir),
        load_psa_2button_key(dir),
        remote_tags::load(dir),
    ]
    .into_iter()
    .flatten()
    .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Made-up keys: how many there are, what they are called, and the lines that are wrong.
    #[test]
    fn what_is_in_key_files() {
        let dir = std::env::temp_dir().join(format!("kat-core-keys-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        assert!(look(&dir).iter().all(|(_, held)| held.is_none()));
        let key = "00112233445566778899AABBCCDDEEFF";
        let files: [(&str, Vec<u8>, usize, &[&str], &[usize], bool); 12] = [
            (USER_KEYSTORE_FILE, b"Filetype: Flipper SubGhz Keystore File\nVersion: 0\nEncryption: 0\n0011223344556677:1:Somebody\nnonsense\n8899AABBCCDDEEFF:6:BF_1234\n".to_vec(), 2, &["Somebody", "BF_1234"], &[5], false),
            (hitag2_keys::FILE_NAME, b"# UID KEY EPOCH SEED\n12345678 001122334455 3 -\n9ABCDEF0 - - 00000004\n1234\n".to_vec(), 1, &[], &[4], false),
            (JLR_KEYS_FILE, format!("\u{FEFF}# mine\n{key}:The Jaguar\n{key}\n").into_bytes(), 2, &["The Jaguar", ""], &[], false),
            (FAAC_SLH_SEEDS_FILE, b"1234567:89ABCDEF:Gate\nx\n".to_vec(), 1, &["1234567"], &[2], false),
            (AUDI_BCM2_KEYS_FILE, format!("{key} 11223344 55667788 : A4\n").into_bytes(), 1, &["A4"], &[], false),
            (BMW_CAS3_KEYS_FILE, b"ABCD 12345678 001122334455 the Mini\n".to_vec(), 1, &["the Mini"], &[], false),
            (BMW_CAS4_KEYS_FILE, format!("{key} F10\n- 1={key}\n-\n").into_bytes(), 2, &["F10", "car 2"], &[3], false),
            (remote_tags::FILE_NAME, b"12345678 nissan\n12345678 tractor\n".to_vec(), 1, &[], &[2], false),
            ("nice_flor_s.bin", vec![0; 32], 1, &[], &[], false),
            ("alutech_at_4n.bin", vec![0; 31], 0, &[], &[], true),
            (PSA_BSI_KEY_FILE, b"not a table\n".to_vec(), 0, &[], &[1], true),
            (PSA_2BUTTON_KEY_FILE, key.as_bytes().to_vec(), 1, &[], &[], false),
        ];
        for (name, bytes, ..) in &files {
            std::fs::write(dir.join(name), bytes).unwrap();
        }
        let found = look(&dir);
        for (name, _, keys, names, wrong, problem) in files {
            let held = found.iter().find(|(f, _)| f.file == name).and_then(|(_, h)| h.clone()).unwrap_or_else(|| panic!("{name}"));
            assert_eq!((held.keys, held.wrong.as_slice(), held.problem.is_some()), (keys, wrong, problem), "{name}: {held:?}");
            if name != JLR_KEYS_FILE {
                assert_eq!(held.names, names, "{name}");
            }
        }
        // One more line, if it is one.
        let of = |name: &str| FILES.iter().find(|f| f.file == name).unwrap();
        let keys = |name: &str| look(&dir).into_iter().find(|(f, _)| f.file == name).and_then(|(_, h)| h).map_or(0, |h| h.keys);
        assert!(add(&dir, of(JLR_KEYS_FILE), "0011").unwrap_err().contains("32 hex digits"));
        add(&dir, of(JLR_KEYS_FILE), " FFEEDDCCBBAA99887766554433221100:Another ").unwrap();
        assert_eq!((keys(JLR_KEYS_FILE), add(&dir, of(JLR_KEYS_FILE), "FFEEDDCCBBAA99887766554433221100:Another").is_err()), (3, true));
        assert!(!of("nice_flor_s.bin").takes("00") && !of(JLR_KEYS_FILE).takes("# a remark"));
        std::fs::remove_file(dir.join(USER_KEYSTORE_FILE)).unwrap();
        add(&dir, of(USER_KEYSTORE_FILE), "0011223344556677:1:Somebody").unwrap();
        assert_eq!((keys(USER_KEYSTORE_FILE), look(&dir)[0].1.as_ref().unwrap().wrong.len()), (1, 0));
        std::fs::write(dir.join(USER_KEYSTORE_FILE), "Encryption: 1\n").unwrap();
        assert!(look(&dir)[0].1.as_ref().unwrap().problem.as_ref().unwrap().starts_with("Encrypted keystore"));
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
