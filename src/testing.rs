//! What the tests of the programs built on the core need (feature `testing`): the pinned lists of what
//! every recording decodes to. The test helpers of single modules stand in those modules.

/// `testdata/imports_decodes.txt`: every frame read from the recordings of KAT-Recordings.
pub const IMPORTS_DECODES: &str = include_str!("../testdata/imports_decodes.txt");
/// `testdata/imports_more_decodes.txt`: the same for its `more/` folders.
pub const IMPORTS_MORE_DECODES: &str = include_str!("../testdata/imports_more_decodes.txt");
