//! The size macOS's display is taken in on a PC with little RAM whose
//! integrated GPU draws.
//!
//! On 8 GB PCs with only built-in graphics, Setup stayed black and
//! WindowServer died with the GPU out of memory: florentinity_'s UHD
//! Graphics refused "color0=[Rgba16Float 3840x2160 ...]" on a 1920x1080
//! panel. macOS already draws such a panel at 1x (each DCP swap surface is
//! the panel's own size), so a 1x mode alone saves nothing: that texture is
//! Liquid Glass's blur target, which macOS makes at twice the screen's size
//! in each direction. Every full-screen buffer, that one among them, shrinks
//! only with the screen macOS is told of. On such a PC the display is taken
//! in a smaller size of the panel's shape ([`smaller`]), which the panel's
//! scaler fills (`--display-size`'s path), unless `--display-size` names a
//! size or `native`.
use alloc::{format, string::String};

use crate::host_memory::{LOW_MEMORY_FREE, low_memory};

/// The fewest pixels across and down a lowered size keeps: 1024x768, the
/// smallest screen macOS lays its windows out for. Lowered sizes are 768
/// tall but for narrow shapes; Setup has not been tried at that height.
pub const LEAST: (u32, u32) = (1024, 768);
/// The most pixels a lowered size has: 1440x900's, a 13-inch MacBook Air's
/// screen. A panel within it keeps its own size; its 2x blur target is
/// about 40 MB, where the 3840x2160 one that failed was 66 MB.
pub const MOST_PIXELS: u64 = 1440 * 900;
/// A lowered size is taken only where it has at most this percentage of
/// the panel's pixels: past it, the scaled picture is softer for little
/// memory back.
pub const MOST_PERCENT: u64 = 75;
/// Where the line tells a person to put `--display-size`.
const WHERE: &str = "to the line of the entry it starts in \\EFI\\stela\\choices.cfg (or to \
                     \\EFI\\stela\\stela.cfg without a menu)";

/// What the options say of the display's size.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Setting {
    /// No `--display-size`: lowered on its own where [`choose`] says so.
    Auto,
    /// `--display-size native`: the panel's own size, never lowered.
    Native,
    /// `--display-size WIDTHxHEIGHT`.
    Size((u32, u32)),
}

impl Setting {
    /// The setting of `--display-size`'s two option fields.
    pub fn of(size: Option<(u32, u32)>, native: bool) -> Self {
        match (size, native) {
            (Some(size), _) => Self::Size(size),
            (None, true) => Self::Native,
            (None, false) => Self::Auto,
        }
    }
}

/// Why the display keeps the panel's own size.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kept {
    /// `--display-size native`.
    Setting,
    /// The PC has at least [`LOW_MEMORY_FREE`] free.
    Memory,
    /// The GPU that draws has memory of its own.
    Discrete,
    /// No connected output listed a mode to size from.
    Unknown,
    /// The panel, of this size, has no smaller size worth taking
    /// ([`smaller`]).
    Small((u32, u32)),
}

/// The size the display is taken in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Choice {
    /// `--display-size WIDTHxHEIGHT`, the person's choice.
    Asked((u32, u32)),
    /// A smaller size of the `native` panel's shape, chosen for its RAM.
    Lowered {
        native: (u32, u32),
        size: (u32, u32),
    },
    /// The panel's own size.
    Kept(Kept),
}

impl Choice {
    /// The size to ask the display for, where one is asked.
    pub fn size(self) -> Option<(u32, u32)> {
        match self {
            Self::Asked(size) | Self::Lowered { size, .. } => Some(size),
            Self::Kept(_) => None,
        }
    }
}

fn pixels((width, height): (u32, u32)) -> u64 {
    u64::from(width) * u64::from(height)
}

/// `value` rounded to the nearest even number, up on a tie.
fn even(value: u64) -> u32 {
    u32::try_from((value + 1) & !1).unwrap_or(u32::MAX)
}

/// The size a `native` panel is lowered to, or `None` where it keeps its
/// own: one within [`MOST_PIXELS`] and at least [`LEAST`] each way, of the
/// panel's shape. The panel's size halved or thirded where that is such a
/// size, so each picture pixel fills whole panel pixels (2560x1600 runs
/// 1280x800); else the shape's size [`LEAST`] tall, or as tall as keeps it
/// [`LEAST`] wide (1920x1080 runs 1366x768). None where the panel is within
/// [`MOST_PIXELS`] already, or the size would keep more than
/// [`MOST_PERCENT`] of its pixels.
pub fn smaller(native: (u32, u32)) -> Option<(u32, u32)> {
    let (width, height) = native;
    if width == 0 || height == 0 || pixels(native) <= MOST_PIXELS {
        return None;
    }
    let fits = |size: (u32, u32)| {
        size.0 >= LEAST.0
            && size.1 >= LEAST.1
            && pixels(size) <= MOST_PIXELS
            && size.0.is_multiple_of(2)
            && size.1.is_multiple_of(2)
    };
    let whole = (2..=3)
        .filter(|&by| width.is_multiple_of(by) && height.is_multiple_of(by))
        .map(|by| (width / by, height / by))
        .find(|&size| fits(size));
    let size = whole.unwrap_or_else(|| {
        let (w, h) = (u64::from(width), u64::from(height));
        // As tall as LEAST, or taller where the shape is narrower than 4:3.
        let tall = u64::from(LEAST.1).max((u64::from(LEAST.0) * h).div_ceil(w));
        let tall = even(tall);
        (even(w * u64::from(tall) / h), tall)
    });
    let percent = pixels(size) * 100 / pixels(native);
    (size.0 < width && size.1 < height && percent <= MOST_PERCENT).then_some(size)
}

/// The display's size for `setting`, on a PC with `free` bytes of RAM free
/// (`HOST MEMORY free=`) whose GPU that draws is integrated where
/// `integrated`, its first output's panel `native` in size where one is
/// connected. The person's `--display-size` always wins. Else the size is
/// lowered only on the low-memory profile ([`low_memory`], 8 GB PCs) with
/// an integrated GPU drawing in its share of that RAM.
pub fn choose(setting: Setting, free: u64, integrated: bool, native: Option<(u32, u32)>) -> Choice {
    match setting {
        Setting::Size(size) => return Choice::Asked(size),
        Setting::Native => return Choice::Kept(Kept::Setting),
        Setting::Auto => {}
    }
    if !low_memory(free) {
        return Choice::Kept(Kept::Memory);
    }
    if !integrated {
        return Choice::Kept(Kept::Discrete);
    }
    let Some(native) = native else {
        return Choice::Kept(Kept::Unknown);
    };
    match smaller(native) {
        Some(size) => Choice::Lowered { native, size },
        None => Choice::Kept(Kept::Small(native)),
    }
}

/// The boot log's `DISPLAY SIZE` words for `choice` on a PC with `free`
/// bytes free, whose display then runs `shown`: what was chosen, why, and
/// how to change it. None for [`Choice::Asked`], which its own line
/// reports.
pub fn describe(choice: Choice, free: u64, shown: (u32, u32)) -> Option<String> {
    let mib = |bytes: u64| bytes >> 20;
    let kept = |why: String| {
        format!(
            "DISPLAY SIZE {}x{}, no smaller size chosen: {why}",
            shown.0, shown.1
        )
    };
    Some(match choice {
        Choice::Asked(_) => return None,
        Choice::Lowered { native, size } if shown == size => format!(
            "DISPLAY SIZE {}x{} in place of the panel's {}x{}, chosen on its own: this PC has \
             {}M of RAM free, under the {}M of an 8 GB PC, and its integrated GPU draws in a \
             share of that RAM, which macOS's full-screen buffers ran out on 8 GB PCs (the \
             blur macOS makes at twice the screen's size, 3840x2160 on a 1920x1080 panel). \
             The panel's scaler fills it with the picture, each full-screen buffer {}% of the \
             native size's; text is softer. Add `--display-size native` {WHERE} to keep the \
             panel's own size, or `--display-size WIDTHxHEIGHT` for another",
            size.0,
            size.1,
            native.0,
            native.1,
            mib(free),
            mib(LOW_MEMORY_FREE),
            pixels(size) * 100 / pixels(native).max(1),
        ),
        Choice::Lowered { native, size } => format!(
            "DISPLAY SIZE {}x{} was chosen on its own in place of the panel's {}x{} for this \
             PC's {}M of RAM free and its integrated GPU, but no output lists that size or can \
             scale to it, so it runs {}x{}. `--display-size WIDTHxHEIGHT` {WHERE} picks a \
             size an output lists, `--display-size native` stops the choice",
            size.0,
            size.1,
            native.0,
            native.1,
            mib(free),
            shown.0,
            shown.1,
        ),
        Choice::Kept(Kept::Setting) => kept(format!(
            "`--display-size native` keeps it, and no smaller size is chosen for the PC's RAM \
             ({}M free)",
            mib(free)
        )),
        Choice::Kept(Kept::Memory) => kept(format!(
            "{}M of RAM free, at least the {}M under which a smaller size is chosen for an \
             integrated GPU",
            mib(free),
            mib(LOW_MEMORY_FREE)
        )),
        Choice::Kept(Kept::Discrete) => kept(format!(
            "{}M of RAM free, but the GPU that draws has memory of its own, so macOS's buffers \
             do not take the PC's RAM",
            mib(free)
        )),
        Choice::Kept(Kept::Unknown) => kept(String::from(
            "no connected output listed a mode to choose a smaller size from",
        )),
        Choice::Kept(Kept::Small(native)) => kept(format!(
            "{}M of RAM free with an integrated GPU, but the {}x{} panel has at most 1440x900's \
             pixels already, or no smaller size of its shape at least {}x{} saves a quarter of \
             them. `--display-size WIDTHxHEIGHT` {WHERE} lowers it",
            mib(free),
            native.0,
            native.1,
            LEAST.0,
            LEAST.1,
        )),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const MIB: u64 = 1 << 20;
    /// florentinity_'s 8 GB Lenovo V15 G5 (`HOST MEMORY free=7136M`).
    const EIGHT_GB: u64 = 7136 * MIB;
    /// A 16 GB PC's 14.5 GiB free.
    const SIXTEEN_GB: u64 = 14848 * MIB;

    fn same_shape(a: (u32, u32), b: (u32, u32)) -> bool {
        let across = u64::from(a.0) * u64::from(b.1);
        let down = u64::from(a.1) * u64::from(b.0);
        across.abs_diff(down) * 100 <= down
    }

    #[test]
    fn panels_get_a_smaller_size_of_their_shape() {
        for (native, lowered) in [
            // The 8 GB testers' 1080p laptop panels.
            ((1920, 1080), Some((1366, 768))),
            ((1920, 1200), Some((1228, 768))),
            ((2560, 1440), Some((1366, 768))),
            ((3840, 2160), Some((1366, 768))),
            ((1600, 900), Some((1366, 768))),
            // Halved where that is within the pixels: crisp.
            ((2560, 1600), Some((1280, 800))),
            ((2880, 1800), Some((1440, 900))),
            // volshebnuk's 3K panel: half is past the pixels, so 768 tall.
            ((3120, 2080), Some((1152, 768))),
            ((2256, 1504), Some((1152, 768))),
            // Small panels keep theirs.
            ((1366, 768), None),
            ((1440, 900), None),
            ((1280, 800), None),
            ((1024, 768), None),
            ((0, 0), None),
        ] {
            assert_eq!(smaller(native), lowered, "{native:?}");
        }
    }

    #[test]
    fn every_smaller_size_keeps_the_shape_and_the_bounds() {
        let mut checked = 0;
        for width in (800..=5120).step_by(16) {
            for height in (600..=2880).step_by(8) {
                let Some(size) = smaller((width, height)) else {
                    continue;
                };
                checked += 1;
                assert!(
                    same_shape(size, (width, height)),
                    "{width}x{height} {size:?}"
                );
                assert!(
                    size.0 >= LEAST.0 && size.1 >= LEAST.1,
                    "{width}x{height} {size:?}"
                );
                assert!(
                    size.0 < width && size.1 < height,
                    "{width}x{height} {size:?}"
                );
                assert_eq!(
                    (size.0 % 2, size.1 % 2),
                    (0, 0),
                    "{width}x{height} {size:?}"
                );
                let percent = pixels(size) * 100 / pixels((width, height));
                assert!(percent <= MOST_PERCENT, "{width}x{height} {size:?}");
                // Past the pixels only where LEAST makes it so (very wide
                // or very tall shapes).
                assert!(
                    pixels(size) <= MOST_PIXELS || size.0 <= LEAST.0 + 2 || size.1 <= LEAST.1 + 2,
                    "{width}x{height} {size:?}"
                );
            }
        }
        assert!(checked > 1000);
    }

    #[test]
    fn only_an_8_gb_pc_whose_integrated_gpu_draws_is_lowered() {
        let panel = Some((1920, 1080));
        assert_eq!(
            choose(Setting::Auto, EIGHT_GB, true, panel),
            Choice::Lowered {
                native: (1920, 1080),
                size: (1366, 768)
            }
        );
        // The low-memory profile's own figure decides.
        assert!(matches!(
            choose(Setting::Auto, LOW_MEMORY_FREE - 1, true, panel),
            Choice::Lowered { .. }
        ));
        assert_eq!(
            choose(Setting::Auto, LOW_MEMORY_FREE, true, panel),
            Choice::Kept(Kept::Memory)
        );
        assert_eq!(
            choose(Setting::Auto, SIXTEEN_GB, true, Some((3120, 2080))),
            Choice::Kept(Kept::Memory)
        );
        // exbms: 8 GB, but an Arc B580 draws.
        assert_eq!(
            choose(Setting::Auto, EIGHT_GB, false, panel),
            Choice::Kept(Kept::Discrete)
        );
        assert_eq!(
            choose(Setting::Auto, EIGHT_GB, true, None),
            Choice::Kept(Kept::Unknown)
        );
        assert_eq!(
            choose(Setting::Auto, EIGHT_GB, true, Some((1366, 768))),
            Choice::Kept(Kept::Small((1366, 768)))
        );
    }

    #[test]
    fn the_persons_display_size_always_wins() {
        for (free, integrated) in [(EIGHT_GB, true), (EIGHT_GB, false), (SIXTEEN_GB, true)] {
            let panel = Some((1920, 1080));
            assert_eq!(
                choose(Setting::Size((1600, 900)), free, integrated, panel),
                Choice::Asked((1600, 900))
            );
            // Even a size larger than the automatic one.
            assert_eq!(
                choose(Setting::Size((1920, 1080)), free, integrated, panel),
                Choice::Asked((1920, 1080))
            );
            assert_eq!(
                choose(Setting::Native, free, integrated, panel),
                Choice::Kept(Kept::Setting)
            );
        }
        assert_eq!(Choice::Asked((800, 600)).size(), Some((800, 600)));
        assert_eq!(Choice::Kept(Kept::Setting).size(), None);
    }

    #[test]
    fn the_setting_follows_the_options() {
        assert_eq!(Setting::of(None, false), Setting::Auto);
        assert_eq!(Setting::of(None, true), Setting::Native);
        assert_eq!(Setting::of(Some((1, 2)), false), Setting::Size((1, 2)));
        assert_eq!(Setting::of(Some((1, 2)), true), Setting::Size((1, 2)));
    }

    #[test]
    fn the_line_says_what_was_chosen_why_and_how_to_change_it() {
        let lowered = choose(Setting::Auto, EIGHT_GB, true, Some((1920, 1080)));
        let line = describe(lowered, EIGHT_GB, (1366, 768)).unwrap();
        assert!(line.starts_with("DISPLAY SIZE 1366x768 in place of the panel's 1920x1080"));
        assert!(line.contains("7136M of RAM free, under the 10240M"));
        assert!(line.contains("integrated GPU"));
        assert!(line.contains("50% of the native size's"));
        assert!(line.contains("`--display-size native`"));
        assert!(line.contains("choices.cfg"));

        // The panel could not run it.
        let line = describe(lowered, EIGHT_GB, (1920, 1080)).unwrap();
        assert!(
            line.contains("no output lists that size or can scale to it, so it runs 1920x1080")
        );

        let line = describe(Choice::Kept(Kept::Setting), EIGHT_GB, (1920, 1080)).unwrap();
        assert!(line.starts_with(
            "DISPLAY SIZE 1920x1080, no smaller size chosen: `--display-size native`"
        ));
        let line = describe(Choice::Kept(Kept::Memory), SIXTEEN_GB, (3120, 2080)).unwrap();
        assert!(line.contains("14848M of RAM free, at least the 10240M"));
        let line = describe(Choice::Kept(Kept::Discrete), EIGHT_GB, (1920, 1080)).unwrap();
        assert!(line.contains("memory of its own"));
        let line = describe(
            Choice::Kept(Kept::Small((1366, 768))),
            EIGHT_GB,
            (1366, 768),
        )
        .unwrap();
        assert!(line.contains("1366x768 panel has at most 1440x900's pixels"));
        assert!(describe(Choice::Kept(Kept::Unknown), EIGHT_GB, (1024, 768)).is_some());
        assert_eq!(
            describe(Choice::Asked((800, 600)), EIGHT_GB, (800, 600)),
            None
        );
    }
}
