//! `--intel-gpu-driver auto|i915|xe` (`options::INTEL_GPU_DRIVER`): which
//! of Linux's two Intel drivers is offered an Intel GPU both of them take.
//!
//! Upstream Linux binds Skylake to Meteor Lake, DG1 and DG2 to i915 by
//! default, and xe takes Tiger Lake to Meteor Lake and DG2 only by its force
//! probe, which marks it experimental there. `auto`, the default, is that
//! choice, and `i915` asks for it by name. `xe` has xe drive such a GPU in
//! place of i915, for a tester whose GPU misbehaves under i915: i915 is told
//! to leave the device (`i915.force_probe=!<id>`, which `i915_pci_probe`
//! refuses before anything else), and xe, which this image force-probes on
//! every device of its table, binds it. A GPU xe does not take (Ice Lake and
//! older) stays i915's.

/// The hand-written `--intel-gpu-driver` choice.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Choice {
    /// Upstream Linux's default: i915 where its table holds the GPU, xe
    /// elsewhere and where i915's probe fails.
    #[default]
    Auto,
    /// i915, as `auto` chooses it.
    I915,
    /// xe in place of i915 where xe takes the GPU.
    Xe,
}

impl Choice {
    const NAMES: [(&'static str, Self); 3] =
        [("auto", Self::Auto), ("i915", Self::I915), ("xe", Self::Xe)];

    pub fn parse(word: &str) -> Option<Self> {
        Self::NAMES
            .iter()
            .find(|(name, _)| *name == word)
            .map(|(_, choice)| *choice)
    }

    pub fn name(self) -> &'static str {
        Self::NAMES
            .iter()
            .find(|(_, choice)| *choice == self)
            .map_or("auto", |(name, _)| name)
    }
}

/// Whether xe drives a GPU in place of i915: `choice` is `xe`, i915's table
/// would have i915 bind it (`i915_takes`) and xe takes it (`xe_takes`).
pub fn xe_in_place_of_i915(choice: Choice, i915_takes: bool, xe_takes: bool) -> bool {
    choice == Choice::Xe && i915_takes && xe_takes
}

/// The boot log's line for a GPU at `address` of `platform` that i915
/// would drive when the choice is `xe`: whether xe drives it in its place
/// (`xe_takes`), and so that the log shows the boot ran an experiment.
pub fn line(address: &str, platform: &str, device: u16, xe_takes: bool) -> alloc::string::String {
    if xe_takes {
        alloc::format!(
            "GPU {address}: EXPERIMENTAL --intel-gpu-driver xe: xe drives {platform} in place \
             of i915 (i915.force_probe=!{device:04x}); upstream Linux calls xe experimental on \
             it. Remove the option to go back to i915\n"
        )
    } else {
        alloc::format!(
            "GPU {address}: --intel-gpu-driver xe: xe does not take {platform}, so i915 drives \
             it as without the option\n"
        )
    }
}

/// An Intel GPU whose probe under i915 the boot before this one waited for
/// and never saw finish ([`hung_i915_probe`]).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HungProbe {
    /// The GPU's PCI address, as the log names it.
    pub address: alloc::string::String,
    /// How long the log shows the start waiting for the probe.
    pub waited_ms: u64,
}

/// The line the start writes before each report of a probe it waits for.
const PROBE_WAIT: &str = "GPU START waiting for the GPU's probe: ";

/// The text after a log line's `[ seconds] ` stamp.
fn body(line: &str) -> &str {
    line.strip_prefix('[')
        .and_then(|rest| rest.split_once("] "))
        .map_or(line, |(_, body)| body)
}

/// What the boot before this one, `previous` (its lines from its marker
/// on, or as many of its newest lines as were read), shows of an Intel GPU
/// that i915 was offered and whose probe never finished: the start waited
/// for the probe at least once ([`PROBE_WAIT`], every 2 s), the last line
/// Linux wrote before that wait was i915's for that GPU, and no driver
/// bound it later. Whether the PC then reset in the hang (cjcdzsc2007's
/// Arrow Lake on battery, boots 6 and 8) or the start gave up after its
/// 60 s (boot 5), the probe holds the GPU and Linux's i915 for the boot, so
/// xe cannot bind it in the same boot. `None` for any other boot.
pub fn hung_i915_probe(previous: &str) -> Option<HungProbe> {
    let lines: alloc::vec::Vec<&str> = previous.lines().collect();
    // The GPU i915 was offered: `GPU <address>: i915 is offered <platform>
    // first, ...`.
    let offered = lines.iter().rev().find_map(|line| {
        let rest = body(line).strip_prefix("GPU ")?;
        let (address, rest) = rest.split_once(": ")?;
        rest.starts_with("i915 is offered ").then_some(address)
    })?;
    let first_wait = lines
        .iter()
        .position(|line| body(line).starts_with(PROBE_WAIT))?;
    // Linux's last line before the wait is i915's, for that GPU: the probe
    // that hung was this GPU's, not another GPU's driver's.
    let linux = lines[..first_wait]
        .iter()
        .rev()
        .map(|line| body(line))
        .find(|body| body.starts_with("LINUX <"))?;
    if !linux.contains(&alloc::format!("i915 {offered}:")) {
        return None;
    }
    let after = &lines[first_wait..];
    if after.iter().any(|line| {
        let body = body(line);
        body.ends_with(": i915 bound it") || body.ends_with(": xe bound it")
    }) {
        return None;
    }
    let waited_ms = after
        .iter()
        .filter_map(|line| body(line).strip_prefix(PROBE_WAIT))
        .filter_map(|rest| rest.split_once(" ms")?.0.parse::<u64>().ok())
        .max()?;
    Some(HungProbe {
        address: alloc::string::String::from(offered),
        waited_ms,
    })
}

/// Whether this boot has xe drive the GPUs both drivers take because the
/// boot before hung in i915's probe ([`fallback_line`]), set by the boot
/// before any GPU is claimed.
static XE_AFTER_HUNG_PROBE: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

/// Record that xe drives in place of i915 this boot because of `hung`.
pub fn set_xe_after_hung_probe(on: bool) {
    XE_AFTER_HUNG_PROBE.store(on, core::sync::atomic::Ordering::Relaxed);
}

/// Whether xe drives in place of i915 this boot because the boot before
/// hung in i915's probe, not because `--intel-gpu-driver xe` asked.
pub fn xe_after_hung_probe() -> bool {
    XE_AFTER_HUNG_PROBE.load(core::sync::atomic::Ordering::Relaxed)
}

/// What the choice does with a probe the boot before hung in: `auto` has xe
/// drive the GPU this boot, as Linux binds xe where i915's probe fails;
/// `i915`, asked for by name, keeps i915; `xe` already has xe.
pub fn after_hung_probe(choice: Choice, hung: Option<&HungProbe>) -> bool {
    choice == Choice::Auto && hung.is_some()
}

/// The boot log's line for the boot that follows a hung i915 probe, as the
/// choice `choice` decides it ([`after_hung_probe`]).
pub fn fallback_line(choice: Choice, hung: &HungProbe) -> alloc::string::String {
    let address = &hung.address;
    let seconds = hung.waited_ms / 1000;
    match choice {
        Choice::Auto => alloc::format!(
            "GPU FALLBACK the last start's i915 probe of the GPU at {address} never finished (the \
             log shows {seconds} s of waiting and no driver bound it): this start has xe drive it \
             in place of i915, as Linux binds xe where i915's probe fails. Only this start: to \
             keep xe, add --intel-gpu-driver xe to the line of the entry in \
             \\EFI\\stela\\choices.cfg (or to stela.cfg without a menu)\n"
        ),
        Choice::I915 => alloc::format!(
            "GPU FALLBACK the last start's i915 probe of the GPU at {address} never finished \
             ({seconds} s of waiting): i915 stays, as --intel-gpu-driver i915 asks; \
             --intel-gpu-driver xe has xe drive it\n"
        ),
        Choice::Xe => alloc::format!(
            "GPU FALLBACK the last start's i915 probe of the GPU at {address} never finished \
             ({seconds} s of waiting): xe drives it, as --intel-gpu-driver xe asks\n"
        ),
    }
}

/// The line the claim writes for a GPU xe drives in place of i915 after a
/// hung probe ([`xe_after_hung_probe`]), in place of [`line`]'s.
pub fn hung_probe_line(
    address: &str,
    platform: &str,
    device: u16,
    xe_takes: bool,
) -> alloc::string::String {
    if xe_takes {
        alloc::format!(
            "GPU {address}: xe drives {platform} in place of i915 (i915.force_probe=!{device:04x}) \
             this start, because the last start's i915 probe never finished; upstream Linux \
             calls xe experimental on it\n"
        )
    } else {
        alloc::format!(
            "GPU {address}: the last start's i915 probe never finished, but xe does not take \
             {platform}, so i915 drives it again\n"
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_choice_parses_and_names_itself() {
        for (word, choice) in [
            ("auto", Choice::Auto),
            ("i915", Choice::I915),
            ("xe", Choice::Xe),
        ] {
            assert_eq!(Choice::parse(word), Some(choice));
            assert_eq!(choice.name(), word);
        }
        for word in ["", "XE", "I915", "xe ", "nouveau", "on"] {
            assert_eq!(Choice::parse(word), None, "{word:?}");
        }
        assert_eq!(Choice::default(), Choice::Auto);
    }

    #[test]
    fn only_xe_on_a_gpu_both_take_moves_it_to_xe() {
        for choice in [Choice::Auto, Choice::I915, Choice::Xe] {
            for i915 in [false, true] {
                for xe in [false, true] {
                    assert_eq!(
                        xe_in_place_of_i915(choice, i915, xe),
                        choice == Choice::Xe && i915 && xe,
                        "{choice:?} {i915} {xe}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_line_says_experimental_and_how_to_go_back() {
        let moved = line("0000:00:02.0", "Meteor Lake", 0x7d55, true);
        assert!(moved.contains("EXPERIMENTAL"), "{moved}");
        assert!(moved.contains("i915.force_probe=!7d55"), "{moved}");
        assert!(moved.contains("Remove the option"), "{moved}");
        let kept = line("0000:00:02.0", "ICELAKE", 0x8a56, false);
        assert!(kept.contains("i915 drives it"), "{kept}");
        assert!(!kept.contains("EXPERIMENTAL"), "{kept}");
    }

    /// cjcdzsc2007's Arrow Lake on battery (boot 6 of his boot.log): GT0
    /// came up, then the start waited for the probe until the PC reset.
    const HUNG: &str = "\
[   28.094] LAPTOP detected (FADT mobile, battery, lid): battery on
[   28.122] STEP Starting the GPU t=28.122
[   28.134] GPU 0000:00:02.0: i915 is offered Meteor Lake or Arrow Lake first, as upstream Linux binds it to i915; xe binds it if i915's probe fails
[   28.247] LINUX <6> i915 0000:00:02.0: [drm] GT0: GUC: RC enabled
[   28.250] LINUX <5> i915 0000:00:02.0: [drm] request a:2 on ccs'0 completed, retired 0 ms after its emission
[   30.176] GPU START waiting for the GPU's probe: 2000 ms by the counter, 2000 ms by Linux's clock, 2494 steps
[   32.176] GPU START waiting for the GPU's probe: 4000 ms by the counter, 4000 ms by Linux's clock, 4485 steps
[   66.176] GPU START waiting for the GPU's probe: 38000 ms by the counter, 38000 ms by Linux's clock, 38328 steps
";

    #[test]
    fn a_probe_the_last_boot_waited_for_and_no_driver_bound_is_found() {
        assert_eq!(
            hung_i915_probe(HUNG),
            Some(HungProbe {
                address: "0000:00:02.0".into(),
                waited_ms: 38000
            })
        );
        // The start that gave up after 60 s and went on (boot 5).
        let gave_up = alloc::format!(
            "{HUNG}[   86.295] STEP w Starting the GPU (could not start: GPU startup exceeded \
             its deadline) ms=60022\n[   96.311] INPUT host device i8042 PS/2\n"
        );
        assert!(hung_i915_probe(&gave_up).is_some());
    }

    #[test]
    fn a_probe_that_finished_or_was_another_drivers_is_not_a_hung_i915_probe() {
        // It bound after a slow wait.
        let bound = alloc::format!("{HUNG}[   67.000] GPU 0000:00:02.0: i915 bound it\n");
        assert_eq!(hung_i915_probe(&bound), None);
        // No wait at all: the AC boot.
        let quick = "\
[  119.190] GPU 0000:00:02.0: i915 is offered Meteor Lake or Arrow Lake first, as upstream Linux binds it to i915; xe binds it if i915's probe fails
[  119.357] LINUX <6> i915 0000:00:02.0: [drm] GT1: GUC: RC enabled
[  119.732] GPU 0000:00:02.0: i915 bound it
";
        assert_eq!(hung_i915_probe(quick), None);
        // The wait followed another driver's lines: a discrete GPU's probe.
        let other = HUNG.replace(
            "[   28.250] LINUX <5> i915 0000:00:02.0: [drm] request",
            "[   28.250] LINUX <6> nouveau 0000:01:00.0: request",
        );
        assert_eq!(hung_i915_probe(&other), None);
        // xe drove it (no i915 offer line).
        let xe = HUNG.replace("i915 is offered", "xe binds");
        assert_eq!(hung_i915_probe(&xe), None);
        assert_eq!(hung_i915_probe(""), None);
    }

    #[test]
    fn auto_alone_moves_the_next_start_to_xe_and_every_choice_says_so() {
        let hung = hung_i915_probe(HUNG).unwrap();
        assert!(after_hung_probe(Choice::Auto, Some(&hung)));
        assert!(!after_hung_probe(Choice::I915, Some(&hung)));
        assert!(!after_hung_probe(Choice::Xe, Some(&hung)));
        assert!(!after_hung_probe(Choice::Auto, None));
        let auto = fallback_line(Choice::Auto, &hung);
        assert!(auto.starts_with("GPU FALLBACK"), "{auto}");
        assert!(auto.contains("38 s"), "{auto}");
        assert!(auto.contains("xe drive it"), "{auto}");
        assert!(auto.contains("--intel-gpu-driver xe"), "{auto}");
        assert!(fallback_line(Choice::I915, &hung).contains("i915 stays"));
        assert!(fallback_line(Choice::Xe, &hung).contains("xe drives it"));
        let claim = hung_probe_line("0000:00:02.0", "Arrow Lake", 0x7d51, true);
        assert!(claim.contains("i915.force_probe=!7d51"), "{claim}");
        assert!(!claim.contains("Remove the option"), "{claim}");
        assert!(
            hung_probe_line("0000:00:02.0", "ICELAKE", 0x8a56, false).contains("i915 drives it")
        );
    }
}
