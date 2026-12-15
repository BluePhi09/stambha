//! A Broadcom BCM4350 (PCI 14e4:43a3, the Dell DW1820A among others) as a
//! FullMAC station kept connected to the `--wifi` network, experimental: no
//! such card has run here yet.
//!
//! The function is claimed as the other Wi-Fi functions are
//! ([`super::claim_quiesced`]: a Function Level or Secondary Bus Reset
//! before Bus Master), then BAR0 (the 32 KiB register window) and BAR2 (the
//! chip's memory, brcmfmac's "BAR1") are mapped uncached, memory decoding
//! and Bus Master are turned on with every interrupt off (the station is
//! polled), and brcmfmac's bring-up runs: the chip recognised and reset
//! ([`station::attach`]), its image picked by its revision
//! ([`broadcom::Chip::firmware`]), the image downloaded and the firmware's
//! rings and interface set up ([`FullMac::start_reporting`]), all with
//! Linux's 2 s ioctl wait. The keeper ([`Station`]) then runs its commands
//! with every radio's 200 ms bound.
use super::super::{Error, NativeServices, ServiceError};
use super::{Claimed, Failure, Located, claim_quiesced, keep_error, map, unmastered, wifi_claim};
use crate::{
    Clock,
    bus::{
        dma::{DomainAllocator, memory::PageSource},
        mmio::{Mmio, owned::Mapping},
        pci::{
            Address, ConfigSpace, Function, owned::OwnedConfig, requester::preparation::Attachment,
        },
    },
    firmware::{Requirement, Target},
    net::wifi::{
        broadcom::{
            self,
            keeper::Station,
            pcie::{self, Pcie},
            station::{self, FullMac},
        },
        network::Network,
    },
};
use alloc::{boxed::Box, format, rc::Rc, string::String, sync::Arc, vec::Vec};
use core::{any::Any, cell::RefCell, fmt};
use stela_driver_base::entropy::Entropy;

/// `BRCMF_PCIE_FW_UP_TIMEOUT`'s sibling for commands at bring-up: Linux
/// waits up to 2 s for each ioctl (`MSGBUF_IOCTL_RESP_TIMEOUT`).
const BRING_UP_COMMAND_US: u64 = 2_000_000;

/// What the station's claim keeps for the rest of the boot: its function,
/// BAR0's and BAR2's mappings, and the binding of its own domain.
pub type Custody = (RefCell<Function<OwnedConfig>>, Mapping, Mapping, Attachment);

/// The chip as the bring-up sees it: config space through the claimed
/// function, BAR0 and BAR2 through their uncached mappings.
pub struct Io {
    custody: Rc<Custody>,
    regs: Mmio,
    tcm: Mmio,
    clock: Clock,
}

impl Io {
    fn reg(&self, offset: u32, width: usize) -> Result<usize, pcie::Error> {
        let at = offset as usize;
        if at
            .checked_add(width)
            .is_some_and(|end| end <= self.regs.len())
        {
            Ok(at)
        } else {
            Err(pcie::Error::Access {
                what: "BAR0",
                offset,
            })
        }
    }

    fn mem(&self, offset: u32, width: usize) -> Result<usize, pcie::Error> {
        let at = offset as usize;
        if at
            .checked_add(width)
            .is_some_and(|end| end <= self.tcm.len())
        {
            Ok(at)
        } else {
            Err(pcie::Error::Access {
                what: "BAR2 (TCM)",
                offset,
            })
        }
    }
}

impl Pcie for Io {
    fn config_read32(&mut self, offset: u16) -> Result<u32, pcie::Error> {
        self.custody
            .0
            .borrow_mut()
            .config()
            .read32(offset)
            .map_err(|_| pcie::Error::Access {
                what: "config space",
                offset: u32::from(offset),
            })
    }
    fn config_write32(&mut self, offset: u16, value: u32) -> Result<(), pcie::Error> {
        self.custody
            .0
            .borrow_mut()
            .config()
            .write32(offset, value)
            .map_err(|_| pcie::Error::Access {
                what: "config space",
                offset: u32::from(offset),
            })
    }
    fn reg_read32(&mut self, offset: u32) -> Result<u32, pcie::Error> {
        let at = self.reg(offset, 4)?;
        Ok(self.regs.read32(at))
    }
    fn reg_write32(&mut self, offset: u32, value: u32) -> Result<(), pcie::Error> {
        let at = self.reg(offset, 4)?;
        self.regs.write32(at, value);
        Ok(())
    }
    fn tcm_read8(&mut self, offset: u32) -> Result<u8, pcie::Error> {
        let at = self.mem(offset, 1)?;
        Ok(self.tcm.read8(at))
    }
    fn tcm_read16(&mut self, offset: u32) -> Result<u16, pcie::Error> {
        let at = self.mem(offset, 2)?;
        Ok(self.tcm.read16(at))
    }
    fn tcm_read32(&mut self, offset: u32) -> Result<u32, pcie::Error> {
        let at = self.mem(offset, 4)?;
        Ok(self.tcm.read32(at))
    }
    fn tcm_write16(&mut self, offset: u32, value: u16) -> Result<(), pcie::Error> {
        let at = self.mem(offset, 2)?;
        self.tcm.write16(at, value);
        Ok(())
    }
    fn tcm_write32(&mut self, offset: u32, value: u32) -> Result<(), pcie::Error> {
        let at = self.mem(offset, 4)?;
        self.tcm.write32(at, value);
        Ok(())
    }
    fn tcm_write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), pcie::Error> {
        let at = self.mem(offset, bytes.len())?;
        copy_in(&self.tcm, at, bytes);
        Ok(())
    }
    fn tcm_read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), pcie::Error> {
        let at = self.mem(offset, bytes.len())?;
        copy_out(&self.tcm, at, bytes);
        Ok(())
    }
    fn delay_us(&mut self, us: u64) {
        self.clock.delay(us);
    }
}

/// `memcpy_toio` into `window` at `at`: whole words where aligned, bytes at
/// the edges.
fn copy_in(window: &Mmio, mut at: usize, bytes: &[u8]) {
    let mut rest = bytes;
    while !at.is_multiple_of(4) && !rest.is_empty() {
        window.write8(at, rest[0]);
        (at, rest) = (at + 1, &rest[1..]);
    }
    let (words, tail) = rest.as_chunks::<4>();
    for word in words {
        window.write32(at, u32::from_le_bytes(*word));
        at += 4;
    }
    for &byte in tail {
        window.write8(at, byte);
        at += 1;
    }
}

/// `memcpy_fromio` from `window` at `at`, as [`copy_in`] copies.
fn copy_out(window: &Mmio, mut at: usize, bytes: &mut [u8]) {
    let mut i = 0;
    while !at.is_multiple_of(4) && i < bytes.len() {
        bytes[i] = window.read8(at);
        (at, i) = (at + 1, i + 1);
    }
    while i + 4 <= bytes.len() {
        bytes[i..i + 4].copy_from_slice(&window.read32(at).to_le_bytes());
        (at, i) = (at + 4, i + 4);
    }
    while i < bytes.len() {
        bytes[i] = window.read8(at);
        (at, i) = (at + 1, i + 1);
    }
}

/// A BCM4350 station kept connected to the network.
pub type Wifi = Station<Io, DomainAllocator<'static>>;

/// What the station needs of the machine around it.
pub struct Inputs {
    pub firmware: &'static dyn crate::firmware::Provider,
    pub pages: &'static dyn PageSource,
    pub clock: Clock,
    pub network: Network,
    /// The source of the station's handshake nonces.
    pub entropy: Arc<dyn Entropy>,
}

/// Why a BCM4350 did not become a station.
#[derive(Debug)]
pub enum BringUpError {
    /// The chip refused its recognition, reset or download, at the step
    /// the error names.
    Chip(pcie::Error),
    /// The chip's revision has no brcmfmac image.
    NoImage { revision: u32 },
    /// Setup did not write the image, or it failed its check.
    Firmware(&'static str, crate::firmware::Error),
    /// The firmware ran but its rings or interface did not come up, with
    /// what its console printed.
    Start(pcie::Error, Vec<String>),
}

impl fmt::Display for BringUpError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Chip(error) => write!(f, "BCM4350 bring-up: {error}"),
            Self::NoImage { revision } => {
                write!(f, "BCM4350 revision {revision} has no brcmfmac image")
            }
            Self::Firmware(name, error) => write!(
                f,
                "BCM4350 needs {name}, which setup writes for this card: {error}"
            ),
            Self::Start(error, console) => {
                write!(f, "BCM4350 firmware start: {error}")?;
                if !console.is_empty() {
                    write!(f, "; its console: {}", console.join(" | "))?;
                }
                Ok(())
            }
        }
    }
}

/// A BCM4350 whose station runs.
pub struct Up {
    pub station: Located<Wifi>,
    /// The boot log's line: the chip's revision, the image, the firmware's
    /// protocol, its MAC and its version.
    pub report: String,
    pub quiesced: wifi_claim::Quiesced,
    /// The claim's custody, kept for the rest of the boot.
    pub kept: Box<dyn Any>,
}

/// The firmware request for `name`, under the binding setup writes the
/// BCM4350's images with (`stela_loader` `select_broadcom_wifi`).
pub fn requirement(name: &str) -> Requirement<'_> {
    Requirement {
        name,
        target: Target {
            driver: "broadcom-wifi",
            hardware: "pci:14e4:43a3",
            revision: "linux-firmware",
            board: None,
        },
        minimum_bytes: 4,
    }
}

/// Attach the BCM4350 at `address` as a station kept connected to
/// `inputs.network`. Every failure after the claim clears Bus Master again
/// and keeps whatever DMA could still reach.
///
/// # Safety
/// As for [`super::tg3`].
#[allow(
    clippy::result_large_err,
    reason = "a failed attach hands back the owners that must outlive the device"
)]
pub(in crate::probe) unsafe fn attach(
    services: &dyn NativeServices,
    address: Address,
    inputs: Inputs,
) -> Result<Up, Failure> {
    let Claimed {
        mut function,
        domain,
        attachment,
        bars,
        quiesced,
    } = claim_quiesced(services, address, |_| Ok(wifi_claim::Chip::Bcm4350))?;
    let window = |index: usize| -> Result<(Mapping, u64, usize), Error> {
        let mapping = map(services, address, &bars, index).map_err(Error::Native)?;
        let (base, bytes) = mapping
            .bytes()
            .and_then(|bytes| Ok((mapping.address(0, bytes)?, bytes)))
            .map_err(|error| Error::Native(ServiceError::Mapping(error)))?;
        Ok((mapping, base.as_ptr() as u64, bytes))
    };
    let (regs, regs_base, regs_bytes) = match window(0) {
        Ok(window) => window,
        Err(error) => return Err(keep_error(error, (function, domain, attachment))),
    };
    let (tcm, tcm_base, tcm_bytes) = match window(2) {
        Ok(window) => window,
        Err(error) => return Err(keep_error(error, (function, domain, attachment, regs))),
    };
    // Polled: memory decoding and Bus Master on, INTx, MSI and MSI-X off.
    if let Err(error) = function.enable_polled() {
        let error = unmastered(&mut function, error.into());
        return Err(keep_error(error, (function, domain, attachment, regs, tcm)));
    }
    let custody: Rc<Custody> = Rc::new((RefCell::new(function), regs, tcm, attachment));
    let kept = || Box::new((custody.clone(), domain.clone())) as Box<dyn Any>;
    // SAFETY: the mount mapped BAR0 and BAR2 uncached for this driver
    // alone, `regs_bytes` and `tcm_bytes` long, and `custody` keeps both
    // mappings for as long as `Io` and the kept owner live.
    let (regs_window, tcm_window) = unsafe {
        (
            Mmio::new(regs_base, regs_bytes),
            Mmio::new(tcm_base, tcm_bytes),
        )
    };
    let mut io = Io {
        custody: custody.clone(),
        regs: regs_window,
        tcm: tcm_window,
        clock: inputs.clock,
    };
    let fail = |error: BringUpError| {
        let error = unmastered(
            &mut custody.0.borrow_mut(),
            Error::BroadcomWifi(Box::new(error)),
        );
        (error, Some(kept()))
    };
    let chip = match station::attach(&mut io, broadcom::Chip::Bcm4350.chip_id()) {
        Ok(chip) => chip,
        Err(error) => return Err(fail(BringUpError::Chip(error))),
    };
    let revision = chip.id.revision;
    let Some(name) = broadcom::Chip::Bcm4350.firmware(revision) else {
        return Err(fail(BringUpError::NoImage { revision }));
    };
    let image = match inputs.firmware.load(requirement(name)) {
        Ok(image) => image.bytes(),
        Err(error) => return Err(fail(BringUpError::Firmware(name, error))),
    };
    // SAFETY: the claim finalized this requester's own domain and bound it
    // (`claim_quiesced`), whose binding `custody` keeps; `pages` is the
    // mount's coherent page source. brcmfmac's DMA mask is 64 bits.
    let mut allocator = unsafe { DomainAllocator::new(inputs.pages, domain.clone(), u64::MAX) };
    let fullmac = match FullMac::start_reporting(
        io,
        &mut allocator,
        chip,
        image,
        None,
        BRING_UP_COMMAND_US,
    ) {
        Ok(fullmac) => fullmac,
        Err((error, console)) => {
            // The firmware may still reach the rings: their memory stays.
            let (error, kept) = fail(BringUpError::Start(error, console));
            return Err((error, Some(Box::new((kept, allocator)) as Box<dyn Any>)));
        }
    };
    let mac = fullmac.identity.mac;
    let report = format!(
        "BCM4350 rev {revision}, image {name}, firmware up (shared area protocol {}), MAC {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}, firmware {} (experimental)",
        fullmac.msgbuf.shared.version,
        mac[0],
        mac[1],
        mac[2],
        mac[3],
        mac[4],
        mac[5],
        fullmac.identity.version,
    );
    let station = Station::keep(
        fullmac,
        allocator,
        inputs.network,
        inputs.entropy,
        inputs.clock,
    );
    Ok(Up {
        station: Located {
            location: format!("{address}"),
            link: station,
        },
        report,
        quiesced,
        kept: kept(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tcm_copies_round_trip_at_any_alignment() {
        let mut memory = alloc::vec![0u32; 64];
        // SAFETY: the window is this test's own heap memory, 256 bytes.
        let window = unsafe { Mmio::new(memory.as_mut_ptr() as u64, 256) };
        let image: Vec<u8> = (0..=100u8).collect();
        for at in [0, 1, 2, 3, 7, 64] {
            copy_in(&window, at, &image);
            let mut back = alloc::vec![0u8; image.len()];
            copy_out(&window, at, &mut back);
            assert_eq!(back, image, "at {at}");
        }
        copy_in(&window, 4, &[1, 2, 3, 4]);
        assert_eq!(window.read32(4), 0x0403_0201);
    }

    #[test]
    fn the_firmware_request_is_setups_binding() {
        let request = requirement("brcm/brcmfmac4350-pcie.bin");
        assert_eq!(request.name, "brcm/brcmfmac4350-pcie.bin");
        assert_eq!(
            (
                request.target.driver,
                request.target.hardware,
                request.target.revision
            ),
            ("broadcom-wifi", "pci:14e4:43a3", "linux-firmware")
        );
    }
}
