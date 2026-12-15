// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2022  Realtek Corporation
//! Which rtw89 AX chip a step runs for: the RTL8852CE this module was
//! written for, or the RTL8852BE (`rtw8852b_chip_info`), whose steps differ
//! where rtw89 calls a chip op or branches on `chip_id`. Every function that
//! takes a [`Variant`] runs the RTL8852CE's path unchanged for
//! [`Variant::Rtl8852C`]; the RTL8852BE's steps are ported one layer at a
//! time beside it and are experimental: none has run on an RTL8852BE here.
//! Nothing starts an RTL8852BE until every layer of its station exists.

/// An rtw89 AX chip.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Variant {
    /// `rtw8852c_chip_info`.
    Rtl8852C,
    /// `rtw8852b_chip_info` (PCI 10ec:b852 and 10ec:b85b, `rtw8852be.c`).
    Rtl8852B,
}

/// `CHIP_CBV` (`core.h`): the B cut, as `hal.cv` names it from SYS_CFG1.
pub const CHIP_CBV: u8 = 1;

/// What rtw89 has read of the chip when it powers it on or off, which the
/// RTL8852BE's power functions branch on (`rtw8852b_pwr_sps_ana`,
/// `rtw8852b_pwr_sps_dig_off`, `rtw8852b_pwr_on_func`). Before the efuse is
/// read (the first power-on of a probe) Linux has a zeroed `rtwdev->efuse`:
/// [`PowerInputs::default`].
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct PowerInputs {
    /// `efuse.rfe_type`.
    pub rfe_type: u8,
    /// `efuse.valid`: the logical map was parsed.
    pub efuse_valid: bool,
    /// `efuse.power_k_valid`: the efuse carries its own power calibration.
    pub power_k_valid: bool,
    /// `hal.cv`, the cut.
    pub cut: u8,
}
