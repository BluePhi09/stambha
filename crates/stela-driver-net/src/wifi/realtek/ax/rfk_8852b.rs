// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2020  Realtek Corporation
//! The calibrations an RTL8852BE runs in `rtw8852b_rfk_init` (pinned
//! rtw89/rtw8852b.c:697-709), from rtw8852b_rfk.c with the tables of
//! rtw8852b_rfk_table.c:
//! - [`dpk_init`] is `rtw8852b_dpk_init` (rtw8852b_rfk.c:3739-3742),
//!   `_set_dpd_backoff` (:2692-2716) on PHY 0: when the BB table's OFDM
//!   backoff and TX scale add up to 44 or more, both paths' DPD backoff
//!   becomes 0 dB;
//! - [`rck`] is `rtw8852b_rck` (:3744-3750), `_rck` (:336-369) on path A,
//!   then B;
//! - [`dack`] is `rtw8852b_dack` (:3752-3759): the coex RFK notify around
//!   `_dac_cal` (:756-790), which runs `_afe_init` (:371-376), `_drck`
//!   (:378-402), `_addck` (:511-586) with `_check_addc` (:488-509),
//!   `_addck_backup` (:404-415), `_addck_reload` (:417-432), then `_dack`
//!   (:700-704): `_dack_s0` (:616-648) and `_dack_s1` (:665-698) with their
//!   done checks (:601-614, :650-663), `_check_dadc` (:588-599) and
//!   `_dack_backup_s0`/`_s1` (:434-486);
//! - [`rx_dck`] is `rtw8852b_rx_dck(PHY0)` (:3778-3792): the coex RFK
//!   notify around the TX scheduler pause ([`h2creg::stop_sch_tx`]),
//!   `_wait_rx_mode` (:1569-1585) and `_rx_dck` (:304-334) with
//!   `_set_rx_dck` (:295-302).
//!
//! BB registers go through [`bb`] (every write a read-modify-write, as
//! `rtw89_phy_write32_mask` is) and RF registers through [`rf`];
//! `rtw89_rfk_parser`'s entries (phy.c:8405-8465) are [`Step`]s. Every
//! poll is `read_poll_timeout_atomic` with Linux's iteration budget; Linux
//! only logs a timeout and carries on, so these do too and return it for the
//! report (spec ruling S1.3). The register reads Linux makes only for its
//! debug prints are kept (spec ruling S1.4): `_check_addc`'s 100 reads of
//! `R_DBG32_D`, the DACK backups (which only `_dack_dump` prints) and the
//! RCK and DRCK read-backs. `rtw89_btc_phymap`, the `dack_done`/`dack_cnt`
//! bookkeeping, `dpk_gs` and `is_tssi_mode` (false at init, so no
//! `R_P0_TSSI_TRK` write) are memory only.
//!
//! Unlike the RTL8852C's [`super::rfk`], the RTL8852BE's DACK reloads
//! nothing from its backups and its RX DCK has no offset recovery. Linux
//! runs IQK, TSSI and DPK only per channel (`rtw8852b_rfk_channel`); none
//! is here.
use super::bb;
use super::coex;
use super::elements::RfPath;
use super::h2creg::{self, H2cReg};
use super::io::{AxError, AxIo, Polled, poll_sample_atomic};
use super::rf::{self, RFREG_MASK};
use super::rfk::Dack;
use super::variant::Variant;

/// `RR_MOD` with `RR_MOD_MASK` [19:16] and `RR_MOD_V_RX` (reg.h:8535-8547).
const RR_MOD: u32 = 0x00;
const RR_MOD_MASK: u32 = 0xF_0000;
const RR_MOD_V_RX: u32 = 0x3;
/// `RR_MODOPT` (reg.h:8556).
const RR_MODOPT: u32 = 0x01;
/// `RR_RSV1` and `RR_RSV1_RST` b0 (reg.h:8565-8566).
const RR_RSV1: u32 = 0x05;
const RR_RSV1_RST: u32 = 1 << 0;
/// `RR_RCKC` with `RR_RCKC_CA` [14:10], and `RR_RCKS` (reg.h:8612-8614).
const RR_RCKC: u32 = 0x1B;
const RR_RCKC_CA: u32 = 0x7C00;
const RR_RCKS: u32 = 0x1C;
/// `RR_DCK` with `RR_DCK_FINE` b1 and `RR_DCK_LV` b0, and `RR_DCK1` with
/// `RR_DCK1_CLR` [3:0] (reg.h:8734-8744).
const RR_DCK: u32 = 0x92;
const RR_DCK_FINE: u32 = 1 << 1;
const RR_DCK_LV: u32 = 1 << 0;
const RR_DCK1: u32 = 0x93;
const RR_DCK1_CLR: u32 = 0xF;
/// The RF mode `_wait_rx_mode` waits to leave: 2, TX.
const RF_MODE_TX: u32 = 2;

/// One entry of an `rtw89_rfk_tbl` this module runs.
#[derive(Clone, Copy, Debug)]
enum Step {
    /// `RTW89_DECL_RFK_WM`: `rtw89_phy_write32_mask(addr, mask, data)`.
    Wm(u32, u32, u32),
    /// `RTW89_DECL_RFK_WRF`: `rtw89_write_rf(path, addr, mask, data)`.
    Wrf(RfPath, u32, u32, u32),
    /// `RTW89_DECL_RFK_DELAY`: `udelay(data)`.
    Delay(u64),
}

use Step::{Delay, Wm, Wrf};

/// `rtw89_rfk_parser` (phy.c:8452-8465).
fn parse<I: AxIo + ?Sized>(io: &mut I, table: &[Step]) -> Result<(), AxError> {
    for &step in table {
        match step {
            Wm(addr, mask, data) => bb::field32(io, addr, mask, data)?,
            Wrf(path, addr, mask, data) => rf::write_rf(io, path, addr, mask, data)?,
            Delay(us) => io.delay_us(us),
        }
    }
    Ok(())
}

// rtw8852b_rfk_table.c:7-167.
const AFE_INIT: [Step; 10] = [
    Wm(0xC0D4, 0xFFFF_FFFF, 0x4486_888C),
    Wm(0xC0D8, 0xFFFF_FFFF, 0xC6BA_10E0),
    Wm(0xC0DC, 0xFFFF_FFFF, 0x30C5_2868),
    Wm(0xC0E0, 0xFFFF_FFFF, 0x0500_8128),
    Wm(0xC0E4, 0xFFFF_FFFF, 0x0000_272B),
    Wm(0xC1D4, 0xFFFF_FFFF, 0x4486_888C),
    Wm(0xC1D8, 0xFFFF_FFFF, 0xC6BA_10E0),
    Wm(0xC1DC, 0xFFFF_FFFF, 0x30C5_2868),
    Wm(0xC1E0, 0xFFFF_FFFF, 0x0500_8128),
    Wm(0xC1E4, 0xFFFF_FFFF, 0x0000_272B),
];
const CHECK_ADDC_A: [Step; 6] = [
    Wm(0x20F4, 1 << 24, 0x0),
    Wm(0x20F8, 0x8000_0000, 0x1),
    Wm(0x20F0, 0xFF_0000, 0x1),
    Wm(0x20F0, 0xF00, 0x2),
    Wm(0x20F0, 0xF, 0x0),
    Wm(0x20F0, 0xC0, 0x2),
];
const CHECK_ADDC_B: [Step; 6] = [
    Wm(0x20F4, 1 << 24, 0x0),
    Wm(0x20F8, 0x8000_0000, 0x1),
    Wm(0x20F0, 0xFF_0000, 0x1),
    Wm(0x20F0, 0xF00, 0x2),
    Wm(0x20F0, 0xF, 0x0),
    Wm(0x20F0, 0xC0, 0x3),
];
const CHECK_DADC_EN_B: [Step; 7] = [
    Wm(0x032C, 1 << 30, 0x0),
    Wm(0x030C, 0x0F00_0000, 0xF),
    Wm(0x030C, 0x0F00_0000, 0x3),
    Wm(0x032C, 1 << 16, 0x0),
    Wm(0x32DC, 1 << 0, 0x1),
    Wm(0x32E8, 1 << 2, 0x1),
    Wrf(RfPath::B, 0x8F, 1 << 13, 0x1),
];
const CHECK_DADC_DIS_B: [Step; 4] = [
    Wm(0x32DC, 1 << 0, 0x0),
    Wm(0x32E8, 1 << 2, 0x0),
    Wrf(RfPath::B, 0x8F, 1 << 13, 0x0),
    Wm(0x032C, 1 << 16, 0x1),
];
const DACK_S0_1: [Step; 18] = [
    Wm(0x12A0, 1 << 15, 0x1),
    Wm(0x12A0, 0x7000, 0x3),
    Wm(0x12B8, 1 << 30, 0x1),
    Wm(0x030C, 1 << 28, 0x1),
    Wm(0x032C, 0x8000_0000, 0x0),
    Wm(0xC0D8, 1 << 16, 0x1),
    Wm(0xC0DC, 0x0C00_0000, 0x3),
    Wm(0xC004, 1 << 30, 0x0),
    Wm(0xC024, 1 << 30, 0x0),
    Wm(0xC004, 0x3FF0_0000, 0x30),
    Wm(0xC004, 0xC000_0000, 0x0),
    Wm(0xC004, 1 << 17, 0x1),
    Wm(0xC024, 1 << 17, 0x1),
    Wm(0xC00C, 1 << 2, 0x0),
    Wm(0xC02C, 1 << 2, 0x0),
    Wm(0xC004, 1 << 0, 0x1),
    Wm(0xC024, 1 << 0, 0x1),
    Delay(1),
];
const DACK_S0_2: [Step; 3] = [
    Wm(0xC0DC, 0x0C00_0000, 0x0),
    Wm(0xC00C, 1 << 2, 0x1),
    Wm(0xC02C, 1 << 2, 0x1),
];
const DACK_S0_3: [Step; 5] = [
    Wm(0xC004, 1 << 0, 0x0),
    Wm(0xC024, 1 << 0, 0x0),
    Wm(0xC0D8, 1 << 16, 0x0),
    Wm(0x12A0, 1 << 15, 0x0),
    Wm(0x12A0, 0x7000, 0x7),
];
const DACK_S1_1: [Step; 18] = [
    Wm(0x32A0, 1 << 15, 0x1),
    Wm(0x32A0, 0x7000, 0x3),
    Wm(0x32B8, 1 << 30, 0x1),
    Wm(0x030C, 1 << 28, 0x1),
    Wm(0x032C, 0x8000_0000, 0x0),
    Wm(0xC1D8, 1 << 16, 0x1),
    Wm(0xC1DC, 0x0C00_0000, 0x3),
    Wm(0xC104, 1 << 30, 0x0),
    Wm(0xC124, 1 << 30, 0x0),
    Wm(0xC104, 0x3FF0_0000, 0x30),
    Wm(0xC104, 0xC000_0000, 0x0),
    Wm(0xC104, 1 << 17, 0x1),
    Wm(0xC124, 1 << 17, 0x1),
    Wm(0xC10C, 1 << 2, 0x0),
    Wm(0xC12C, 1 << 2, 0x0),
    Wm(0xC104, 1 << 0, 0x1),
    Wm(0xC124, 1 << 0, 0x1),
    Delay(1),
];
const DACK_S1_2: [Step; 4] = [
    Wm(0xC1DC, 0x0C00_0000, 0x0),
    Wm(0xC10C, 1 << 2, 0x1),
    Wm(0xC12C, 1 << 2, 0x1),
    Delay(1),
];
const DACK_S1_3: [Step; 5] = [
    Wm(0xC104, 1 << 0, 0x0),
    Wm(0xC124, 1 << 0, 0x0),
    Wm(0xC1D8, 1 << 16, 0x0),
    Wm(0x32A0, 1 << 15, 0x0),
    Wm(0x32A0, 0x7000, 0x7),
];

/// `R_DPD_BF` with `B_DPD_BF_OFDM` [16:12] and `B_DPD_BF_SCA` [6:0]
/// (reg.h:9518-9520); `R_DPD_CH0A` with `B_DPD_CFG` [22:0] (reg.h:10260,
/// 10264), path B's 0x100 above.
const R_DPD_BF: u32 = 0x44A0;
const B_DPD_BF_OFDM: u32 = 0x1_F000;
const B_DPD_BF_SCA: u32 = 0x7F;
const R_DPD_CH0A: u32 = 0x81BC;
const B_DPD_CFG: u32 = 0x7F_FFFF;

/// `rtw8852b_dpk_init`: `_set_dpd_backoff(PHY0)` with both paths
/// (`_kpath` is `RF_AB` without DBCC). Returns whether the backoff moved to
/// the BB (Linux's `dpk_gs` 0x7F; else 0x5B and nothing is written).
pub fn dpk_init<I: AxIo + ?Sized>(io: &mut I) -> Result<bool, AxError> {
    let ofdm_bkof = bb::read32_mask(io, R_DPD_BF, B_DPD_BF_OFDM)?;
    let tx_scale = bb::read32_mask(io, R_DPD_BF, B_DPD_BF_SCA)?;
    // Linux adds them as u8s promoted to int: at most 31 + 127.
    if ofdm_bkof + tx_scale < 44 {
        return Ok(false);
    }
    for path in 0..2 {
        bb::field32(io, R_DPD_CH0A + (path << 8), B_DPD_CFG, 0x7F_7F7F)?;
    }
    Ok(true)
}

/// `rtw8852b_rck`: `_rck` on path A, then B. Returns each path's RCK code,
/// `RR_RCKC_CA` as read after the poll, and whether its poll timed out.
pub fn rck<I: AxIo + ?Sized>(io: &mut I) -> Result<([u8; 2], [bool; 2]), AxError> {
    let mut code = [0; 2];
    let mut timed_out = [false; 2];
    for (i, path) in [RfPath::A, RfPath::B].into_iter().enumerate() {
        (code[i], timed_out[i]) = rck_path(io, path)?;
    }
    Ok((code, timed_out))
}

/// `_rck` (rtw8852b_rfk.c:336-369) on one path: the RTL8852C's sequence
/// with a 30 us poll budget and one debug read-back after the restore.
fn rck_path<I: AxIo + ?Sized>(io: &mut I, path: RfPath) -> Result<(u8, bool), AxError> {
    let reg5 = rf::read_rf(io, path, RR_RSV1, RFREG_MASK)?;
    rf::write_rf(io, path, RR_RSV1, RR_RSV1_RST, 0)?;
    rf::write_rf(io, path, RR_MOD, RR_MOD_MASK, RR_MOD_V_RX)?;
    // The "[RCK] RF0x00" debug print's read.
    rf::read_rf(io, path, RR_MOD, RFREG_MASK)?;
    rf::write_rf(io, path, RR_RCKC, RFREG_MASK, 0x00240)?;
    // read_poll_timeout_atomic(rtw89_read_rf, val, val, 2, 30, false, ..,
    // path, RR_RCKS, BIT(3)).
    let timed_out = matches!(
        poll_sample_atomic(
            io,
            2,
            30,
            false,
            |io| rf::read_rf(io, path, RR_RCKS, 1 << 3),
            |v| v != 0,
        )?,
        Polled::Expired(_)
    );
    let code = rf::read_rf(io, path, RR_RCKC, RR_RCKC_CA)?;
    // Written back unshifted over the whole register, as Linux does.
    rf::write_rf(io, path, RR_RCKC, RFREG_MASK, code)?;
    rf::write_rf(io, path, RR_RSV1, RFREG_MASK, reg5)?;
    // The "[RCK] RF 0x1b" debug print's read.
    rf::read_rf(io, path, RR_RCKC, RFREG_MASK)?;
    // A 5-bit field.
    Ok((code as u8, timed_out))
}

/// A `read_poll_timeout_atomic(.., 1, 10000, false, ..)` of DACK: whether
/// `done` never held.
fn poll_dack<I: AxIo + ?Sized>(
    io: &mut I,
    done: impl FnMut(&mut I) -> Result<bool, AxError>,
) -> Result<bool, AxError> {
    Ok(matches!(
        poll_sample_atomic(io, 1, 10_000, false, done, |d| d)?,
        Polled::Expired(_)
    ))
}

/// `R_AX_PHYREG_SET` (reg.h:521), a MAC register `_afe_init` writes whole.
const R_AX_PHYREG_SET: u32 = 0x8040;
/// `R_DRCK_V1` with `B_DRCK_V1_SEL` b9, `_KICK` b6 and `_CV` [4:0];
/// `R_DRCK_RS` with `B_DRCK_RS_LPS` [19:15] and `_DONE` b3; `R_DRCK_FH`
/// with `B_DRCK_LAT` b9 (reg.h:10367-10383).
const R_DRCK_V1: u32 = 0xC0CC;
const B_DRCK_V1_SEL: u32 = 1 << 9;
const B_DRCK_V1_KICK: u32 = 1 << 6;
const B_DRCK_V1_CV: u32 = 0x1F;
const R_DRCK_RS: u32 = 0xC0D0;
const B_DRCK_RS_LPS: u32 = 0xF_8000;
const B_DRCK_RS_DONE: u32 = 1 << 3;
const R_DRCK_FH: u32 = 0xC094;
const B_DRCK_LAT: u32 = 1 << 9;

/// `_drck` (rtw8852b_rfk.c:378-402). Returns the code `B_DRCK_RS_LPS`, as
/// written to `B_DRCK_V1_CV`, and whether the poll timed out.
fn drck<I: AxIo + ?Sized>(io: &mut I) -> Result<(u8, bool), AxError> {
    bb::field32(io, R_DRCK_V1, B_DRCK_V1_KICK, 1)?;
    let timed_out = poll_dack(io, |io| {
        Ok(bb::read32_mask(io, R_DRCK_RS, B_DRCK_RS_DONE)? != 0)
    })?;
    bb::field32(io, R_DRCK_V1, B_DRCK_V1_KICK, 0)?;
    bb::field32(io, R_DRCK_FH, B_DRCK_LAT, 1)?;
    io.delay_us(1);
    bb::field32(io, R_DRCK_FH, B_DRCK_LAT, 0)?;
    let code = bb::read32_mask(io, R_DRCK_RS, B_DRCK_RS_LPS)?;
    bb::field32(io, R_DRCK_V1, B_DRCK_V1_SEL, 0)?;
    bb::field32(io, R_DRCK_V1, B_DRCK_V1_CV, code)?;
    // The "[DACK]0xc0cc" debug print's read.
    bb::read32(io, R_DRCK_V1)?;
    // A 5-bit field.
    Ok((code as u8, timed_out))
}

/// `R_ADDCK0`/`R_ADDCK1` with `B_ADDCK0_TRG` b11, `B_ADDCK0` [9:8],
/// `B_ADDCK0_MAN` [5:4] and `B_ADDCK0_VAL` [3:0]; `R_ADDCK0D`/`R_ADDCK1D`
/// with `_VAL2` [31:26] and `_VAL` [25:16]; `R_ADDCKR0`/`R_ADDCKR1` with
/// `_A0` [19:10] and `_A1` [9:0] (reg.h:10401-10420, 10461-10476). Index 0
/// is S0, 1 is S1.
const R_ADDCK: [u32; 2] = [0xC0F4, 0xC1F4];
const B_ADDCK_TRG: u32 = 1 << 11;
const B_ADDCK: u32 = 0x300;
const B_ADDCK_MAN: u32 = 0x30;
const B_ADDCK_VAL: u32 = 0xF;
const R_ADDCKD: [u32; 2] = [0xC0F0, 0xC1F0];
const B_ADDCKD_VAL2: u32 = 0xFC00_0000;
const B_ADDCKD_VAL: u32 = 0x03FF_0000;
const R_ADDCKR: [u32; 2] = [0xC0FC, 0xC1FC];
const B_ADDCKR_A0: u32 = 0xF_FC00;
const B_ADDCKR_A1: u32 = 0x3FF;
/// `R_PATH0_SAMPL_DLY_T_V1`/`R_PATH1_SAMPL_DLY_T_V1` (reg.h:10384, 10454).
const R_SAMPL_DLY_T_V1: [u32; 2] = [0xC0D4, 0xC1D4];
/// `R_P0_NRBW` `B_P0_NRBW_DBG` b30 and `R_P1_DBGMOD` `B_P1_DBGMOD_ON` b30
/// (reg.h:9098-9099, 9439-9440), each side's debug mode.
const R_DBGMOD: [u32; 2] = [0x12B8, 0x32B8];
const B_DBGMOD_ON: u32 = 1 << 30;
/// `R_ANAPAR` with `B_ANAPAR_ADCCLK` b30, `_FLTRST` b22 and `_EN` b16;
/// `R_ANAPAR_PW15` with `B_ANAPAR_PW15_H` [27:24] (reg.h:8839-8849).
const R_ANAPAR: u32 = 0x032C;
const B_ANAPAR_ADCCLK: u32 = 1 << 30;
const B_ANAPAR_FLTRST: u32 = 1 << 22;
const B_ANAPAR_EN: u32 = 1 << 16;
const R_ANAPAR_PW15: u32 = 0x030C;
const B_ANAPAR_PW15_H: u32 = 0x0F00_0000;
/// `R_DBG32_D` (reg.h:9127) and `ADDC_T_AVG` (rtw8852b_rfk.c:28).
const R_DBG32_D: u32 = 0x1730;
const ADDC_T_AVG: usize = 100;

/// `_check_addc` (rtw8852b_rfk.c:488-509) on side `s`: its table, then
/// `ADDC_T_AVG` reads of `R_DBG32_D`, whose average only a debug print
/// shows.
fn check_addc<I: AxIo + ?Sized>(io: &mut I, s: usize) -> Result<(), AxError> {
    parse(io, if s == 0 { &CHECK_ADDC_A } else { &CHECK_ADDC_B })?;
    for _ in 0..ADDC_T_AVG {
        bb::read32(io, R_DBG32_D)?;
    }
    Ok(())
}

/// `_addck` (rtw8852b_rfk.c:511-586): S0, then S1, each with the ADC held
/// in its debug set-up around the trigger and `_check_addc` before and
/// after it. Returns whether each side's poll timed out (Linux's
/// `addck_timeout[0]` and `[1]`).
fn addck<I: AxIo + ?Sized>(io: &mut I) -> Result<[bool; 2], AxError> {
    let mut timed_out = [false; 2];
    // S0 only: the manual ADDCK off and 0x30 of path 1's sample delay
    // cleared.
    bb::field32(io, R_ADDCK[0], B_ADDCK_MAN, 0)?;
    bb::field32(io, R_SAMPL_DLY_T_V1[1], 0x30, 0)?;
    for (s, out) in timed_out.iter_mut().enumerate() {
        bb::field32(io, R_DBGMOD[s], B_DBGMOD_ON, 1)?;
        bb::field32(io, R_ANAPAR, B_ANAPAR_ADCCLK, 0)?;
        bb::field32(io, R_ANAPAR, B_ANAPAR_FLTRST, 0)?;
        bb::field32(io, R_ANAPAR, B_ANAPAR_FLTRST, 1)?;
        bb::field32(io, R_ANAPAR_PW15, B_ANAPAR_PW15_H, 0xF)?;
        bb::field32(io, R_ANAPAR, B_ANAPAR_EN, 0)?;
        bb::field32(io, R_SAMPL_DLY_T_V1[s], 1 << 1, 1)?;
        bb::field32(io, R_ANAPAR_PW15, B_ANAPAR_PW15_H, 0x3)?;
        check_addc(io, s)?;
        bb::field32(io, R_ADDCK[s], B_ADDCK_TRG, 1)?;
        bb::field32(io, R_ADDCK[s], B_ADDCK_TRG, 0)?;
        io.delay_us(1);
        bb::field32(io, R_ADDCK[s], B_ADDCK, 1)?;
        *out = poll_dack(io, |io| Ok(bb::read32_mask(io, R_ADDCKR[s], 1 << 0)? != 0))?;
        check_addc(io, s)?;
        bb::field32(io, R_SAMPL_DLY_T_V1[s], 1 << 1, 0)?;
        bb::field32(io, R_ANAPAR, B_ANAPAR_EN, 1)?;
        bb::field32(io, R_ANAPAR_PW15, B_ANAPAR_PW15_H, 0xC)?;
        bb::field32(io, R_ANAPAR, B_ANAPAR_ADCCLK, 1)?;
        bb::field32(io, R_DBGMOD[s], B_DBGMOD_ON, 0)?;
    }
    Ok(timed_out)
}

/// `_addck_backup` (rtw8852b_rfk.c:404-415), then `_addck_reload`
/// (:417-432): each side's `(A0, A1)` result, Linux's `addck_d[s][0]` and
/// `[1]`, written back as the manual value (A0 to `_VAL`, A1's high four
/// bits to `B_ADDCK0_VAL` and low six to `_VAL2`) with the manual mode on.
fn addck_reload<I: AxIo + ?Sized>(io: &mut I) -> Result<[(u16, u16); 2], AxError> {
    let mut addck = [(0, 0); 2];
    for (s, d) in addck.iter_mut().enumerate() {
        bb::field32(io, R_ADDCK[s], B_ADDCK, 0)?;
        // 10-bit fields.
        let a0 = bb::read32_mask(io, R_ADDCKR[s], B_ADDCKR_A0)? as u16;
        let a1 = bb::read32_mask(io, R_ADDCKR[s], B_ADDCKR_A1)? as u16;
        *d = (a0, a1);
    }
    for (s, &(a0, a1)) in addck.iter().enumerate() {
        bb::field32(io, R_ADDCKD[s], B_ADDCKD_VAL, a0.into())?;
        bb::field32(io, R_ADDCK[s], B_ADDCK_VAL, u32::from(a1 >> 6))?;
        bb::field32(io, R_ADDCKD[s], B_ADDCKD_VAL2, u32::from(a1 & 0x3F))?;
        bb::field32(io, R_ADDCK[s], B_ADDCK_MAN, 0x3)?;
    }
    Ok(addck)
}

/// One side of `_dack`: its three tables, its two done checks, its backup
/// registers (`_dack_backup_s0`/`_s1`).
struct DackSide {
    first: &'static [Step],
    second: &'static [Step],
    third: &'static [Step],
    /// The MSBK (part 1) done bits, then the DADCK (part 2) ones.
    done: [[(u32, u32); 2]; 2],
    /// S0 checks with `||` (either clear is not done), S1 with `&&` (only
    /// both clear is), as Linux's `_dack_s0_check_done` and
    /// `_dack_s1_check_done` do.
    either: bool,
    /// The MSBK selectors and the results each picks.
    sel: [u32; 2],
    msbk: [u32; 2],
    bias: [u32; 2],
    dadck: [u32; 2],
}

/// reg.h:10337-10453: `R_DACK_S0P0`..`P3`, `R_DCOF0`/`R_DCOF8`, the S0
/// biases and DADCKs; `R_DACK_S1P0`/`P1`, `R_DACK10S`/`R_DACK11S`,
/// `R_DACK10`/`R_DACK11`, the S1 biases and DADCKs.
const DACK_SIDES: [DackSide; 2] = [
    DackSide {
        first: &DACK_S0_1,
        second: &DACK_S0_2,
        third: &DACK_S0_3,
        done: [
            [(0xC040, 1 << 31), (0xC064, 1 << 31)],
            [(0xC05C, 1 << 2), (0xC080, 1 << 2)],
        ],
        either: true,
        sel: [0xC000, 0xC020],
        msbk: [0xC05C, 0xC080],
        bias: [0xC048, 0xC06C],
        dadck: [0xC060, 0xC084],
    },
    DackSide {
        first: &DACK_S1_1,
        second: &DACK_S1_2,
        third: &DACK_S1_3,
        done: [
            [(0xC140, 1 << 31), (0xC164, 1 << 31)],
            [(0xC15C, 1 << 2), (0xC180, 1 << 2)],
        ],
        either: false,
        sel: [0xC100, 0xC120],
        msbk: [0xC15C, 0xC180],
        bias: [0xC148, 0xC16C],
        dadck: [0xC160, 0xC184],
    },
];
/// `B_DCOF0_V`/`B_DACK10` [4:1], the MSBK index; the MSBK result and DADCK
/// [31:24]; the bias [11:2].
const B_DACK_SEL: u32 = 0x1E;
const B_DACK_MSBK: u32 = 0xFF00_0000;
const B_DACK_BIAS: u32 = 0xFFC;
const B_DACK_DADCK: u32 = 0xFF00_0000;
/// `RTW89_DACK_MSBK_NR` (core.h).
const DACK_MSBK_NR: u32 = 16;

/// A side's done check for `part` (0 is MSBK, 1 is DADCK), its reads
/// stopping where C's `||` or `&&` stops.
fn dack_done<I: AxIo + ?Sized>(io: &mut I, side: &DackSide, part: usize) -> Result<bool, AxError> {
    let [(r0, b0), (r1, b1)] = side.done[part];
    let first = bb::read32_mask(io, r0, b0)? != 0;
    if side.either {
        Ok(first && bb::read32_mask(io, r1, b1)? != 0)
    } else {
        Ok(first || bb::read32_mask(io, r1, b1)? != 0)
    }
}

/// `_dack_s0` for `s` 0, `_dack_s1` for 1. Returns whether the MSBK or the
/// DADCK poll timed out; everything after a timeout runs, as in Linux.
fn dack_side<I: AxIo + ?Sized>(io: &mut I, s: usize) -> Result<bool, AxError> {
    let side = &DACK_SIDES[s];
    parse(io, side.first)?;
    let msbk_timed_out = poll_dack(io, |io| dack_done(io, side, 0))?;
    parse(io, side.second)?;
    let dadck_timed_out = poll_dack(io, |io| dack_done(io, side, 1))?;
    parse(io, side.third)?;
    if s == 1 {
        // _check_dadc(RF_PATH_B).
        parse(io, &CHECK_DADC_EN_B)?;
        check_addc(io, 1)?;
        parse(io, &CHECK_DADC_DIS_B)?;
    }
    // _dack_backup_s0 / _s1: read for `_dack_dump` only.
    bb::field32(io, R_DBGMOD[s], B_DBGMOD_ON, 1)?;
    for i in 0..DACK_MSBK_NR {
        for (sel, msbk) in side.sel.into_iter().zip(side.msbk) {
            bb::field32(io, sel, B_DACK_SEL, i)?;
            bb::read32_mask(io, msbk, B_DACK_MSBK)?;
        }
    }
    for reg in side.bias {
        bb::read32_mask(io, reg, B_DACK_BIAS)?;
    }
    for reg in side.dadck {
        bb::read32_mask(io, reg, B_DACK_DADCK)?;
    }
    bb::field32(io, R_DBGMOD[s], B_DBGMOD_ON, 0)?;
    Ok(msbk_timed_out || dadck_timed_out)
}

/// The `RR_MOD` value `_dac_cal` holds both paths in (rtw8852b_rfk.c:771-772).
const DACK_RF_MODE: u32 = 0x337E1;

/// `rtw8852b_dack`: the coex RFK START ([`coex::rfk_notify_variant`]), then
/// `_dac_cal`: both paths' `RR_MOD` saved, `_afe_init` (0xF to
/// `R_AX_PHYREG_SET`, then its table), `_drck`, `RR_RSV1_RST` cleared and
/// `RR_MOD` 0x337E1 on both paths, `_addck`, `_addck_backup` and
/// `_addck_reload`, `RR_MODOPT` cleared on both paths, `_dack_s0` and
/// `_dack_s1`, then `RR_MOD` restored and `RR_RSV1_RST` set on both paths;
/// then the coex RFK STOP. In the returned [`Dack`], `dack_timed_out[s]`
/// is either of side `s`'s two polls (MSBK and DADCK). An I/O error returns
/// at once with no STOP, for the teardown's [`coex::radio_off_variant`].
pub fn dack<I: AxIo + ?Sized>(io: &mut I) -> Result<Dack, AxError> {
    coex::rfk_notify_variant(io, Variant::Rtl8852B, true)?;
    let rf0_0 = rf::read_rf(io, RfPath::A, RR_MOD, RFREG_MASK)?;
    let rf1_0 = rf::read_rf(io, RfPath::B, RR_MOD, RFREG_MASK)?;
    io.write32(R_AX_PHYREG_SET, 0xF)?;
    parse(io, &AFE_INIT)?;
    let (drck_code, drck_timed_out) = drck(io)?;
    for path in [RfPath::A, RfPath::B] {
        rf::write_rf(io, path, RR_RSV1, RR_RSV1_RST, 0)?;
    }
    for path in [RfPath::A, RfPath::B] {
        rf::write_rf(io, path, RR_MOD, RFREG_MASK, DACK_RF_MODE)?;
    }
    let addck_timed_out = addck(io)?;
    let addck_results = addck_reload(io)?;
    for path in [RfPath::A, RfPath::B] {
        rf::write_rf(io, path, RR_MODOPT, RFREG_MASK, 0)?;
    }
    let mut dack_timed_out = [false; 2];
    for (s, out) in dack_timed_out.iter_mut().enumerate() {
        *out = dack_side(io, s)?;
    }
    rf::write_rf(io, RfPath::A, RR_MOD, RFREG_MASK, rf0_0)?;
    rf::write_rf(io, RfPath::B, RR_MOD, RFREG_MASK, rf1_0)?;
    for path in [RfPath::A, RfPath::B] {
        rf::write_rf(io, path, RR_RSV1, RR_RSV1_RST, 1)?;
    }
    coex::rfk_notify_variant(io, Variant::Rtl8852B, false)?;
    Ok(Dack {
        drck: drck_code,
        drck_timed_out,
        addck: addck_results,
        addck_timed_out,
        dack_timed_out,
    })
}

/// `rtw8852b_rx_dck(PHY0)`: the coex RFK START, the TX scheduler stopped
/// through the firmware ([`h2creg::stop_sch_tx`]), `_wait_rx_mode` on path
/// A then B (`read_poll_timeout_atomic(.., 2, 5000, ..)` until RF 0x00
/// [19:16] is not 2, TX), `_rx_dck` on path A then B, the scheduler resumed
/// and the coex RFK STOP. Returns whether each path's RX-mode wait timed
/// out (Linux only prints it).
///
/// `_rx_dck` on each path saves RF 0x05 and `RR_DCK_FINE`, clears
/// `RR_RSV1_RST` and `RR_DCK_FINE`, sets RX mode, then `_set_rx_dck` clears
/// `RR_DCK1_CLR` and pulses `RR_DCK_LV` (low, high) with a 1 ms wait, and
/// the two saved values are restored. `RR_DCK_LV` is left high, as Linux
/// leaves it. A failed scheduler pause fails here, as [`h2creg`] says,
/// after the START: the teardown's [`coex::radio_off_variant`] clears it.
pub fn rx_dck<I: AxIo + ?Sized>(io: &mut I, regs: &mut H2cReg) -> Result<[bool; 2], AxError> {
    coex::rfk_notify_variant(io, Variant::Rtl8852B, true)?;
    let tx_en = h2creg::stop_sch_tx(io, regs)?;
    let mut timed_out = [false; 2];
    for (out, path) in timed_out.iter_mut().zip([RfPath::A, RfPath::B]) {
        *out = matches!(
            poll_sample_atomic(
                io,
                2,
                5000,
                false,
                |io| rf::read_rf(io, path, RR_MOD, RR_MOD_MASK),
                |mode| mode != RF_MODE_TX,
            )?,
            Polled::Expired(_)
        );
    }
    for path in [RfPath::A, RfPath::B] {
        let reg5 = rf::read_rf(io, path, RR_RSV1, RFREG_MASK)?;
        let dck_tune = rf::read_rf(io, path, RR_DCK, RR_DCK_FINE)?;
        rf::write_rf(io, path, RR_RSV1, RR_RSV1_RST, 0)?;
        rf::write_rf(io, path, RR_DCK, RR_DCK_FINE, 0)?;
        rf::write_rf(io, path, RR_MOD, RR_MOD_MASK, RR_MOD_V_RX)?;
        rf::write_rf(io, path, RR_DCK1, RR_DCK1_CLR, 0)?;
        rf::write_rf(io, path, RR_DCK, RR_DCK_LV, 0)?;
        rf::write_rf(io, path, RR_DCK, RR_DCK_LV, 1)?;
        io.delay_us(1000);
        rf::write_rf(io, path, RR_DCK, RR_DCK_FINE, dck_tune)?;
        rf::write_rf(io, path, RR_RSV1, RFREG_MASK, reg5)?;
    }
    h2creg::resume_sch_tx(io, regs, tx_en)?;
    coex::rfk_notify_variant(io, Variant::Rtl8852B, false)?;
    Ok(timed_out)
}

#[cfg(test)]
mod tests;
