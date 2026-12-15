// SPDX-License-Identifier: GPL-2.0-or-later AND GPL-2.0-only
// RNDIS host messages adapted from Linux drivers/net/usb/rndis_host.c,
// include/linux/usb/rndis_host.h (Copyright (C) 2005 by David Brownell) and
// include/linux/rndis.h.
//! Remote NDIS over USB, the link most Android phones offer for USB
//! tethering, as Linux `rndis_host` drives it.
//!
//! The function is a CDC-like pair: a control interface (02/02/ff, e0/01/03
//! or ef/04/01) with one interrupt IN endpoint, and a CDC data interface
//! with two bulk endpoints at alternate setting 0. Control messages go out
//! with SEND_ENCAPSULATED_COMMAND and their completions come back with
//! GET_ENCAPSULATED_RESPONSE on the control interface ([`command`]). Attach
//! sends INITIALIZE, queries the physical medium (a wireless RNDIS adapter
//! is not a phone link, and the query is optional) and the 802.3 permanent
//! address, then sets the packet filter. Every data transfer carries packet
//! messages: the 44-byte header ([`HEADER`]) then one Ethernet frame. A
//! received transfer may batch several ([`decode`]); each sent frame is one
//! message ([`encode`]).
use crate::{block::BlockError, net::Mac};
use alloc::vec::Vec;

/// The control interface's class, subclass and protocol triples Linux
/// `rndis_host` takes: RNDIS as the unofficial CDC ACM variant, RNDIS for
/// tethering (wireless controller class), and RNDIS over Ethernet.
pub const INTERFACES: [(u8, u8, u8); 3] =
    [(0x02, 0x02, 0xff), (0xe0, 0x01, 0x03), (0xef, 0x04, 0x01)];

pub fn matches(class: u8, subclass: u8, protocol: u8) -> bool {
    INTERFACES.contains(&(class, subclass, protocol))
}

pub const SEND_ENCAPSULATED_COMMAND: u8 = 0x00;
pub const GET_ENCAPSULATED_RESPONSE: u8 = 0x01;
/// Windows' response buffer size, which Linux copies.
pub const CONTROL_BUFFER_SIZE: u16 = 1025;
/// Response polls per command, each after the last waited [`POLL_US`].
const POLLS: usize = 10;
pub const POLL_US: u64 = 40_000;

pub const MSG_PACKET: u32 = 0x0000_0001;
pub const MSG_INIT: u32 = 0x0000_0002;
pub const MSG_HALT: u32 = 0x0000_0003;
pub const MSG_QUERY: u32 = 0x0000_0004;
pub const MSG_SET: u32 = 0x0000_0005;
pub const MSG_RESET: u32 = 0x0000_0006;
pub const MSG_INDICATE: u32 = 0x0000_0007;
pub const MSG_KEEPALIVE: u32 = 0x0000_0008;
pub const MSG_COMPLETION: u32 = 0x8000_0000;
pub const STATUS_SUCCESS: u32 = 0;

pub const OID_802_3_PERMANENT_ADDRESS: u32 = 0x0101_0101;
pub const OID_GEN_CURRENT_PACKET_FILTER: u32 = 0x0001_010e;
pub const OID_GEN_PHYSICAL_MEDIUM: u32 = 0x0001_0202;
const PHYSICAL_MEDIUM_WIRELESS_LAN: u32 = 1;
/// Directed, broadcast, all-multicast and promiscuous, Linux's
/// RNDIS_DEFAULT_FILTER.
pub const DEFAULT_FILTER: u32 = 0x01 | 0x08 | 0x04 | 0x20;

/// A packet message's header, `struct rndis_data_hdr`.
pub const HEADER: usize = 44;
/// The Ethernet header plus [`HEADER`], Linux's `hard_header_len`.
const HARD_HEADER: usize = 14 + HEADER;
/// Linux's `hard_mtu`: a 1500-byte MTU plus [`HARD_HEADER`].
const HARD_MTU: usize = 1500 + HARD_HEADER;

fn word(bytes: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(bytes.get(at..at + 4)?.try_into().ok()?))
}

fn message(words: &[u32]) -> Vec<u8> {
    words.iter().flat_map(|word| word.to_le_bytes()).collect()
}

/// The receive transfer size Linux `generic_rndis_bind` computes, and tells
/// the device in INITIALIZE: [`HARD_MTU`] plus one more than the bulk OUT
/// packet size, rounded down to a whole packet.
pub fn receive_size(max_packet: u16) -> usize {
    let packet = usize::from(max_packet & 0x7ff).max(1).next_power_of_two();
    (HARD_MTU + packet + 1) & !(packet - 1)
}

/// REMOTE_NDIS_INITIALIZE_MSG, version 1.0.
pub fn initialize(request: u32, max_transfer: u32) -> Vec<u8> {
    message(&[MSG_INIT, 24, request, 1, 0, max_transfer])
}

/// REMOTE_NDIS_QUERY_MSG with `in_len` zero bytes of input, as Linux
/// `rndis_query` sends it.
pub fn query(request: u32, oid: u32, in_len: u32) -> Vec<u8> {
    let mut bytes = message(&[MSG_QUERY, 28 + in_len, request, oid, in_len, 20, 0]);
    bytes.resize(28 + in_len as usize, 0);
    bytes
}

/// REMOTE_NDIS_SET_MSG of one 32-bit value.
pub fn set(request: u32, oid: u32, value: u32) -> Vec<u8> {
    message(&[MSG_SET, 32, request, oid, 4, 20, 0, value])
}

/// REMOTE_NDIS_KEEPALIVE_CMPLT answering the device's keepalive `request`.
pub fn keepalive_complete(request: u32) -> Vec<u8> {
    message(&[MSG_KEEPALIVE | MSG_COMPLETION, 16, request, STATUS_SUCCESS])
}

/// What the encapsulated control channel of one RNDIS function does.
pub trait Channel {
    /// SEND_ENCAPSULATED_COMMAND.
    fn send(&mut self, message: &[u8]) -> Result<(), BlockError>;
    /// GET_ENCAPSULATED_RESPONSE of up to [`CONTROL_BUFFER_SIZE`] bytes.
    fn response(&mut self) -> Result<Vec<u8>, BlockError>;
    /// Wait [`POLL_US`] before the next poll.
    fn pause(&mut self) -> Result<(), BlockError>;
}

/// One function's control conversation: Linux's transaction IDs, which start
/// at 1 and skip 0.
pub struct Conversation {
    xid: u32,
}

impl Default for Conversation {
    fn default() -> Self {
        Self::new()
    }
}

impl Conversation {
    pub fn new() -> Self {
        Self { xid: 0 }
    }

    fn next(&mut self) -> u32 {
        let mut xid = self.xid;
        self.xid = self.xid.wrapping_add(1);
        if xid == 0 {
            xid = self.xid;
            self.xid = self.xid.wrapping_add(1);
        }
        xid
    }

    /// Linux `rndis_command`: send `message` (its request ID filled in,
    /// except for HALT and RESET) and poll for its completion up to ten
    /// times, 40 ms apart. A keepalive from the device is answered and an
    /// indication skipped while waiting; a reply to another request, a
    /// failed poll (a stall: nothing ready yet) and anything else are
    /// polled past. The completion, at least 16 bytes, is returned when its
    /// status is success.
    pub fn command(
        &mut self,
        channel: &mut dyn Channel,
        mut message: Vec<u8>,
    ) -> Result<Vec<u8>, BlockError> {
        let kind = word(&message, 0).ok_or(BlockError::Unsupported("RNDIS message too short"))?;
        let xid = word(&message, 8).unwrap_or(0);
        let xid = if kind != MSG_RESET && kind != MSG_HALT && message.len() >= 12 {
            let xid = self.next();
            message[8..12].copy_from_slice(&xid.to_le_bytes());
            xid
        } else {
            xid
        };
        channel.send(&message)?;
        let completion = kind | MSG_COMPLETION;
        for _ in 0..POLLS {
            if let Ok(mut reply) = channel.response()
                && reply.len() >= 8
            {
                // Linux reads a zeroed buffer past a short reply.
                if reply.len() < 16 {
                    reply.resize(16, 0);
                }
                let received = word(&reply, 0).unwrap_or(0);
                if received == completion {
                    if word(&reply, 8) == Some(xid) {
                        if completion == MSG_RESET | MSG_COMPLETION
                            || word(&reply, 12) == Some(STATUS_SUCCESS)
                        {
                            return Ok(reply);
                        }
                        return Err(BlockError::Unsupported("RNDIS request refused"));
                    }
                } else if received == MSG_KEEPALIVE {
                    let request = word(&reply, 8).unwrap_or(0);
                    // Linux only logs a keepalive answer that fails.
                    let _ = channel.send(&keepalive_complete(request));
                }
            }
            channel.pause()?;
        }
        Err(BlockError::Timeout)
    }

    /// QUERY `oid` and return its answer, which must be `expected` bytes
    /// when given (Linux `rndis_query`).
    pub fn query(
        &mut self,
        channel: &mut dyn Channel,
        oid: u32,
        in_len: u32,
        expected: Option<usize>,
    ) -> Result<Vec<u8>, BlockError> {
        let reply = self.command(channel, query(0, oid, in_len))?;
        let malformed = BlockError::Unsupported("RNDIS query answer outside its message");
        let len = word(&reply, 16).ok_or(malformed.clone())? as usize;
        let offset = word(&reply, 20).ok_or(malformed.clone())? as usize;
        let start = offset.checked_add(8).ok_or(malformed.clone())?;
        let answer = start
            .checked_add(len)
            .and_then(|end| reply.get(start..end))
            .ok_or(malformed)?;
        if expected.is_some_and(|expected| expected != len) {
            return Err(BlockError::Unsupported(
                "RNDIS query answer of another length",
            ));
        }
        Ok(answer.to_vec())
    }
}

/// What INITIALIZE and the queries found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Started {
    /// The largest message the device takes, `max_transfer_size`.
    pub max_transfer: usize,
    /// The 802.3 permanent address, the link's own.
    pub mac: Mac,
}

/// Linux `generic_rndis_bind` up to the packet filter: INITIALIZE with our
/// `receive` size, then the optional physical medium and the permanent
/// address.
pub fn start(
    conversation: &mut Conversation,
    channel: &mut dyn Channel,
    receive: usize,
) -> Result<Started, BlockError> {
    let reply = conversation.command(channel, initialize(0, receive as u32))?;
    let max_transfer = word(&reply, 36)
        .ok_or(BlockError::Unsupported("RNDIS initialize answer too short"))?
        as usize;
    // Linux lowers its MTU for a device below the full frame; here a frame
    // above the device's size is refused when sent.
    if max_transfer <= HARD_HEADER {
        return Err(BlockError::Unsupported(
            "RNDIS device takes no Ethernet frame",
        ));
    }
    let medium = conversation
        .query(channel, OID_GEN_PHYSICAL_MEDIUM, 4, Some(4))
        .ok()
        .and_then(|answer| word(&answer, 0));
    if medium == Some(PHYSICAL_MEDIUM_WIRELESS_LAN) {
        return Err(BlockError::Unsupported(
            "RNDIS wireless LAN adapter, not a tethering link",
        ));
    }
    let answer = conversation.query(channel, OID_802_3_PERMANENT_ADDRESS, 48, Some(6))?;
    let mut mac = Mac([0; 6]);
    mac.0.copy_from_slice(&answer);
    Ok(Started { max_transfer, mac })
}

/// Set Linux's default packet filter, which starts data transfers.
pub fn filter(
    conversation: &mut Conversation,
    channel: &mut dyn Channel,
) -> Result<(), BlockError> {
    conversation
        .command(
            channel,
            set(0, OID_GEN_CURRENT_PACKET_FILTER, DEFAULT_FILTER),
        )
        .map(|_| ())
}

/// Write `frame` as one packet message at the start of `out`, as Linux
/// `rndis_tx_fixup` does, and return its length; `None` when it does not fit.
pub fn encode(frame: &[u8], out: &mut [u8]) -> Option<usize> {
    let length = HEADER.checked_add(frame.len())?;
    let out = out.get_mut(..length)?;
    let header = message(&[
        MSG_PACKET,
        length as u32,
        (HEADER - 8) as u32,
        frame.len() as u32,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
    ]);
    out[..HEADER].copy_from_slice(&header);
    out[HEADER..].copy_from_slice(frame);
    Some(length)
}

/// The frames of one received transfer, as Linux `rndis_rx_fixup` splits
/// a batch, and whether a damaged message ended it early (the frames before
/// it are kept). A transfer shorter than an Ethernet header in a packet
/// message is damaged whole; an empty one carries nothing; bytes too few
/// for another header after the last message are its padding.
pub fn decode(transfer: &[u8]) -> (Vec<&[u8]>, bool) {
    let mut frames = Vec::new();
    if transfer.is_empty() {
        return (frames, false);
    }
    if transfer.len() < HARD_HEADER {
        return (frames, true);
    }
    let mut rest = transfer;
    while rest.len() >= HEADER {
        let field = |at| word(rest, at).unwrap_or(0) as usize;
        let (kind, length, offset, data) = (field(0), field(4), field(8), field(12));
        let end = offset.checked_add(data).and_then(|end| end.checked_add(8));
        let Some(end) =
            end.filter(|end| kind == MSG_PACKET as usize && length <= rest.len() && *end <= length)
        else {
            return (frames, true);
        };
        frames.push(&rest[end - data..end]);
        rest = &rest[length..];
    }
    (frames, false)
}

#[cfg(test)]
mod tests;
