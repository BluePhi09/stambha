use super::*;
use alloc::{collections::VecDeque, vec};

#[test]
fn control_interfaces_are_the_three_linux_rndis_host_takes() {
    assert!(matches(0x02, 0x02, 0xff));
    assert!(matches(0xe0, 0x01, 0x03));
    assert!(matches(0xef, 0x04, 0x01));
    // Bluetooth (e0/01/01), CDC ACM (02/02/01) and ECM are not RNDIS.
    assert!(!matches(0xe0, 0x01, 0x01));
    assert!(!matches(0x02, 0x02, 0x01));
    assert!(!matches(0x02, 0x06, 0x00));
}

#[test]
fn receive_size_is_linux_rx_urb_size() {
    // (1558 + maxpacket + 1) rounded down to a whole packet.
    assert_eq!(receive_size(512), 2048);
    assert_eq!(receive_size(1024), 2048);
    assert_eq!(receive_size(64), 1600);
}

#[test]
fn control_messages_are_byte_exact() {
    assert_eq!(
        initialize(1, 2048),
        [
            2, 0, 0, 0, 24, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 8, 0, 0
        ]
    );
    let mut expected = vec![
        4, 0, 0, 0, 76, 0, 0, 0, 3, 0, 0, 0, 1, 1, 1, 1, 48, 0, 0, 0, 20, 0, 0, 0, 0, 0, 0, 0,
    ];
    expected.resize(76, 0);
    assert_eq!(query(3, OID_802_3_PERMANENT_ADDRESS, 48), expected);
    assert_eq!(
        set(4, OID_GEN_CURRENT_PACKET_FILTER, DEFAULT_FILTER),
        [
            5, 0, 0, 0, 32, 0, 0, 0, 4, 0, 0, 0, 0x0e, 1, 1, 0, 4, 0, 0, 0, 20, 0, 0, 0, 0, 0, 0,
            0, 0x2d, 0, 0, 0
        ]
    );
    assert_eq!(
        keepalive_complete(0x77),
        [8, 0, 0, 0x80, 16, 0, 0, 0, 0x77, 0, 0, 0, 0, 0, 0, 0]
    );
}

#[test]
fn packet_messages_are_byte_exact() {
    let frame: Vec<u8> = (0..20).collect();
    let mut out = [0xa5u8; 128];
    assert_eq!(encode(&frame, &mut out), Some(64));
    let mut expected = vec![1, 0, 0, 0, 64, 0, 0, 0, 36, 0, 0, 0, 20, 0, 0, 0];
    expected.resize(HEADER, 0);
    expected.extend_from_slice(&frame);
    assert_eq!(&out[..64], expected.as_slice());
    assert_eq!(out[64], 0xa5);
    assert_eq!(encode(&frame, &mut out[..63]), None);
}

fn packet(frame: &[u8]) -> Vec<u8> {
    let mut bytes = vec![0; HEADER + frame.len()];
    encode(frame, &mut bytes).unwrap();
    bytes
}

#[test]
fn received_batches_split_into_their_frames() {
    let first: Vec<u8> = (0..60).collect();
    let second: Vec<u8> = (100..164).collect();
    let mut batch = packet(&first);
    batch.extend(packet(&second));
    let (frames, damaged) = decode(&batch);
    assert_eq!(frames, [first.as_slice(), second.as_slice()]);
    assert!(!damaged);
    // A trailing pad byte after the last message is no message.
    batch.push(0);
    assert_eq!(
        decode(&batch),
        (vec![first.as_slice(), second.as_slice()], false)
    );
    // Out-of-band space between header and data is skipped by data_offset.
    let mut spaced = vec![0u8; HEADER + 8 + first.len()];
    spaced[..16].copy_from_slice(&[1, 0, 0, 0, 112, 0, 0, 0, 44, 0, 0, 0, 60, 0, 0, 0]);
    spaced[HEADER + 8..].copy_from_slice(&first);
    assert_eq!(decode(&spaced), (vec![first.as_slice()], false));
    assert_eq!(decode(&[]), (vec![], false));
}

#[test]
fn damaged_messages_end_the_transfer_but_keep_earlier_frames() {
    let frame: Vec<u8> = (0..60).collect();
    // Too short for an Ethernet frame in a packet message.
    assert_eq!(decode(&[1; 57]), (vec![], true));
    // Not a packet message.
    let mut other = packet(&frame);
    other[0] = 7;
    assert_eq!(decode(&other), (vec![], true));
    // A message longer than the transfer.
    let mut long = packet(&frame);
    long[4] += 1;
    assert_eq!(decode(&long), (vec![], true));
    // Data past the message's end, and an offset that overflows.
    let mut past = packet(&frame);
    past[12] += 1;
    assert_eq!(decode(&past), (vec![], true));
    let mut overflow = packet(&frame);
    overflow[8..12].copy_from_slice(&u32::MAX.to_le_bytes());
    assert_eq!(decode(&overflow), (vec![], true));
    let mut batch = packet(&frame);
    batch.extend(other);
    assert_eq!(decode(&batch), (vec![frame.as_slice()], true));
}

/// A scripted device: each answer is one GET_ENCAPSULATED_RESPONSE, an
/// error a stalled poll.
#[derive(Default)]
struct Script {
    sent: Vec<Vec<u8>>,
    answers: VecDeque<Result<Vec<u8>, BlockError>>,
    pauses: usize,
}

impl Channel for Script {
    fn send(&mut self, message: &[u8]) -> Result<(), BlockError> {
        self.sent.push(message.to_vec());
        Ok(())
    }
    fn response(&mut self) -> Result<Vec<u8>, BlockError> {
        self.answers.pop_front().unwrap_or(Err(BlockError::Timeout))
    }
    fn pause(&mut self) -> Result<(), BlockError> {
        self.pauses += 1;
        Ok(())
    }
}

fn completion(kind: u32, xid: u32, status: u32, rest: &[u32]) -> Vec<u8> {
    let mut words = vec![kind | MSG_COMPLETION, 0, xid, status];
    words.extend_from_slice(rest);
    words[1] = 4 * words.len() as u32;
    message(&words)
}

fn init_complete(xid: u32, max_transfer: u32) -> Vec<u8> {
    // version 1.0, flags, 802.3 medium, one packet per message, its
    // transfer size, alignment, no address family list.
    completion(MSG_INIT, xid, 0, &[1, 0, 1, 0, 1, max_transfer, 0, 0, 0])
}

fn query_complete(xid: u32, answer: &[u8]) -> Vec<u8> {
    let mut bytes = completion(MSG_QUERY, xid, 0, &[answer.len() as u32, 16]);
    bytes.extend_from_slice(answer);
    let length = bytes.len() as u32;
    bytes[4..8].copy_from_slice(&length.to_le_bytes());
    bytes
}

#[test]
fn start_initializes_queries_and_filters_as_generic_rndis_bind() {
    let mut script = Script::default();
    script.answers.extend([
        Ok(init_complete(1, 1580)),
        Ok(query_complete(2, &0u32.to_le_bytes())),
        Ok(query_complete(3, &[0x2a, 0x11, 0x22, 0x33, 0x44, 0x55])),
        Ok(completion(MSG_SET, 4, 0, &[])),
    ]);
    let mut conversation = Conversation::new();
    let started = start(&mut conversation, &mut script, 2048).unwrap();
    assert_eq!(
        started,
        Started {
            max_transfer: 1580,
            mac: Mac([0x2a, 0x11, 0x22, 0x33, 0x44, 0x55]),
        }
    );
    filter(&mut conversation, &mut script).unwrap();
    assert_eq!(
        script.sent,
        [
            initialize(1, 2048),
            query(2, OID_GEN_PHYSICAL_MEDIUM, 4),
            query(3, OID_802_3_PERMANENT_ADDRESS, 48),
            set(4, OID_GEN_CURRENT_PACKET_FILTER, DEFAULT_FILTER),
        ]
    );
    assert_eq!(script.pauses, 0);
}

#[test]
fn polls_answer_keepalives_and_skip_indications_and_stale_replies() {
    let mut script = Script::default();
    script.answers.extend([
        Err(BlockError::Device { status: 6 }),
        Ok(message(&[MSG_KEEPALIVE, 12, 0x99])),
        Ok(message(&[MSG_INDICATE, 20, 0x4001_000b, 0, 0])),
        // A completion of an earlier request.
        Ok(init_complete(7, 1580)),
        Ok(init_complete(1, 1580)),
    ]);
    let reply = Conversation::new()
        .command(&mut script, initialize(0, 2048))
        .unwrap();
    assert_eq!(reply, init_complete(1, 1580));
    assert_eq!(script.sent, [initialize(1, 2048), keepalive_complete(0x99)]);
    assert_eq!(script.pauses, 4);
}

#[test]
fn refused_silent_and_malformed_answers_fail() {
    let mut script = Script::default();
    script
        .answers
        .push_back(Ok(completion(MSG_INIT, 1, 0xc000_0001, &[])));
    assert_eq!(
        Conversation::new().command(&mut script, initialize(0, 2048)),
        Err(BlockError::Unsupported("RNDIS request refused"))
    );
    let mut script = Script::default();
    assert_eq!(
        Conversation::new().command(&mut script, initialize(0, 2048)),
        Err(BlockError::Timeout)
    );
    assert_eq!(script.pauses, 10);
    // An address answer of the wrong length or outside its message.
    for answer in [query_complete(1, &[1, 2, 3, 4, 5]), {
        let mut bytes = query_complete(1, &[1, 2, 3, 4, 5, 6]);
        bytes[20] = 200;
        bytes
    }] {
        let mut script = Script::default();
        script.answers.push_back(Ok(answer));
        assert!(
            Conversation::new()
                .query(&mut script, OID_802_3_PERMANENT_ADDRESS, 48, Some(6))
                .is_err()
        );
    }
}

#[test]
fn medium_query_is_optional_but_a_wireless_adapter_is_refused() {
    // The medium query stalls every poll: the address still follows.
    let mut script = Script::default();
    script.answers.push_back(Ok(init_complete(1, 1580)));
    script
        .answers
        .extend((0..10).map(|_| Err(BlockError::Device { status: 6 })));
    script
        .answers
        .push_back(Ok(query_complete(3, &[2, 0, 0, 0, 0, 1])));
    let started = start(&mut Conversation::new(), &mut script, 2048).unwrap();
    assert_eq!(started.mac, Mac([2, 0, 0, 0, 0, 1]));
    let mut script = Script::default();
    script.answers.extend([
        Ok(init_complete(1, 1580)),
        Ok(query_complete(2, &1u32.to_le_bytes())),
    ]);
    assert_eq!(
        start(&mut Conversation::new(), &mut script, 2048),
        Err(BlockError::Unsupported(
            "RNDIS wireless LAN adapter, not a tethering link"
        ))
    );
    let mut script = Script::default();
    script.answers.push_back(Ok(init_complete(1, 58)));
    assert_eq!(
        start(&mut Conversation::new(), &mut script, 2048),
        Err(BlockError::Unsupported(
            "RNDIS device takes no Ethernet frame"
        ))
    );
}
