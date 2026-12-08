extern crate std;

use crate::{
    Ats, Error, Interface, Key, KeyType, Mfrc522, Uid, access_bits,
    consts::{PCDCommand, PCDRegister},
    mifare::value_block,
    pcd::{crc_a, timer_values},
};
use core::{
    cell::Cell,
    future::Future,
    pin::pin,
    task::{Context, Poll, Waker},
    time::Duration,
};
use std::{collections::VecDeque, vec::Vec};

/// CRC the mock "coprocessor" always reports.
const CRC: [u8; 2] = [0xAA, 0xBB];
/// `valid_bits` marker for an answer where the card stays silent (TimerIRq).
const SILENT: u8 = 0xFF;

/// Register-map mock: every command completes instantly. Each `Transceive` pops the next
/// `(fifo, valid_bits)` answer (the last one repeats); register and FIFO writes are recorded.
struct Mock {
    regs: [u8; 64],
    answers: VecDeque<(Vec<u8>, u8)>,
    fifo: Vec<u8>,
    fifo_writes: Vec<Vec<u8>>,
    writes: Vec<(u8, u8)>,
}

impl Mock {
    fn answering(answers: &[(&[u8], u8)]) -> Self {
        Self::new(answers.iter().map(|(f, v)| (f.to_vec(), *v)).collect())
    }

    fn new(answers: VecDeque<(Vec<u8>, u8)>) -> Self {
        let mut regs = [0; 64];
        regs[PCDRegister::ComIrqReg as usize] = 0x30; // RxIRq | IdleIRq
        regs[PCDRegister::DivIrqReg as usize] = 0x04; // CRCIRq
        regs[PCDRegister::CRCResultRegL as usize] = CRC[0];
        regs[PCDRegister::CRCResultRegH as usize] = CRC[1];
        Self {
            regs,
            answers,
            fifo: Vec::new(),
            fifo_writes: Vec::new(),
            writes: Vec::new(),
        }
    }

    fn next_answer(&mut self) {
        let answer = match self.answers.len() {
            0 => return,
            1 => self.answers[0].clone(),
            _ => self.answers.pop_front().unwrap_or_default(),
        };
        self.regs[PCDRegister::ComIrqReg as usize] = if answer.1 == SILENT { 0x01 } else { 0x30 };
        self.regs[PCDRegister::FIFOLevelReg as usize] = answer.0.len() as u8;
        self.regs[PCDRegister::ControlReg as usize] = answer.1;
        self.fifo = answer.0;
    }
}

impl Interface for Mock {
    async fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), Error> {
        self.writes.push((reg, val));
        if reg == PCDRegister::CommandReg && val == PCDCommand::Transceive {
            self.next_answer();
        }
        Ok(())
    }

    async fn write_regs(&mut self, reg: u8, values: &[u8]) -> Result<(), Error> {
        if reg == PCDRegister::FIFODataReg {
            self.fifo_writes.push(values.to_vec());
        }
        Ok(())
    }

    async fn read_reg(&mut self, reg: u8) -> Result<u8, Error> {
        Ok(self.regs[reg as usize])
    }

    async fn read_regs(&mut self, _reg: u8, out: &mut [u8], _rx_align: u8) -> Result<(), Error> {
        out.copy_from_slice(&self.fifo[..out.len()]);
        Ok(())
    }
}

/// The mock never returns Pending, so a single poll drives any future to completion.
fn block_on<F: Future>(fut: F) -> F::Output {
    let mut fut = pin!(fut);
    match fut.as_mut().poll(&mut Context::from_waker(Waker::noop())) {
        Poll::Ready(out) => out,
        Poll::Pending => panic!("mock future pended"),
    }
}

fn rfid(answers: &[(&[u8], u8)]) -> Mfrc522<Mock> {
    Mfrc522::with_clock(Mock::answering(answers), || 0)
}

const ACK: (&[u8], u8) = (&[0x0A], 4);

#[test]
fn uid_accessors() {
    let uid = Uid {
        bytes: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10],
        len: 7,
        sak: 0x08,
    };
    assert_eq!(uid.as_bytes(), &[1, 2, 3, 4, 5, 6, 7]);
    assert_eq!(uid.to_u128(), 0x07_0605_0403_0201);
    assert_eq!(uid.card_type(), crate::CardType::Mifare1K);

    let broken = Uid { len: 255, ..uid };
    assert_eq!(broken.as_bytes().len(), 10);
}

#[test]
fn select_4_byte_uid() {
    let mut rfid = rfid(&[
        (&[0xDE, 0xAD, 0xBE, 0xEF, 0xDE ^ 0xAD ^ 0xBE ^ 0xEF], 0), // anticollision: UID + BCC
        (&[0x08, CRC[0], CRC[1]], 0),                              // select: SAK + CRC
    ]);
    let uid = block_on(rfid.select()).unwrap();
    assert_eq!(uid.as_bytes(), &[0xDE, 0xAD, 0xBE, 0xEF]);
    assert_eq!(uid.sak(), 0x08);
}

#[test]
fn select_rejects_bad_sak_crc() {
    let mut rfid = rfid(&[(&[1, 2, 3, 4, 4], 0), (&[0x08, 0x00, 0x00], 0)]);
    assert_eq!(block_on(rfid.select()), Err(Error::Crc));
}

#[test]
fn oversized_fifo_is_buffer_too_small() {
    // REQA expects a 2-byte ATQA, the chip claims 10 bytes
    let mut rfid = rfid(&[(&[0; 10], 0)]);
    assert_eq!(block_on(rfid.request_a()), Err(Error::BufferTooSmall));
}

#[test]
fn authenticate_rejects_short_uid() {
    let mut rfid = rfid(&[]);
    let uid = Uid {
        bytes: [0; 10],
        len: 2,
        sak: 0,
    };
    assert_eq!(
        block_on(rfid.authenticate(KeyType::A, 0, &Key::DEFAULT, &uid)),
        Err(Error::InvalidArgument)
    );
}

#[test]
fn read_block_returns_data_and_checks_length() {
    let mut answer = [7u8; 18];
    answer[16..].copy_from_slice(&CRC);
    let mut ok = rfid(&[(&answer, 0)]);
    assert_eq!(block_on(ok.read_block(4)), Ok([7; 16]));

    let mut short = rfid(&[(&[1, 2, CRC[0], CRC[1]], 0)]);
    assert_eq!(block_on(short.read_block(4)), Err(Error::Communication));

    let mut nack = rfid(&[(&[0x04], 4)]);
    assert_eq!(block_on(nack.read_block(4)), Err(Error::Nack));
}

#[test]
fn write_value_uses_value_block_layout() {
    let mut rfid = rfid(&[ACK]);
    block_on(rfid.write_value(5, 0x1234_5678)).unwrap();

    // FIFO writes: [crc(cmd), cmd+crc, crc(data), data+crc] -> data frame is the last one
    let frame = rfid.release().fifo_writes.pop().unwrap();
    assert_eq!(frame[..16], value_block(5, 0x1234_5678));
    assert_eq!(
        value_block(5, -1),
        [
            0xFF, 0xFF, 0xFF, 0xFF, 0, 0, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF, 5, !5, 5, !5
        ]
    );
}

#[test]
fn value_ops_accept_silent_operand_step() {
    // command ACKed, operand answered with silence like a real card
    let mut acked = rfid(&[ACK, (&[], SILENT)]);
    assert_eq!(block_on(acked.increment(4, 1)), Ok(()));

    // a silent card on the command step is still a timeout
    let mut silent = rfid(&[(&[], SILENT)]);
    assert_eq!(block_on(silent.decrement(4, 1)), Err(Error::Timeout));
}

#[test]
fn presence_maps_timeout_and_collision() {
    let mut present = rfid(&[(&[0x44, 0x00], 0)]);
    assert_eq!(block_on(present.is_new_card_present()), Ok(true));

    let mut mock = Mock::answering(&[(&[0x44, 0x00], 0)]);
    mock.regs[PCDRegister::ErrorReg as usize] = 0x08; // CollErr
    assert_eq!(
        block_on(Mfrc522::with_clock(mock, || 0).is_new_card_present()),
        Ok(true)
    );

    let mut silent = rfid(&[(&[], SILENT)]);
    assert_eq!(block_on(silent.is_new_card_present()), Ok(false));
}

#[test]
fn access_bits_transport_configuration() {
    // factory trailer access bytes FF 07 80
    assert_eq!(access_bits(0, 0, 0, 1), [0xFF, 0x07, 0x80]);
}

// ISO-DEP: the card's frames are scripted with a real CRC_A (the reader checks it in software)

/// Android-like ATS: FSCI 8 (256), TA 80, TB 70 (FWI 7, SFGI 0), TC 02.
const PHONE_ATS: &[u8] = &[0x05, 0x78, 0x80, 0x70, 0x02];
/// An empty answer stands for a card that stays silent.
const NOTHING: &[u8] = &[];

fn with_crc(frame: &[u8]) -> Vec<u8> {
    let mut frame = frame.to_vec();
    frame.extend_from_slice(&crc_a(&frame));
    frame
}

/// A reader whose card answers with `frames`, CRC_A added.
fn card(frames: &[&[u8]]) -> Mfrc522<Mock> {
    card_with_clock(frames, || 0)
}

fn card_with_clock(frames: &[&[u8]], now_us: fn() -> u64) -> Mfrc522<Mock> {
    let answers = frames
        .iter()
        .map(|f| match f.is_empty() {
            true => (Vec::new(), SILENT),
            false => (with_crc(f), 0),
        })
        .collect();
    Mfrc522::with_clock(Mock::new(answers), now_us)
}

/// The frames the reader sent, CRC_A checked and removed.
fn sent(mock: &Mock) -> Vec<Vec<u8>> {
    mock.fifo_writes
        .iter()
        .map(|f| {
            let (data, crc) = f.split_at(f.len() - 2);
            assert_eq!(crc, crc_a(data), "CRC_A of {data:02X?}");
            data.to_vec()
        })
        .collect()
}

/// The timeouts the chip's timer was programmed with, as register values.
fn timer_writes(mock: &Mock) -> Vec<[u8; 4]> {
    let values: Vec<u8> = mock
        .writes
        .iter()
        .filter(|(reg, _)| (PCDRegister::TModeReg..=PCDRegister::TReloadRegL).contains(reg))
        .map(|&(_, val)| val)
        .collect();
    values.chunks(4).map(|c| c.try_into().unwrap()).collect()
}

/// A clock that moves 10 ms on every reading.
fn ticking_clock() -> u64 {
    std::thread_local! {
        static NOW: Cell<u64> = const { Cell::new(0) };
    }
    NOW.with(|now| {
        let t = now.get();
        now.set(t + 10_000);
        t
    })
}

const SECOND: Duration = Duration::from_secs(1);
/// Timer of an FWI 7 card: FWT + ΔFWT.
const FWI7_US: u32 = 38_665 + 3_625;

#[test]
fn crc_a_of_known_frames() {
    assert_eq!(crc_a(&[0x50, 0x00]), [0x57, 0xCD]); // HLTA
    assert_eq!(crc_a(&[0xE0, 0x50]), [0xBC, 0xA5]); // RATS
    assert_eq!(crc_a(&[0x00, 0x00]), [0xA0, 0x1E]);
}

#[test]
fn timer_values_match_init_and_scale() {
    assert_eq!(timer_values(25_000), [0x80, 0xA9, 0x03, 0xE8]);
    assert_eq!(timer_values(81_000), [0x80, 0xA9, 0x0C, 0xA8]); // 3240 × 25 µs
    // past 1.6 s: 604 µs ticks
    assert_eq!(timer_values(5_000_000), [0x8F, 0xFF, 0x20, 0x56]);
    assert_eq!(timer_values(0), [0x80, 0xA9, 0x00, 0x01]);
}

#[test]
fn ats_parsing() {
    let phone = Ats::parse(PHONE_ATS).unwrap();
    assert_eq!((phone.fsci(), phone.fsc()), (8, 256));
    assert_eq!((phone.fwi(), phone.sfgi()), (7, 0));
    assert_eq!(
        (phone.ta(), phone.tb(), phone.tc()),
        (Some(0x80), Some(0x70), Some(0x02))
    );
    assert_eq!(phone.fwt(), Duration::from_micros(38_665));
    assert_eq!(phone.sfgt(), Duration::ZERO);
    assert!(phone.historical_bytes().is_empty());
    assert_eq!(phone.as_bytes(), PHONE_ATS);

    let desfire = Ats::parse(&[0x06, 0x75, 0x77, 0x81, 0x02, 0x80]).unwrap();
    assert_eq!((desfire.fsc(), desfire.fwi(), desfire.sfgi()), (64, 8, 1));
    assert_eq!(desfire.fwt(), Duration::from_micros(77_329));
    assert_eq!(desfire.sfgt(), Duration::from_micros(661));
    assert_eq!(desfire.historical_bytes(), &[0x80]);

    // TL alone: the defaults
    let bare = Ats::parse(&[0x01]).unwrap();
    assert_eq!(
        (bare.fsc(), bare.fwi(), bare.sfgi(), bare.tb()),
        (32, 4, 0, None)
    );

    // T0 without interface bytes, then historical bytes
    let t0_only = Ats::parse(&[0x04, 0x05, 0xAB, 0xCD]).unwrap();
    assert_eq!((t0_only.fsc(), t0_only.ta()), (64, None));
    assert_eq!(t0_only.historical_bytes(), &[0xAB, 0xCD]);

    assert_eq!(Ats::parse(&[]), Err(Error::Protocol));
    assert_eq!(Ats::parse(&[0x05, 0x78, 0x80]), Err(Error::Protocol)); // shorter than TL
    assert_eq!(Ats::parse(&[0x03, 0x70, 0x80]), Err(Error::Protocol)); // T0 promises 3 bytes
}

#[test]
fn rats_and_simple_exchange() {
    let mut rfid = card(&[PHONE_ATS, &[0x02, 0x90, 0x00]]);
    let mut response = [0; 8];
    {
        let mut iso = block_on(rfid.iso_dep()).unwrap();
        assert_eq!(iso.ats().fwi(), 7);
        let len = block_on(iso.exchange(&[0x00, 0xA4, 0x04, 0x00], &mut response, SECOND));
        assert_eq!(len, Ok(2));
    }
    assert_eq!(response[..2], [0x90, 0x00]);

    let mock = rfid.release();
    assert_eq!(
        sent(&mock),
        [vec![0xE0, 0x50], vec![0x02, 0x00, 0xA4, 0x04, 0x00]]
    );
    // the FWT for the block, then back to init's 25 ms
    assert_eq!(
        timer_writes(&mock),
        [timer_values(FWI7_US), timer_values(25_000)]
    );
}

#[test]
fn block_numbers_toggle() {
    let mut rfid = card(&[
        PHONE_ATS,
        &[0x02, 0x90, 0x00],
        &[0x03, 0x90, 0x00],
        &[0x02, 0x90, 0x00],
        &[0x02, 0x90, 0x00], // stale block number: invalid, answered with R(NAK)
        &[0x03, 0x6A, 0x82],
    ]);
    let mut response = [0; 8];
    {
        let mut iso = block_on(rfid.iso_dep()).unwrap();
        for _ in 0..4 {
            assert_eq!(
                block_on(iso.exchange(&[0xAA], &mut response, SECOND)),
                Ok(2)
            );
        }
    }
    assert_eq!(response[..2], [0x6A, 0x82]);

    let pcbs: Vec<u8> = sent(&rfid.release()).iter().skip(1).map(|f| f[0]).collect();
    assert_eq!(pcbs, [0x02, 0x03, 0x02, 0x03, 0xB3]);
}

#[test]
fn chained_answer_is_acknowledged() {
    // a 66-byte SIGN answer over two I-blocks: 61 + 5 bytes
    let answer: Vec<u8> = (0..66).collect();
    let mut first = vec![0x12];
    first.extend_from_slice(&answer[..61]);
    let mut second = vec![0x03];
    second.extend_from_slice(&answer[61..]);
    assert_eq!(with_crc(&first).len(), 64); // the frame fills the FIFO, CRC_A included

    let mut rfid = card(&[PHONE_ATS, &first, &second, &[0x02, 0x90, 0x00]]);
    let mut response = [0; 80];
    {
        let mut iso = block_on(rfid.iso_dep()).unwrap();
        let sign = [0x80, 0x53, 0x00, 0x00, 0x14];
        assert_eq!(block_on(iso.exchange(&sign, &mut response, SECOND)), Ok(66));
        // the next exchange is block 0 again
        assert_eq!(block_on(iso.exchange(&[0xAA], &mut [0; 2], SECOND)), Ok(2));
    }
    assert_eq!(response[..66], answer[..]);

    let frames = sent(&rfid.release());
    assert_eq!(frames[2], [0xA3]); // R(ACK), block number already toggled
    assert_eq!(frames[3], [0x02, 0xAA]);
}

#[test]
fn chained_command() {
    // FSCI 0: 16-byte frames, 13 bytes of INF
    let mut rfid = card(&[
        &[0x05, 0x70, 0x80, 0x70, 0x02],
        &[0xA2],
        &[0x03, 0x90, 0x00],
    ]);
    let command: Vec<u8> = (0..20).collect();
    {
        let mut iso = block_on(rfid.iso_dep()).unwrap();
        assert_eq!(block_on(iso.exchange(&command, &mut [0; 2], SECOND)), Ok(2));
    }

    let frames = sent(&rfid.release());
    assert_eq!(frames[1][0], 0x12);
    assert_eq!(frames[1][1..], command[..13]);
    assert_eq!(frames[2][0], 0x03);
    assert_eq!(frames[2][1..], command[13..]);
}

#[test]
fn wtx_is_granted_with_a_longer_timer() {
    let mut rfid = card(&[PHONE_ATS, &[0xF2, 0x03], &[0x02, 0x90, 0x00]]);
    {
        let mut iso = block_on(rfid.iso_dep()).unwrap();
        assert_eq!(block_on(iso.exchange(&[0xAA], &mut [0; 2], SECOND)), Ok(2));
    }

    let mock = rfid.release();
    assert_eq!(sent(&mock)[2], [0xF2, 0x03]);
    assert_eq!(
        timer_writes(&mock),
        [
            timer_values(FWI7_US),
            timer_values(3 * (FWI7_US - 3_625) + 3_625),
            timer_values(25_000)
        ]
    );
}

#[test]
fn timeout_and_crc_error_are_retried_with_nak() {
    let mut silent_once = card(&[PHONE_ATS, NOTHING, &[0x02, 0x90, 0x00]]);
    {
        let mut iso = block_on(silent_once.iso_dep()).unwrap();
        assert_eq!(block_on(iso.exchange(&[0xAA], &mut [0; 2], SECOND)), Ok(2));
    }
    assert_eq!(sent(&silent_once.release())[2], [0xB2]);

    let answers = [
        (with_crc(PHONE_ATS), 0),
        (vec![0x02, 0x90, 0x00, 0x12, 0x34], 0), // bad CRC_A
        (with_crc(&[0x02, 0x90, 0x00]), 0),
    ];
    let mut corrupted = Mfrc522::with_clock(Mock::new(answers.into()), || 0);
    {
        let mut iso = block_on(corrupted.iso_dep()).unwrap();
        assert_eq!(block_on(iso.exchange(&[0xAA], &mut [0; 2], SECOND)), Ok(2));
    }
    assert_eq!(sent(&corrupted.release())[2], [0xB2]);
}

#[test]
fn second_failure_gives_up() {
    let mut rfid = card(&[PHONE_ATS, NOTHING]);
    {
        let mut iso = block_on(rfid.iso_dep()).unwrap();
        assert_eq!(
            block_on(iso.exchange(&[0xAA], &mut [0; 2], SECOND)),
            Err(Error::Timeout)
        );
    }
    let mock = rfid.release();
    assert_eq!(sent(&mock).len(), 3); // RATS, I-block, one R(NAK)
    assert_eq!(timer_writes(&mock).last(), Some(&timer_values(25_000)));
}

#[test]
fn missed_i_block_is_sent_again() {
    // the card never got the I-block: it answers the R(NAK) with R(ACK) of its own number
    let mut rfid = card(&[PHONE_ATS, NOTHING, &[0xA3], &[0x02, 0x90, 0x00]]);
    {
        let mut iso = block_on(rfid.iso_dep()).unwrap();
        assert_eq!(block_on(iso.exchange(&[0xAA], &mut [0; 2], SECOND)), Ok(2));
    }
    let frames = sent(&rfid.release());
    assert_eq!(
        frames[1..],
        [vec![0x02, 0xAA], vec![0xB2], vec![0x02, 0xAA]]
    );
}

#[test]
fn deadline_expires_under_endless_wtx() {
    let mut rfid = card_with_clock(&[PHONE_ATS, &[0xF2, 0x01]], ticking_clock);
    {
        let mut iso = block_on(rfid.iso_dep()).unwrap();
        let res = block_on(iso.exchange(&[0xAA], &mut [0; 2], Duration::from_millis(500)));
        assert_eq!(res, Err(Error::DeadlineExceeded));
    }
    assert_eq!(
        timer_writes(&rfid.release()).last(),
        Some(&timer_values(25_000))
    );
}

#[test]
fn small_response_buffer() {
    let mut rfid = card(&[PHONE_ATS, &[0x02, 1, 2, 3, 0x90, 0x00]]);
    let mut iso = block_on(rfid.iso_dep()).unwrap();
    let res = block_on(iso.exchange(&[0xAA], &mut [0; 4], SECOND));
    assert_eq!(res, Err(Error::BufferTooSmall));
}

#[test]
fn deselect() {
    let mut rfid = card(&[PHONE_ATS, &[0xC2]]);
    let iso = block_on(rfid.iso_dep()).unwrap();
    assert_eq!(block_on(iso.deselect()), Ok(()));
    assert_eq!(sent(&rfid.release())[1], [0xC2]);

    // no answer: sent twice
    let mut rfid = card(&[PHONE_ATS, NOTHING]);
    let iso = block_on(rfid.iso_dep()).unwrap();
    assert_eq!(block_on(iso.deselect()), Err(Error::Timeout));
    assert_eq!(sent(&rfid.release())[1..], [vec![0xC2], vec![0xC2]]);
}

#[test]
fn transceive_crc_programs_and_restores_the_timer() {
    let mut rfid = card(&[&[0x12, 0x34]]);
    let mut back = [0; 2];
    let res = block_on(rfid.transceive_crc(&[0x60], &mut back, Duration::from_millis(5)));
    assert_eq!((res, back), (Ok(2), [0x12, 0x34]));
    let mock = rfid.release();
    assert_eq!(
        timer_writes(&mock),
        [timer_values(5_000), timer_values(25_000)]
    );
}

#[test]
fn iso_dep_support_from_sak() {
    let uid = |sak| Uid {
        bytes: [0; 10],
        len: 7,
        sak,
    };
    assert!(uid(0x20).supports_iso_dep());
    assert!(uid(0x28).supports_iso_dep());
    assert!(!uid(0x08).supports_iso_dep());
}
