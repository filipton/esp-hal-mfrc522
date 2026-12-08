//! ISO/IEC 14443-4 (ISO-DEP) with a selected card: RATS, APDU exchange, DESELECT.

use crate::{
    Error, Interface, Mfrc522,
    consts::PICCCommand,
    pcd::{DEFAULT_POLL_US, DEFAULT_TIMEOUT_US, FIFO_SIZE, POLL_MARGIN_US},
};
use core::time::Duration;

/// FSDI sent in RATS: 5, frames of up to 64 bytes. ISO 14443-4 counts a frame with its PCB and its
/// 2 CRC_A bytes, and with `RxCRCEn` off (the crate checks the CRC itself) the MFRC522 stores those
/// in its 64-byte FIFO too. A frame is read out only once it has arrived, so the whole frame has
/// to fit the FIFO: 64 is the most that does, and it does exactly.
const FSDI: u8 = 5;

/// ΔFWT (49152 / fc), added to every frame waiting time.
const DELTA_FWT_US: u32 = 3_625;
/// FWT × WTXM never goes beyond the FWT of FWI 14.
const FWT_MAX_US: u32 = 4_949_000;
/// R(NAK) (or R(ACK) in a chained answer) sent after a timeout, CRC error or invalid block before
/// the exchange gives up.
const RETRIES: u8 = 1;

// PCB (ISO 14443-4, 7.1.1); blocks go out without CID and NAD
const I_BLOCK: u8 = 0x02;
const R_ACK: u8 = 0xA2;
const R_NAK: u8 = 0xB2;
const S_DESELECT: u8 = 0xC2;
const S_WTX: u8 = 0xF2;
const CHAINING: u8 = 0x10;
const CID_FOLLOWS: u8 = 0x08;
const NAD_FOLLOWS: u8 = 0x04;
const BLOCK_NUMBER: u8 = 0x01;

/// Answer To Select: the card's ISO-DEP parameters (ISO/IEC 14443-4, 5.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ats {
    bytes: [u8; FIFO_SIZE - 2],
    len: u8,
    /// Index of the first historical byte.
    historical: u8,
    ta: Option<u8>,
    tb: Option<u8>,
    tc: Option<u8>,
}

impl Ats {
    /// Parses an ATS, from its length byte TL on, without CRC_A.
    pub fn parse(ats: &[u8]) -> Result<Self, Error> {
        let &tl = ats.first().ok_or(Error::Protocol)?;
        if usize::from(tl) != ats.len() || ats.len() > FIFO_SIZE - 2 {
            return Err(Error::Protocol);
        }

        let mut parsed = Self {
            bytes: [0; FIFO_SIZE - 2],
            len: tl,
            historical: tl,
            ta: None,
            tb: None,
            tc: None,
        };
        parsed.bytes[..ats.len()].copy_from_slice(ats);
        if let Some(&t0) = ats.get(1) {
            // T0 says which of TA(1), TB(1), TC(1) follow, in that order
            let mut next = 2;
            let mut interface_byte = |present: u8| -> Result<Option<u8>, Error> {
                if t0 & present == 0 {
                    return Ok(None);
                }
                let byte = *ats.get(next).ok_or(Error::Protocol)?;
                next += 1;
                Ok(Some(byte))
            };
            parsed.ta = interface_byte(0x10)?;
            parsed.tb = interface_byte(0x20)?;
            parsed.tc = interface_byte(0x40)?;
            parsed.historical = next as u8;
        }
        Ok(parsed)
    }

    /// The ATS as received, from TL on.
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len)]
    }

    /// FSCI from the format byte T0 (2 without one).
    pub fn fsci(&self) -> u8 {
        match self.as_bytes() {
            [_, t0, ..] => t0 & 0x0F,
            _ => 2,
        }
    }

    /// FSC, the largest frame the card takes, in bytes (FSCI above 8 counts as 256).
    pub fn fsc(&self) -> usize {
        [16, 24, 32, 40, 48, 64, 96, 128, 256][usize::from(self.fsci().min(8))]
    }

    /// FWI from TB(1) (4 without it, and for the RFU value 15).
    pub fn fwi(&self) -> u8 {
        match self.tb.map(|tb| tb >> 4) {
            Some(fwi) if fwi < 15 => fwi,
            _ => 4,
        }
    }

    /// SFGI from TB(1) (0 without it, and for the RFU value 15).
    pub fn sfgi(&self) -> u8 {
        match self.tb.map(|tb| tb & 0x0F) {
            Some(sfgi) if sfgi < 15 => sfgi,
            _ => 0,
        }
    }

    /// Frame waiting time, 302 µs × 2^FWI: how long the card may take to answer a block.
    pub fn fwt(&self) -> Duration {
        Duration::from_micros(fwt_us(self.fwi()).into())
    }

    /// Start-up frame guard time with its ΔSFGT (none for SFGI 0): how long the card needs after
    /// the ATS before the first block.
    pub fn sfgt(&self) -> Duration {
        Duration::from_micros(sfgt_us(self.sfgi()))
    }

    /// Interface byte TA(1) (bit rates), if present.
    pub fn ta(&self) -> Option<u8> {
        self.ta
    }

    /// Interface byte TB(1) (FWI, SFGI), if present.
    pub fn tb(&self) -> Option<u8> {
        self.tb
    }

    /// Interface byte TC(1) (NAD and CID support), if present.
    pub fn tc(&self) -> Option<u8> {
        self.tc
    }

    /// The historical bytes after the interface bytes.
    pub fn historical_bytes(&self) -> &[u8] {
        &self.bytes[usize::from(self.historical)..usize::from(self.len)]
    }
}

/// 256 × 16 / fc × 2^`fwi` (302 µs × 2^FWI), rounded up.
fn fwt_us(fwi: u8) -> u32 {
    ((4096u64 << fwi) * 1_000).div_ceil(13_560) as u32
}

/// SFGT + ΔSFGT, (256 × 16 + 384) / fc × 2^`sfgi`; 0 for SFGI 0.
fn sfgt_us(sfgi: u8) -> u64 {
    match sfgi {
        0 => 0,
        _ => ((4480u64 << sfgi) * 1_000).div_ceil(13_560),
    }
}

/// An ISO-DEP session with the card [`Mfrc522::iso_dep`] activated. End it with
/// [`Self::deselect`]: until then the card only takes ISO-DEP blocks (`halt` does nothing).
pub struct IsoDep<'a, I> {
    rfid: &'a mut Mfrc522<I>,
    ats: Ats,
    /// The reader's block number (rule A: 0 after activation).
    block: u8,
    /// When the ATS arrived: the first block waits SFGT from there.
    ats_at_us: u64,
    /// Timeout the chip's timer is programmed with.
    timer_us: u32,
}

impl<I: Interface> Mfrc522<I> {
    /// Activates ISO-DEP (ISO/IEC 14443-4) on the card [`Self::select`] just returned, which must
    /// [support it](crate::Uid::supports_iso_dep): RATS with CID 0 and 64-byte frames, then reads
    /// the ATS.
    pub async fn iso_dep(&mut self) -> Result<IsoDep<'_, I>, Error> {
        let mut ats = [0; FIFO_SIZE];
        // the card answers RATS within 65536 / fc (4.8 ms): `init`'s 25 ms timer covers it
        let len = self
            .transceive_frame(
                &[PICCCommand::PICC_CMD_RATS, FSDI << 4],
                &mut ats,
                DEFAULT_POLL_US,
            )
            .await?;
        let ats = Ats::parse(&ats[..len])?;
        let ats_at_us = (self.now_us)();
        Ok(IsoDep {
            rfid: self,
            ats,
            block: 0,
            ats_at_us,
            timer_us: DEFAULT_TIMEOUT_US,
        })
    }
}

impl<I: Interface> IsoDep<'_, I> {
    /// The card's ATS.
    pub fn ats(&self) -> &Ats {
        &self.ats
    }

    /// Sends `command` (an APDU) and returns the length of the card's answer, status word
    /// included, in `response`.
    ///
    /// Commands and answers longer than a frame are chained. A timeout, a corrupted block or an
    /// invalid one is retried once, waiting time extensions (S(WTX)) are granted, and the whole
    /// exchange, SFGT and extensions included, gives up after `timeout` with
    /// [`Error::DeadlineExceeded`]. The chip's timer follows the card's FWT and is put back to its
    /// 25 ms before this returns.
    pub async fn exchange(
        &mut self,
        command: &[u8],
        response: &mut [u8],
        timeout: Duration,
    ) -> Result<usize, Error> {
        let start = (self.rfid.now_us)();
        let budget_us = u64::try_from(timeout.as_micros()).unwrap_or(u64::MAX);
        let res = self
            .exchange_blocks(command, response, start, budget_us)
            .await;
        let restored = self.timer(DEFAULT_TIMEOUT_US).await;
        let len = res?;
        restored?;
        Ok(len)
    }

    /// Ends the session with S(DESELECT) (sent twice if the first gets no answer). The card goes
    /// to HALT; [`Mfrc522::wakeup_a`] wakes it again.
    pub async fn deselect(self) -> Result<(), Error> {
        let sfgt_left = self.sfgt_left_us();
        if sfgt_left > 0 {
            self.rfid.sleep_us(sfgt_left).await;
        }

        let mut back = [0; FIFO_SIZE];
        let mut res = Err(Error::Timeout);
        for _ in 0..2 {
            res = match self
                .rfid
                .transceive_frame(&[S_DESELECT], &mut back, DEFAULT_POLL_US)
                .await
            {
                Ok(len) if len > 0 && back[0] & !CID_FOLLOWS == S_DESELECT => return Ok(()),
                Ok(_) => Err(Error::Protocol),
                Err(e) => Err(e),
            };
        }
        res
    }

    async fn exchange_blocks(
        &mut self,
        command: &[u8],
        response: &mut [u8],
        start: u64,
        budget_us: u64,
    ) -> Result<usize, Error> {
        let sfgt_left = self.sfgt_left_us();
        if sfgt_left > 0 {
            if sfgt_left >= budget_us.saturating_sub(self.rfid.elapsed_us(start)) {
                return Err(Error::DeadlineExceeded);
            }
            self.rfid.sleep_us(sfgt_left).await;
        }

        // INF bytes per I-block: the frame size both sides take, less PCB and CRC_A
        let max_inf = self.ats.fsc().min(FIFO_SIZE) - 3;
        // command bytes the card has acknowledged, and those in the I-block in flight
        let mut sent = 0;
        let mut chunk = command.len().min(max_inf);
        let mut received = 0;
        // after a chained I-block of the card: errors are answered with R(ACK), not R(NAK)
        let mut receiving = false;
        let mut errors = 0;
        let mut resent = false;
        let mut wtxm = 1;

        let mut frame = [0; FIFO_SIZE];
        let mut frame_len = i_block(
            &mut frame,
            self.block,
            &command[..chunk],
            chunk < command.len(),
        );
        let mut back = [0; FIFO_SIZE];
        loop {
            let elapsed = self.rfid.elapsed_us(start);
            if elapsed >= budget_us {
                return Err(Error::DeadlineExceeded);
            }
            let wait_us =
                fwt_us(self.ats.fwi()).saturating_mul(wtxm).min(FWT_MAX_US) + DELTA_FWT_US;
            self.timer(wait_us).await?;
            let poll_us = (u64::from(wait_us) + POLL_MARGIN_US).min(budget_us - elapsed);
            let answer = self
                .rfid
                .transceive_frame(&frame[..frame_len], &mut back, poll_us)
                .await;
            wtxm = 1;

            let last = sent + chunk == command.len();
            let error = match answer.map(|len| Block::parse(&back[..len])) {
                Ok(Block::I {
                    block,
                    chaining,
                    inf,
                }) if last && block == self.block => {
                    // rule B
                    self.block ^= BLOCK_NUMBER;
                    errors = 0;
                    resent = false;
                    response
                        .get_mut(received..received + inf.len())
                        .ok_or(Error::BufferTooSmall)?
                        .copy_from_slice(inf);
                    received += inf.len();
                    if !chaining {
                        return Ok(received);
                    }
                    // rule 2
                    receiving = true;
                    frame_len = r_block(&mut frame, R_ACK, self.block);
                    continue;
                }
                Ok(Block::Ack(block)) if !receiving && block == self.block && !last => {
                    // rules B and 7: the card has the I-block, the chain goes on
                    self.block ^= BLOCK_NUMBER;
                    errors = 0;
                    resent = false;
                    sent += chunk;
                    chunk = (command.len() - sent).min(max_inf);
                    let inf = &command[sent..sent + chunk];
                    frame_len = i_block(&mut frame, self.block, inf, sent + chunk < command.len());
                    continue;
                }
                Ok(Block::Ack(block)) if !receiving && block != self.block && !resent => {
                    // rule 6: the card missed the last I-block
                    log::debug!("ISO-DEP: I-block sent again");
                    resent = true;
                    let inf = &command[sent..sent + chunk];
                    frame_len = i_block(&mut frame, self.block, inf, !last);
                    continue;
                }
                Ok(Block::Wtx(multiplier)) => {
                    log::debug!("ISO-DEP: S(WTX) {multiplier}");
                    wtxm = u32::from(multiplier);
                    frame[..2].copy_from_slice(&[S_WTX, multiplier]);
                    frame_len = 2;
                    continue;
                }
                Ok(_) => Error::Protocol,
                // a collision with one card in the field is a corrupted block too
                Err(
                    e @ (Error::Timeout | Error::Crc | Error::Communication | Error::Collision),
                ) => e,
                Err(e) => return Err(e),
            };

            if errors >= RETRIES {
                return Err(match self.rfid.elapsed_us(start) >= budget_us {
                    true => Error::DeadlineExceeded,
                    false => error,
                });
            }
            // rules 4 and 5
            log::debug!("ISO-DEP: {error}, retrying");
            errors += 1;
            let pcb = if receiving { R_ACK } else { R_NAK };
            frame_len = r_block(&mut frame, pcb, self.block);
        }
    }

    /// Time the card still needs after the ATS before the first block.
    fn sfgt_left_us(&self) -> u64 {
        sfgt_us(self.ats.sfgi()).saturating_sub(self.rfid.elapsed_us(self.ats_at_us))
    }

    /// Programs the chip's timer, unless it already holds `timeout_us`.
    async fn timer(&mut self, timeout_us: u32) -> Result<(), Error> {
        if self.timer_us != timeout_us {
            self.rfid.set_timer(timeout_us).await?;
            self.timer_us = timeout_us;
        }
        Ok(())
    }
}

/// A block from the card (whatever else it may send is invalid here).
enum Block<'a> {
    I {
        block: u8,
        chaining: bool,
        inf: &'a [u8],
    },
    Ack(u8),
    Wtx(u8),
    Invalid,
}

impl<'a> Block<'a> {
    fn parse(frame: &'a [u8]) -> Self {
        let Some((&pcb, rest)) = frame.split_first() else {
            return Self::Invalid;
        };
        let is_i = pcb & 0xE2 == I_BLOCK;
        // a CID, and in I-blocks a NAD, may follow the PCB even though the reader sent none
        let skip =
            usize::from(pcb & CID_FOLLOWS != 0) + usize::from(is_i && pcb & NAD_FOLLOWS != 0);
        let Some(rest) = rest.get(skip..) else {
            return Self::Invalid;
        };

        if is_i {
            Self::I {
                block: pcb & BLOCK_NUMBER,
                chaining: pcb & CHAINING != 0,
                inf: rest,
            }
        } else if pcb & 0xF6 == R_ACK {
            Self::Ack(pcb & BLOCK_NUMBER)
        } else if pcb & 0xF7 == S_WTX {
            // WTXM in the low 6 bits (power level above), 1..=59
            match rest {
                [inf] if (1..=59).contains(&(inf & 0x3F)) => Self::Wtx(inf & 0x3F),
                _ => Self::Invalid,
            }
        } else {
            Self::Invalid
        }
    }
}

/// Writes an I-block carrying `inf` to `frame`; returns its length.
fn i_block(frame: &mut [u8; FIFO_SIZE], block: u8, inf: &[u8], chaining: bool) -> usize {
    frame[0] = I_BLOCK | block | if chaining { CHAINING } else { 0 };
    frame[1..=inf.len()].copy_from_slice(inf);
    inf.len() + 1
}

/// Writes an R-block (`R_ACK` or `R_NAK`) to `frame`; returns its length.
fn r_block(frame: &mut [u8; FIFO_SIZE], pcb: u8, block: u8) -> usize {
    frame[0] = pcb | block;
    1
}
