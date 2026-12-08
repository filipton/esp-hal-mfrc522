//! Reader (PCD) control: init, antenna, power, authentication and the transceive core.

use crate::{
    AntennaGain, Error, Interface, Key, KeyType, Mfrc522, Uid, Version,
    consts::{PCDCommand, PCDRegister, PICCCommand},
};
use core::time::Duration;

/// Timeout of the chip's timer as [`Mfrc522::init`] programs it (for every command but
/// [`Mfrc522::transceive_crc`] and ISO-DEP exchanges, which program their own and put this back).
pub(crate) const DEFAULT_TIMEOUT_US: u32 = 25_000;
/// How long the polling loop waits for a command, on top of the chip's timer (the timer stops at
/// the first received bits, the frame and the bus take longer).
pub(crate) const POLL_MARGIN_US: u64 = 11_000;
/// The FIFO: every frame, with its CRC_A, goes through it.
pub(crate) const FIFO_SIZE: usize = 64;

/// The timer registers, in the order [`timer_values`] fills them.
const TIMER_REGS: [u8; 4] = [
    PCDRegister::TModeReg,
    PCDRegister::TPrescalerReg,
    PCDRegister::TReloadRegH,
    PCDRegister::TReloadRegL,
];

/// Register values written by [`Mfrc522::init`] (checked by [`Mfrc522::is_initialized`]).
const INIT_REGS: [(u8, u8); 9] = [
    (PCDRegister::TxModeReg, 0x00),
    (PCDRegister::RxModeReg, 0x00),
    (PCDRegister::ModWidthReg, 0x26),
    // timer: 25 ms timeout (TPrescaler 0xA9 -> 40 kHz, reload 1000), see `timer_values`
    (PCDRegister::TModeReg, 0x80),
    (PCDRegister::TPrescalerReg, 0xA9),
    (PCDRegister::TReloadRegH, 0x03),
    (PCDRegister::TReloadRegL, 0xE8),
    (PCDRegister::TxASKReg, 0x40), // 100% ASK
    (PCDRegister::ModeReg, 0x3D),  // CRC preset 0x6363
];

impl<I: Interface> Mfrc522<I> {
    /// Soft-resets the chip, configures timer/modulation and turns the antenna on.
    pub async fn init(&mut self) -> Result<(), Error> {
        self.reset().await?;
        for (reg, val) in INIT_REGS {
            self.write_reg(reg, val).await?;
        }
        self.antenna_on().await?;
        self.sleep_ms(4).await;
        Ok(())
    }

    /// Whether the chip still holds the configuration written by [`Self::init`] (detects a
    /// module that lost power or never answered).
    pub async fn is_initialized(&mut self) -> Result<bool, Error> {
        for (reg, val) in INIT_REGS {
            if self.read_reg(reg).await? != val {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Soft reset; waits up to ~150 ms for the chip to wake up again.
    pub async fn reset(&mut self) -> Result<(), Error> {
        self.write_reg(PCDRegister::CommandReg, PCDCommand::SoftReset)
            .await?;

        for _ in 0..3 {
            if let Ok(cmd) = self.read_reg(PCDRegister::CommandReg).await
                && cmd & (1 << 4) == 0
            {
                break;
            }
            self.sleep_ms(50).await;
        }
        Ok(())
    }

    pub async fn antenna_on(&mut self) -> Result<(), Error> {
        let val = self.read_reg(PCDRegister::TxControlReg).await?;
        if val & 0x03 != 0x03 {
            self.write_reg(PCDRegister::TxControlReg, val | 0x03)
                .await?;
        }
        Ok(())
    }

    pub async fn antenna_off(&mut self) -> Result<(), Error> {
        self.clear_bits(PCDRegister::TxControlReg, 0x03).await
    }

    pub async fn antenna_gain(&mut self) -> Result<AntennaGain, Error> {
        let val = self.read_reg(PCDRegister::RFCfgReg).await?;
        Ok(AntennaGain::from_bits(val))
    }

    pub async fn set_antenna_gain(&mut self, gain: AntennaGain) -> Result<(), Error> {
        let val = self.read_reg(PCDRegister::RFCfgReg).await?;
        self.write_reg(PCDRegister::RFCfgReg, (val & !0x70) | gain as u8)
            .await
    }

    pub async fn version(&mut self) -> Result<Version, Error> {
        let byte = self.read_reg(PCDRegister::VersionReg).await?;
        Ok(Version::from_byte(byte))
    }

    /// Enters soft power-down (antenna and oscillator off).
    pub async fn power_down(&mut self) -> Result<(), Error> {
        self.set_bits(PCDRegister::CommandReg, 1 << 4).await
    }

    /// Leaves soft power-down; waits up to 500 ms for the oscillator.
    pub async fn power_up(&mut self) -> Result<(), Error> {
        self.clear_bits(PCDRegister::CommandReg, 1 << 4).await?;

        let start = (self.now_us)();
        while self.elapsed_us(start) < 500_000 {
            if self.read_reg(PCDRegister::CommandReg).await? & (1 << 4) == 0 {
                return Ok(());
            }
        }
        Err(Error::Timeout)
    }

    /// Ends the encrypted MIFARE Classic session started by [`Self::authenticate`].
    pub async fn stop_crypto1(&mut self) -> Result<(), Error> {
        self.clear_bits(PCDRegister::Status2Reg, 0x08).await
    }

    /// MIFARE Classic authentication of the sector containing `block`.
    pub async fn authenticate(
        &mut self,
        key_type: KeyType,
        block: u8,
        key: &Key,
        uid: &Uid,
    ) -> Result<(), Error> {
        let cmd = match key_type {
            KeyType::A => PICCCommand::PICC_CMD_MF_AUTH_KEY_A,
            KeyType::B => PICCCommand::PICC_CMD_MF_AUTH_KEY_B,
        };
        // the card checks the last 4 UID bytes
        let uid = uid.as_bytes();
        let uid_tail = uid
            .get(uid.len().saturating_sub(4)..)
            .filter(|t| t.len() == 4)
            .ok_or(Error::InvalidArgument)?;

        let mut send = [0; 12];
        send[0] = cmd;
        send[1] = block;
        send[2..8].copy_from_slice(&key.0);
        send[8..12].copy_from_slice(uid_tail);

        // wait for IdleIRq
        self.communicate(
            PCDCommand::MFAuthent,
            0x10,
            &send,
            0,
            None,
            0,
            false,
            DEFAULT_POLL_US,
        )
        .await?;
        Ok(())
    }

    /// NTAG21x `PWD_AUTH`; returns the 2-byte PACK.
    pub async fn ntag_pwd_auth(&mut self, password: [u8; 4]) -> Result<[u8; 2], Error> {
        let mut send = [0; 7];
        send[0] = 0x1B;
        send[1..5].copy_from_slice(&password);
        let crc = self.calc_crc(&send[..5]).await?;
        send[5..].copy_from_slice(&crc);

        let mut back = [0; 5];
        let (len, _) = self.transceive(&send, 0, Some(&mut back), 0, false).await?;
        if len < 2 {
            return Err(Error::Communication);
        }
        Ok([back[0], back[1]])
    }

    /// Sends `send` (≤ 16 bytes) plus CRC and expects a 4-bit MIFARE ACK.
    pub(crate) async fn mifare_transceive(
        &mut self,
        send: &[u8],
        accept_timeout: bool,
    ) -> Result<(), Error> {
        let mut buf = [0; 18];
        let n = send.len();
        if n > 16 {
            return Err(Error::InvalidArgument);
        }
        buf[..n].copy_from_slice(send);
        let crc = self.calc_crc(send).await?;
        buf[n..n + 2].copy_from_slice(&crc);

        let mut back = [0; 18];
        let res = self
            .transceive(&buf[..n + 2], 0, Some(&mut back), 0, false)
            .await;
        let (len, valid_bits) = match res {
            Err(Error::Timeout) if accept_timeout => return Ok(()),
            res => res?,
        };

        if len != 1 || valid_bits != 4 {
            return Err(Error::Communication);
        }
        if back[0] != 0x0A {
            return Err(Error::Nack);
        }
        Ok(())
    }

    pub(crate) async fn transceive(
        &mut self,
        send: &[u8],
        tx_last_bits: u8,
        back: Option<&mut [u8]>,
        rx_align: u8,
        check_crc: bool,
    ) -> Result<(usize, u8), Error> {
        // wait for RxIRq or IdleIRq
        self.communicate(
            PCDCommand::Transceive,
            0x30,
            send,
            tx_last_bits,
            back,
            rx_align,
            check_crc,
            DEFAULT_POLL_US,
        )
        .await
    }

    /// Sends `frame` with its CRC_A and returns the answer, without its CRC_A (checked), in
    /// `back`. The chip's timer is programmed to wait `timeout` for the first bits of the answer
    /// and is put back to its 25 ms afterwards.
    ///
    /// The frame with its CRC_A must fit the 64-byte FIFO, and so must the answer; `back` needs
    /// room for the answer without its CRC_A. For raw ISO 14443-3A commands; ISO-DEP cards use
    /// [`Self::iso_dep`].
    pub async fn transceive_crc(
        &mut self,
        frame: &[u8],
        back: &mut [u8],
        timeout: Duration,
    ) -> Result<usize, Error> {
        let timeout_us = u32::try_from(timeout.as_micros()).unwrap_or(u32::MAX);
        self.set_timer(timeout_us).await?;
        let res = self
            .transceive_frame(frame, back, u64::from(timeout_us) + POLL_MARGIN_US)
            .await;
        let restored = self.set_timer(DEFAULT_TIMEOUT_US).await;
        let len = res?;
        restored?;
        Ok(len)
    }

    /// [`Self::transceive_crc`] with the timer as it is, polling for at most `poll_us`. The CRC_A
    /// is computed here rather than by the chip's coprocessor: that would cost the frame's
    /// bus transfer again, twice per block.
    pub(crate) async fn transceive_frame(
        &mut self,
        frame: &[u8],
        back: &mut [u8],
        poll_us: u64,
    ) -> Result<usize, Error> {
        let mut send = [0; FIFO_SIZE];
        let n = frame.len();
        if n + 2 > FIFO_SIZE {
            return Err(Error::InvalidArgument);
        }
        send[..n].copy_from_slice(frame);
        send[n..n + 2].copy_from_slice(&crc_a(frame));

        // RxCRCEn is off (`init`), so the answer's CRC_A lands in the FIFO with it
        let mut fifo = [0; FIFO_SIZE];
        let (len, valid_bits) = self
            .communicate(
                PCDCommand::Transceive,
                0x30,
                &send[..n + 2],
                0,
                Some(&mut fifo),
                0,
                false,
                poll_us,
            )
            .await?;
        if len < 3 || valid_bits != 0 {
            return Err(Error::Crc);
        }
        let (data, crc) = fifo[..len].split_at(len - 2);
        if crc_a(data) != *crc {
            return Err(Error::Crc);
        }
        back.get_mut(..data.len())
            .ok_or(Error::BufferTooSmall)?
            .copy_from_slice(data);
        Ok(data.len())
    }

    /// Programs the chip's timer to give up `timeout_us` after the end of a transmission.
    pub(crate) async fn set_timer(&mut self, timeout_us: u32) -> Result<(), Error> {
        for (reg, val) in TIMER_REGS.into_iter().zip(timer_values(timeout_us)) {
            self.write_reg(reg, val).await?;
        }
        Ok(())
    }

    /// Runs `cmd` with `send` in the FIFO. Received bytes go to `back` (its length is the
    /// capacity). Returns `(received bytes, valid bits in the last byte)`. Gives up after the
    /// chip's timer fires or after `poll_us`.
    #[allow(clippy::too_many_arguments)]
    async fn communicate(
        &mut self,
        cmd: u8,
        wait_irq: u8,
        send: &[u8],
        tx_last_bits: u8,
        mut back: Option<&mut [u8]>,
        rx_align: u8,
        check_crc: bool,
        poll_us: u64,
    ) -> Result<(usize, u8), Error> {
        // FIFO is 64 bytes, bit counts are 0..=7
        if send.len() > FIFO_SIZE || rx_align > 7 || tx_last_bits > 7 {
            return Err(Error::InvalidArgument);
        }

        self.write_reg(PCDRegister::CommandReg, PCDCommand::Idle)
            .await?;
        self.write_reg(PCDRegister::ComIrqReg, 0x7F).await?;
        self.write_reg(PCDRegister::FIFOLevelReg, 0x80).await?;
        self.write_regs(PCDRegister::FIFODataReg, send).await?;
        self.write_reg(PCDRegister::BitFramingReg, (rx_align << 4) | tx_last_bits)
            .await?;
        self.write_reg(PCDRegister::CommandReg, cmd).await?;
        if cmd == PCDCommand::Transceive {
            self.set_bits(PCDRegister::BitFramingReg, 0x80).await?; // StartSend
        }

        let start = (self.now_us)();
        loop {
            let irq = self.read_reg(PCDRegister::ComIrqReg).await?;
            if irq & wait_irq != 0 {
                break;
            }
            // TimerIRq or the software deadline
            if irq & 0x01 != 0 || self.elapsed_us(start) >= poll_us {
                return Err(Error::Timeout);
            }
        }

        let error = self.read_reg(PCDRegister::ErrorReg).await?;
        if error & 0x13 != 0 {
            // BufferOvfl, ParityErr, ProtocolErr
            return Err(Error::Communication);
        }

        let (len, valid_bits) = match back.as_deref_mut() {
            Some(back) => {
                let n = self.read_reg(PCDRegister::FIFOLevelReg).await? as usize;
                let dst = back.get_mut(..n).ok_or(Error::BufferTooSmall)?;
                self.read_regs(PCDRegister::FIFODataReg, dst, rx_align)
                    .await?;
                let valid_bits = self.read_reg(PCDRegister::ControlReg).await? & 0x07;
                (n, valid_bits)
            }
            None => (0, 0),
        };

        // the received bits are already in `back` (anticollision needs them)
        if error & 0x08 != 0 {
            return Err(Error::Collision);
        }

        if let Some(back) = back
            && check_crc
        {
            if len == 1 && valid_bits == 4 {
                return Err(Error::Nack);
            }
            if len < 2 || valid_bits != 0 {
                return Err(Error::Crc);
            }

            let (data, crc) = back[..len].split_at(len - 2);
            if self.calc_crc(data).await?[..] != *crc {
                return Err(Error::Crc);
            }
        }

        Ok((len, valid_bits))
    }

    /// CRC_A of `data` (≤ 64 bytes) computed by the chip's coprocessor.
    pub(crate) async fn calc_crc(&mut self, data: &[u8]) -> Result<[u8; 2], Error> {
        if data.len() > 64 {
            return Err(Error::InvalidArgument);
        }

        self.write_reg(PCDRegister::CommandReg, PCDCommand::Idle)
            .await?;
        self.write_reg(PCDRegister::DivIrqReg, 0x04).await?;
        self.write_reg(PCDRegister::FIFOLevelReg, 0x80).await?;
        self.write_regs(PCDRegister::FIFODataReg, data).await?;
        self.write_reg(PCDRegister::CommandReg, PCDCommand::CalcCRC)
            .await?;

        let start = (self.now_us)();
        while self.elapsed_us(start) < 89_000 {
            if self.read_reg(PCDRegister::DivIrqReg).await? & 0x04 != 0 {
                self.write_reg(PCDRegister::CommandReg, PCDCommand::Idle)
                    .await?;
                let lo = self.read_reg(PCDRegister::CRCResultRegL).await?;
                let hi = self.read_reg(PCDRegister::CRCResultRegH).await?;
                return Ok([lo, hi]);
            }
        }
        Err(Error::Timeout)
    }
}

/// Polling deadline with the timer `init` programs (36 ms).
pub(crate) const DEFAULT_POLL_US: u64 = DEFAULT_TIMEOUT_US as u64 + POLL_MARGIN_US;

/// `TModeReg`, `TPrescalerReg`, `TReloadRegH`, `TReloadRegL` for a timer that fires at least
/// `timeout_us` after the end of a transmission (`TAuto`): 13.56 MHz / (2 × prescaler + 1) ticks,
/// 25 µs (prescaler 0xA9, as `init`) up to 1.6 s, else 604 µs (0xFFF) up to 39 s.
pub(crate) fn timer_values(timeout_us: u32) -> [u8; 4] {
    let ticks =
        |prescaler: u64| (u64::from(timeout_us) * 1_356).div_ceil((2 * prescaler + 1) * 100);
    let prescaler = if ticks(0xA9) <= 0xFFFF { 0xA9 } else { 0xFFF };
    let reload = ticks(prescaler).clamp(1, 0xFFFF) as u16;
    let [hi, lo] = reload.to_be_bytes();
    [0x80 | (prescaler >> 8) as u8, prescaler as u8, hi, lo]
}

/// CRC_A of ISO/IEC 14443-3 (initial value 0x6363), low byte first.
pub(crate) fn crc_a(data: &[u8]) -> [u8; 2] {
    let mut crc: u16 = 0x6363;
    for &byte in data {
        let mut b = byte ^ crc as u8;
        b ^= b << 4;
        let b = u16::from(b);
        crc = (crc >> 8) ^ (b << 8) ^ (b << 3) ^ (b >> 4);
    }
    crc.to_le_bytes()
}
