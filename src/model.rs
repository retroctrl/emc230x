// Copyright (c) 2026 Georges Palauqui
// SPDX-License-Identifier: MPL-2.0
//
// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at http://mozilla.org/MPL/2.0/.

//! A model of the EMC2301, EMC2302, EMC2303 and EMC2305 for emulators and tests: the device as
//! its SMBus, its PWM and TACH pins and its ALERT pin see it.
//!
//! [`Emc230x`] answers the bus through [`I2cTarget`], with the Send Byte, Write Byte, Read Byte,
//! Receive Byte, Block Write and Block Read protocols: the register pointer goes on to the next
//! register after each byte written and after each byte read that the host acknowledges, from
//! `FFh` to `00h`. Time goes on with [`Emc230x::advance`]: each fan driver in its Direct Setting
//! mode (with or without ramp rate control) or under the RPM-based Fan Speed Control algorithm,
//! the spin up routine, the stall, spin up and drive fail detection, and the watchdog timer at
//! power-up or continuous.
//!
//! The board sets the speed of each fan ([`Emc230x::set_fan_rpm`]) and reads the fan drivers
//! ([`Emc230x::pwm_duty`], [`Emc230x::pwm_frequency`]) and ALERT ([`Emc230x::alert`]).
//!
//! What the model assumes where the datasheet gives no figure or contradicts itself:
//!
//! - The RPM-based Fan Speed Control algorithm is a PID controller with the gains, derivative
//!   options, error window, maximum step and minimum drive of the registers. It reaches the TACH
//!   Target, but its steps are its own: the device's arithmetic is not published.
//! - The TACH Reading follows the fan's speed at once.
//! - The TACH Target registers read back what was written; the algorithm takes both bytes as its
//!   target when the high byte is written.
//! - The Configuration register's bits are writable (its description shows them read-only) and it
//!   powers up at `40h`; the Software Lock register powers up at `00h` (the register map gives
//!   `F8h`).
//! - The registers of the fans a product lacks read `00h` and ignore writes; the registers common
//!   to the fans keep the bits of all five.
//! - The Fan Status register's DVFAIL, FNSPIN and FNSTL bits are the summaries of the Drive Fail,
//!   Spin and Stall Status registers.
//! - When the watchdog timer expires, each fan stays at full drive until the host writes its Fan
//!   Setting or sets its ENAG bit. In continuous operation the timer starts again at the end of
//!   each transaction.
//!
//! Not modelled: the SMBus time-out, the TACH glitch filter, the external clock (the tachometer
//! counts at 32.768 kHz), the PWM output type.
//!
//! ```
//! use emc230x::model::{Emc230x, Variant};
//!
//! let mut device = Emc230x::new(Variant::Emc2302, 0x2F);
//! device.set_fan_rpm(0, 4000.0);
//! // A 2-pole fan, 5 edges measured, TACH count multiplier of 2.
//! assert_eq!(device.tach_count(0), 1966);
//! // 4 s after power-up without a Fan Setting written, the watchdog drives both fans at full scale.
//! device.advance(4_000_000_000);
//! assert_eq!(device.fan_drive(0), 255);
//! assert!(device.alert());
//! ```

use i2c_target::I2cTarget;

const MS: u64 = 1_000_000;
/// The watchdog timer's period.
const WATCHDOG_NS: u64 = 4_000 * MS;
/// Largest 13-bit TACH count.
const TACH_MAX: u16 = 0x1FFF;
/// The tachometer clock times 60 s, per revolution.
const TACH_CLOCK_MINUTE: f32 = 32_768.0 * 60.0;

const CONFIGURATION: u8 = 0x20;
const FAN_STATUS: u8 = 0x24;
const STALL_STATUS: u8 = 0x25;
const SPIN_STATUS: u8 = 0x26;
const DRIVE_FAIL_STATUS: u8 = 0x27;
const FAN_INTERRUPT_ENABLE: u8 = 0x29;
const PWM_POLARITY: u8 = 0x2A;
const PWM_OUTPUT: u8 = 0x2B;
const PWM_BASE45: u8 = 0x2C;
const PWM_BASE123: u8 = 0x2D;
/// The first fan's registers; fan `n` (from 0) at `FAN_BASE + 0x10 * n`.
const FAN_BASE: u8 = 0x30;
const SOFTWARE_LOCK: u8 = 0xEF;
const PRODUCT_FEATURES: u8 = 0xFC;
const PRODUCT_ID: u8 = 0xFD;
const MANUFACTURER_ID: u8 = 0xFE;
const REVISION: u8 = 0xFF;

// A fan's registers, from its base.
const SETTING: u8 = 0x0;
const DIVIDE: u8 = 0x1;
const CONFIG1: u8 = 0x2;
const CONFIG2: u8 = 0x3;
const GAIN: u8 = 0x5;
const SPIN_UP: u8 = 0x6;
const MAX_STEP: u8 = 0x7;
const MIN_DRIVE: u8 = 0x8;
const VALID_TACH: u8 = 0x9;
const FAIL_BAND_LOW: u8 = 0xA;
const FAIL_BAND_HIGH: u8 = 0xB;
const TARGET_LOW: u8 = 0xC;
const TARGET_HIGH: u8 = 0xD;
const READING_HIGH: u8 = 0xE;
const READING_LOW: u8 = 0xF;

// Configuration.
const MASK: u8 = 0x80;
const WD_EN: u8 = 0x20;
// Fan Status.
const WATCH: u8 = 0x80;
// Fan Configuration 1.
const ENAG: u8 = 0x80;
// Fan Configuration 2.
const ENRC: u8 = 0x40;
// Fan Spin Up Configuration.
const NO_KICK: u8 = 0x20;

/// A product of the family.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Variant {
    /// One fan driver.
    Emc2301,
    /// Two fan drivers.
    Emc2302,
    /// Three fan drivers, with the ADDR_SEL and CLK pull-up decodes.
    Emc2303,
    /// Five fan drivers, with the ADDR_SEL and CLK pull-up decodes.
    Emc2305,
}

impl Variant {
    /// The number of fan drivers.
    pub const fn fans(self) -> usize {
        match self {
            Variant::Emc2301 => 1,
            Variant::Emc2302 => 2,
            Variant::Emc2303 => 3,
            Variant::Emc2305 => 5,
        }
    }

    const fn product_id(self) -> u8 {
        match self {
            Variant::Emc2301 => 0x37,
            Variant::Emc2302 => 0x36,
            Variant::Emc2303 => 0x35,
            Variant::Emc2305 => 0x34,
        }
    }

    const fn decodes_pull_ups(self) -> bool {
        matches!(self, Variant::Emc2303 | Variant::Emc2305)
    }
}

/// A pull-up resistor the EMC2303 and EMC2305 decode on their ADDR_SEL and CLK pins at power-up.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PullUp {
    /// 4.7 kΩ: address `2Eh`; on CLK, the fans off.
    R4k7,
    /// 6.8 kΩ: address `2Fh`; on CLK, the fans at 30 %.
    R6k8,
    /// 10 kΩ: address `2Ch`; on CLK, the fans at 50 %.
    R10k,
    /// 15 kΩ: address `2Dh`; on CLK, the fans at 75 %.
    R15k,
    /// 22 kΩ: address `4Ch`, CLK decoded; on CLK, the fans at 100 %.
    R22k,
    /// 33 kΩ: address `4Dh`, CLK decoded; on CLK, the fans off.
    R33k,
}

impl PullUp {
    /// The SMBus address of this pull-up on ADDR_SEL, and its ADR code.
    const fn address(self) -> (u8, u8) {
        match self {
            PullUp::R4k7 => (0x2E, 0),
            PullUp::R6k8 => (0x2F, 1),
            PullUp::R10k => (0x2C, 2),
            PullUp::R15k => (0x2D, 3),
            PullUp::R22k => (0x4C, 4),
            PullUp::R33k => (0x4D, 5),
        }
    }

    /// The default drive of this pull-up on CLK, `0..=255`, and its FSP code.
    const fn default_drive(self) -> (u8, u8) {
        match self {
            PullUp::R4k7 | PullUp::R33k => (0, 0),
            PullUp::R6k8 => (77, 1),
            PullUp::R10k => (128, 2),
            PullUp::R15k => (191, 3),
            PullUp::R22k => (255, 4),
        }
    }
}

/// A spin up routine in progress.
#[derive(Debug, Clone, Copy)]
struct Spin {
    /// End of the full scale kick.
    kick_end: u64,
    /// End of the routine.
    end: u64,
}

/// The watchdog timer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Watchdog {
    /// Power-up operation, until it expires or the host programs a fan.
    PowerUp,
    /// Continuous operation: expires at the instant given, none during a transaction and after
    /// expiring until the next one ends.
    Continuous(Option<u64>),
    Off,
}

/// A fan driver.
#[derive(Debug, Clone)]
struct Fan {
    regs: [u8; 16],
    /// The fan's speed.
    rpm: f32,
    poles: u8,
    drive: f32,
    /// The last value written to the Fan Setting register.
    written: u8,
    /// The setting the Direct Setting mode drives toward.
    direct_target: u8,
    /// The TACH Target the algorithm keeps to.
    target: u16,
    next_update: u64,
    /// The last two errors of the Fan Speed Control algorithm.
    errors: [f32; 2],
    spin: Option<Spin>,
    /// The stall detection of the Direct Setting mode is masked until then.
    stall_mask_until: u64,
    drive_fail_updates: u8,
    stall_active: bool,
    spin_failed: bool,
    drive_fail_active: bool,
    stall_latched: bool,
    spin_latched: bool,
    drive_fail_latched: bool,
    /// At full drive since the watchdog expired, until the host programs it.
    held: bool,
}

impl Fan {
    fn new(drive: u8) -> Self {
        let mut regs = [0; 16];
        regs[usize::from(DIVIDE)] = 0x01;
        regs[usize::from(CONFIG1)] = 0x2B;
        regs[usize::from(CONFIG2)] = 0x28;
        regs[usize::from(GAIN)] = 0x2A;
        regs[usize::from(SPIN_UP)] = 0x19;
        regs[usize::from(MAX_STEP)] = 0x10;
        regs[usize::from(MIN_DRIVE)] = 0x66;
        regs[usize::from(VALID_TACH)] = 0xF5;
        regs[usize::from(TARGET_LOW)] = 0xF8;
        regs[usize::from(TARGET_HIGH)] = 0xFF;
        let mut fan = Fan {
            regs,
            rpm: 0.0,
            poles: 2,
            drive: f32::from(drive),
            written: drive,
            direct_target: drive,
            target: TACH_MAX,
            next_update: 0,
            errors: [0.0; 2],
            spin: None,
            stall_mask_until: 0,
            drive_fail_updates: 0,
            stall_active: false,
            spin_failed: false,
            drive_fail_active: false,
            stall_latched: false,
            spin_latched: false,
            drive_fail_latched: false,
            held: false,
        };
        fan.next_update = fan.update_time();
        fan
    }

    fn reg(&self, offset: u8) -> u8 {
        self.regs[usize::from(offset)]
    }

    fn fan_drive(&self) -> u8 {
        round_u8(self.drive)
    }

    fn fsc(&self) -> bool {
        self.reg(CONFIG1) & ENAG != 0
    }

    /// The TACH Target's high byte is `FFh`: the algorithm keeps the fan driver off.
    fn target_off(&self) -> bool {
        self.target >> 5 == 0xFF
    }

    fn update_time(&self) -> u64 {
        const TIMES: [u64; 8] = [100, 200, 300, 400, 500, 800, 1200, 1600];
        TIMES[usize::from(self.reg(CONFIG1) & 0x07)] * MS
    }

    fn spin_time(&self) -> u64 {
        const TIMES: [u64; 4] = [250, 500, 1000, 2000];
        TIMES[usize::from(self.reg(SPIN_UP) & 0x03)] * MS
    }

    /// The drive of the spin up routine after its kick, 30 % to 65 %.
    fn spin_level(&self) -> u8 {
        let percent = 30 + 5 * u32::from((self.reg(SPIN_UP) >> 2) & 0x07);
        ((percent * 255 + 50) / 100) as u8
    }

    /// The TACH count multiplier of the RANGE bits.
    fn multiplier(&self) -> u32 {
        1 << ((self.reg(CONFIG1) >> 5) & 0x03)
    }

    /// The TACH Reading count: tachometer clock periods between the edges measured.
    fn tach_count(&self) -> u16 {
        let edges = 3 + 2 * u32::from((self.reg(CONFIG1) >> 3) & 0x03);
        if self.rpm <= 0.0 {
            return TACH_MAX;
        }
        let count = (edges - 1) as f32 * self.multiplier() as f32 * TACH_CLOCK_MINUTE
            / (f32::from(self.poles) * self.rpm);
        count.clamp(1.0, f32::from(TACH_MAX)) as u16
    }

    fn valid_count(&self) -> u16 {
        u16::from(self.reg(VALID_TACH)) << 5
    }

    /// RPM of a TACH count, for a fan whose poles match the edges measured.
    fn rpm_of(&self, count: u16) -> f32 {
        TACH_CLOCK_MINUTE * 2.0 * self.multiplier() as f32 / f32::from(count.max(1))
    }

    /// The Direct Setting mode drives toward `value`: from a stopped fan through the spin up
    /// routine, then at once, or by the maximum step at each update with ramp rate control.
    fn set_direct_target(&mut self, now: u64, value: u8) {
        self.direct_target = value;
        if self.spin.is_some() || self.held {
            return;
        }
        if self.fan_drive() == 0 && value != 0 {
            self.start_spin(now);
        } else if self.reg(CONFIG2) & ENRC == 0 || value == 0 {
            self.drive = f32::from(value);
        }
    }

    fn enter_fsc(&mut self, now: u64) {
        self.errors = [0.0; 2];
        self.drive_fail_updates = 0;
        if self.held {
            return;
        }
        if self.target_off() {
            self.spin = None;
            self.drive = 0.0;
        } else if self.spin.is_none()
            && self.target <= self.valid_count()
            && self.tach_count() > self.valid_count()
        {
            self.start_spin(now);
        }
    }

    fn leave_fsc(&mut self, now: u64) {
        self.stall_mask_until = now + self.spin_time();
        self.set_direct_target(now, self.written);
    }

    /// The TACH Target's high byte was written: from `FFh` to a valid target, the algorithm
    /// starts the fan through the spin up routine.
    fn target_written(&mut self, now: u64) {
        let was_off = self.target_off();
        self.target = u16::from(self.reg(TARGET_HIGH)) << 5 | u16::from(self.reg(TARGET_LOW) >> 3);
        if !self.fsc() || self.held {
            return;
        }
        if self.target_off() {
            self.spin = None;
            self.drive = 0.0;
        } else if was_off && self.target <= self.valid_count() && self.spin.is_none() {
            self.errors = [0.0; 2];
            self.start_spin(now);
        }
    }

    fn start_spin(&mut self, now: u64) {
        let time = self.spin_time();
        let kick = if self.reg(SPIN_UP) & NO_KICK != 0 {
            0
        } else {
            time / 4
        };
        self.spin = Some(Spin {
            kick_end: now + kick,
            end: now + time,
        });
        self.drive = if kick > 0 {
            255.0
        } else {
            f32::from(self.spin_level())
        };
        self.stall_mask_until = now + time;
    }

    fn end_spin(&mut self, now: u64) {
        self.spin = None;
        let spinning = self.tach_count() <= self.valid_count();
        self.spin_failed = !spinning;
        self.spin_latched |= !spinning;
        if self.fsc() {
            if spinning {
                self.drive = f32::from(self.spin_level());
                self.errors = [0.0; 2];
            } else {
                self.start_spin(now);
            }
        } else {
            self.drive = f32::from(self.direct_target);
        }
    }

    /// The watchdog timer expired.
    fn hold(&mut self) {
        self.held = true;
        self.spin = None;
        self.drive = 255.0;
    }

    /// The stall detection of the Direct Setting mode, outside the spin up time.
    fn check_direct_stall(&mut self, now: u64) {
        if self.fsc() || now < self.stall_mask_until || self.spin.is_some() {
            return;
        }
        self.stall_active = self.tach_count() > self.valid_count();
        self.stall_latched |= self.stall_active;
    }

    fn next_event(&self, now: u64) -> u64 {
        let mut next = self.next_update;
        if let Some(spin) = self.spin {
            next = next.min(if now < spin.kick_end {
                spin.kick_end
            } else {
                spin.end
            });
        }
        next.max(now)
    }

    /// What happens at `now`, an event of this fan or another's.
    fn run(&mut self, now: u64, stall_checks: bool) {
        if let Some(spin) = self.spin {
            if now >= spin.end {
                self.end_spin(now);
            } else if now >= spin.kick_end {
                self.drive = f32::from(self.spin_level());
            }
        }
        if now >= self.next_update {
            self.update(now);
            self.next_update = now + self.update_time();
        }
        if stall_checks {
            self.check_direct_stall(now);
        }
    }

    /// A fan driver update, every Update Time.
    fn update(&mut self, now: u64) {
        if self.spin.is_some() || self.held {
            return;
        }
        if !self.fsc() {
            if self.reg(CONFIG2) & ENRC != 0 {
                let step = f32::from(self.reg(MAX_STEP) & 0x3F);
                let target = f32::from(self.direct_target);
                self.drive += (target - self.drive).clamp(-step, step);
            }
            return;
        }
        if self.target_off() {
            self.drive = 0.0;
            self.errors = [0.0; 2];
            self.drive_fail_updates = 0;
            self.drive_fail_active = false;
            return;
        }
        let valid = self.valid_count();
        if self.target > valid {
            // A target slower than the Valid TACH Count is ignored.
            return;
        }
        let reading = self.tach_count();
        if reading > valid {
            self.stall_active = true;
            self.stall_latched = true;
            self.start_spin(now);
            return;
        }
        self.stall_active = false;
        self.pid(reading, self.target);
        self.detect_drive_fail(reading, self.target);
    }

    /// One step of the RPM-based Fan Speed Control algorithm.
    fn pid(&mut self, reading: u16, target: u16) {
        let config2 = self.reg(CONFIG2);
        let gain = self.reg(GAIN);
        let gain_p = f32::from(1u8 << (gain & 0x03));
        let gain_i = f32::from(1u8 << ((gain >> 2) & 0x03));
        let gain_d = f32::from(1u8 << ((gain >> 4) & 0x03));
        let derivative = (config2 >> 3) & 0x03;
        // Positive while the fan is slower than its target.
        let error = (f32::from(reading) - f32::from(target)) / f32::from(target.max(1));
        let [e1, e2] = self.errors;
        self.errors = [error, e1];
        let window = match (config2 >> 1) & 0x03 {
            0 => 0.0,
            1 => 50.0,
            2 => 100.0,
            _ => 200.0,
        };
        let rpm_error = self.rpm_of(reading) - self.rpm_of(target);
        if -window <= rpm_error && rpm_error <= window {
            return;
        }
        let d_factor = match derivative {
            0 => 0.0,
            3 => 2.0,
            _ => 1.0,
        };
        let mut delta = 4.0 * gain_i * error
            + 4.0 * gain_p * (error - e1)
            + d_factor * gain_d * (error - 2.0 * e1 + e2);
        if derivative < 2 {
            let step = f32::from(self.reg(MAX_STEP) & 0x3F);
            delta = delta.clamp(-step, step);
        }
        let min = f32::from(self.reg(MIN_DRIVE));
        self.drive = (self.drive + delta).clamp(min, 255.0);
    }

    /// The Drive Fail detection: at full drive, the fan slower than its target by more than the
    /// band for the configured number of updates.
    fn detect_drive_fail(&mut self, reading: u16, target: u16) {
        let updates = match self.reg(SPIN_UP) >> 6 {
            0 => return,
            1 => 16,
            2 => 32,
            _ => 64,
        };
        let band =
            u16::from(self.reg(FAIL_BAND_HIGH)) << 5 | u16::from(self.reg(FAIL_BAND_LOW) >> 3);
        if self.fan_drive() == 255 && reading > target.saturating_add(band) {
            self.drive_fail_updates = self.drive_fail_updates.saturating_add(1);
            if self.drive_fail_updates >= updates {
                self.drive_fail_active = true;
                self.drive_fail_latched = true;
            }
        } else {
            self.drive_fail_updates = 0;
            self.drive_fail_active = false;
        }
    }
}

/// The EMC2301, EMC2302, EMC2303 or EMC2305.
#[derive(Debug, Clone)]
pub struct Emc230x {
    variant: Variant,
    address: u8,
    /// The Product Features register.
    features: u8,
    /// The drive every fan powers up at.
    default_drive: u8,
    configuration: u8,
    watch: bool,
    interrupt_enable: u8,
    polarity: u8,
    output: u8,
    base45: u8,
    base123: u8,
    lock: bool,
    fans: [Fan; 5],
    watchdog: Watchdog,
    /// The register selected by the last Send Byte, Write Byte or Block Write, and moved on by
    /// each byte since.
    pointer: u8,
    /// The next byte written selects the register.
    expect_pointer: bool,
    now: u64,
}

impl Emc230x {
    /// The device at `address` just powered up, its fans stopped. An EMC2303 or EMC2305 decodes
    /// its address from the pull-up on ADDR_SEL, and powers up with its fans off.
    pub fn new(variant: Variant, address: u8) -> Self {
        let adr = match address {
            0x2E => 0,
            0x2F => 1,
            0x2C => 2,
            0x2D => 3,
            0x4C => 4,
            0x4D => 5,
            _ => 0,
        };
        Emc230x::with_pull_up_codes(variant, address, adr, (0, 0))
    }

    /// An EMC2303 or EMC2305 just powered up with these pull-ups on its ADDR_SEL and CLK pins: its
    /// address, and with 22 kΩ or 33 kΩ on ADDR_SEL the drive of its fans from the pull-up on CLK.
    pub fn with_pull_ups(variant: Variant, addr_sel: PullUp, clk: PullUp) -> Self {
        let (address, adr) = addr_sel.address();
        let drive = if matches!(addr_sel, PullUp::R22k | PullUp::R33k) {
            clk.default_drive()
        } else {
            (0, 0)
        };
        Emc230x::with_pull_up_codes(variant, address, adr, drive)
    }

    fn with_pull_up_codes(variant: Variant, address: u8, adr: u8, drive: (u8, u8)) -> Self {
        let (default_drive, fsp) = if variant.decodes_pull_ups() {
            drive
        } else {
            (0, 0)
        };
        let mut device = Emc230x {
            variant,
            address,
            features: if variant.decodes_pull_ups() {
                adr << 3 | fsp
            } else {
                0
            },
            default_drive,
            configuration: 0,
            watch: false,
            interrupt_enable: 0,
            polarity: 0,
            output: 0,
            base45: 0,
            base123: 0,
            lock: false,
            fans: core::array::from_fn(|_| Fan::new(0)),
            watchdog: Watchdog::Off,
            pointer: 0,
            expect_pointer: false,
            now: 0,
        };
        device.power_on_reset();
        device
    }

    /// A power-on reset: the registers at their power-up values, the fans at the default drive,
    /// the watchdog timer in its power-up operation. The fans keep their speeds.
    pub fn power_on_reset(&mut self) {
        self.configuration = 0x40;
        self.watch = false;
        self.interrupt_enable = 0;
        self.polarity = 0;
        self.output = 0;
        self.base45 = 0;
        self.base123 = 0;
        self.lock = false;
        for fan in &mut self.fans {
            let (rpm, poles) = (fan.rpm, fan.poles);
            *fan = Fan::new(self.default_drive);
            fan.rpm = rpm;
            fan.poles = poles;
            fan.next_update += self.now;
        }
        self.watchdog = Watchdog::PowerUp;
        self.pointer = 0;
        self.expect_pointer = false;
    }

    /// The product.
    pub fn variant(&self) -> Variant {
        self.variant
    }

    /// The device's SMBus address.
    pub fn address(&self) -> u8 {
        self.address
    }

    /// Time since power-up, ns.
    pub fn now(&self) -> u64 {
        self.now
    }

    /// Sets the speed of fan `fan` (0 for FAN1), RPM.
    pub fn set_fan_rpm(&mut self, fan: usize, rpm: f32) {
        self.fans[fan].rpm = rpm;
    }

    /// The speed of fan `fan`, RPM.
    pub fn fan_rpm(&self, fan: usize) -> f32 {
        self.fans[fan].rpm
    }

    /// Sets the poles of fan `fan`, the tachometer giving `poles` pulses a revolution (2 at
    /// power-up).
    pub fn set_fan_poles(&mut self, fan: usize, poles: u8) {
        self.fans[fan].poles = poles.max(1);
    }

    /// The TACH Reading count of fan `fan`.
    pub fn tach_count(&self, fan: usize) -> u16 {
        self.fans[fan].tach_count()
    }

    /// The drive setting of fan `fan`, `0..=255`.
    pub fn fan_drive(&self, fan: usize) -> u8 {
        self.fans[fan].fan_drive()
    }

    /// The duty cycle of the PWM pin of fan `fan`, 0.0 to 1.0, after its polarity.
    pub fn pwm_duty(&self, fan: usize) -> f32 {
        let duty = f32::from(self.fan_drive(fan)) / 255.0;
        if self.polarity >> fan & 0x01 != 0 {
            1.0 - duty
        } else {
            duty
        }
    }

    /// The frequency of the PWM pin of fan `fan`, Hz.
    pub fn pwm_frequency(&self, fan: usize) -> f32 {
        let code = match fan {
            0..=2 => self.base123 >> (2 * fan),
            _ => self.base45 >> (2 * (fan - 3)),
        };
        let base = match code & 0x03 {
            0 => 26_000.0,
            1 => 19_531.0,
            2 => 4_882.0,
            _ => 2_441.0,
        };
        base / f32::from(self.fans[fan].reg(DIVIDE).max(1))
    }

    /// The ALERT pin is asserted (low).
    pub fn alert(&self) -> bool {
        if self.configuration & MASK != 0 {
            return false;
        }
        self.watch
            || self.fans().iter().enumerate().any(|(i, fan)| {
                self.interrupt_enable >> i & 0x01 != 0
                    && (fan.stall_latched || fan.spin_latched || fan.drive_fail_latched)
            })
    }

    /// The Alert Response Address (`0x0C`) read: with ALERT asserted, the device answers with its
    /// address and sets the MASK bit, which releases ALERT; otherwise it does not answer.
    pub fn alert_response(&mut self) -> Option<u8> {
        if self.alert() {
            self.configuration |= MASK;
            Some(self.address)
        } else {
            None
        }
    }

    /// A register as read, without the side effects of a read.
    pub fn register(&self, addr: u8) -> u8 {
        let status = |bit: fn(&Fan) -> bool| {
            self.fans()
                .iter()
                .enumerate()
                .fold(0, |acc, (i, fan)| acc | u8::from(bit(fan)) << i)
        };
        match addr {
            CONFIGURATION => self.configuration,
            FAN_STATUS => {
                (if self.watch { WATCH } else { 0 })
                    | u8::from(status(|f| f.drive_fail_latched) != 0) << 2
                    | u8::from(status(|f| f.spin_latched) != 0) << 1
                    | u8::from(status(|f| f.stall_latched) != 0)
            }
            STALL_STATUS => status(|f| f.stall_latched),
            SPIN_STATUS => status(|f| f.spin_latched),
            DRIVE_FAIL_STATUS => status(|f| f.drive_fail_latched),
            FAN_INTERRUPT_ENABLE => self.interrupt_enable,
            PWM_POLARITY => self.polarity,
            PWM_OUTPUT => self.output,
            PWM_BASE45 => self.base45,
            PWM_BASE123 => self.base123,
            SOFTWARE_LOCK => u8::from(self.lock),
            PRODUCT_FEATURES => self.features,
            PRODUCT_ID => self.variant.product_id(),
            MANUFACTURER_ID => 0x5D,
            REVISION => 0x80,
            _ => match self.fan_register(addr) {
                Some((fan, offset)) => {
                    let fan = &self.fans[fan];
                    match offset {
                        SETTING => fan.fan_drive(),
                        READING_HIGH => (fan.tach_count() >> 5) as u8,
                        READING_LOW => ((fan.tach_count() & 0x1F) << 3) as u8,
                        _ => fan.reg(offset),
                    }
                }
                None => 0,
            },
        }
    }

    /// Lets `ns` nanoseconds go by.
    pub fn advance(&mut self, ns: u64) {
        let end = self.now.saturating_add(ns);
        loop {
            let next = self.next_event();
            if next > end {
                break;
            }
            self.now = next;
            self.run_watchdog();
            let stall_checks = self.watchdog != Watchdog::PowerUp;
            let (now, count) = (self.now, self.variant.fans());
            for fan in &mut self.fans[..count] {
                fan.run(now, stall_checks);
            }
        }
        self.now = end;
        if self.watchdog != Watchdog::PowerUp {
            let (now, count) = (self.now, self.variant.fans());
            for fan in &mut self.fans[..count] {
                fan.check_direct_stall(now);
            }
        }
    }

    fn fans(&self) -> &[Fan] {
        &self.fans[..self.variant.fans()]
    }

    fn next_event(&self) -> u64 {
        let mut next = self
            .fans()
            .iter()
            .map(|fan| fan.next_event(self.now))
            .min()
            .unwrap_or(u64::MAX);
        if let Some(deadline) = self.watchdog_deadline() {
            next = next.min(deadline.max(self.now));
        }
        next
    }

    fn watchdog_deadline(&self) -> Option<u64> {
        match self.watchdog {
            Watchdog::PowerUp => Some(WATCHDOG_NS),
            Watchdog::Continuous(deadline) => deadline,
            Watchdog::Off => None,
        }
    }

    fn run_watchdog(&mut self) {
        if self.watchdog_deadline().is_some_and(|d| self.now >= d) {
            self.watch = true;
            let count = self.variant.fans();
            for fan in &mut self.fans[..count] {
                fan.hold();
            }
            self.watchdog = match self.watchdog {
                Watchdog::Continuous(_) => Watchdog::Continuous(None),
                _ => Watchdog::Off,
            };
        }
    }

    /// The host programmed a fan: the watchdog timer's power-up operation ends.
    fn fan_programmed(&mut self) {
        if self.watchdog == Watchdog::PowerUp {
            self.watchdog = Watchdog::Off;
        }
    }

    /// The fan and register of a fan driver's register, for the fans of the product.
    fn fan_register(&self, addr: u8) -> Option<(usize, u8)> {
        let fan = usize::from(addr.checked_sub(FAN_BASE)? >> 4);
        let offset = addr & 0x0F;
        (fan < self.variant.fans() && offset != 0x4).then_some((fan, offset))
    }

    fn read_register(&mut self, addr: u8) -> u8 {
        let value = self.register(addr);
        let count = self.variant.fans();
        match addr {
            FAN_STATUS => self.watch = false,
            STALL_STATUS => {
                for fan in &mut self.fans[..count] {
                    fan.stall_latched &= fan.stall_active;
                }
            }
            SPIN_STATUS => {
                for fan in &mut self.fans[..count] {
                    fan.spin_latched &= fan.spin_failed;
                }
            }
            DRIVE_FAIL_STATUS => {
                for fan in &mut self.fans[..count] {
                    fan.drive_fail_latched &= fan.drive_fail_active;
                }
            }
            _ => {}
        }
        value
    }

    fn write_register(&mut self, addr: u8, value: u8) {
        let now = self.now;
        match addr {
            CONFIGURATION if !self.lock => {
                self.configuration = value & 0xE3;
                match (value & WD_EN != 0, self.watchdog) {
                    (true, Watchdog::Continuous(_)) => {}
                    (true, _) => self.watchdog = Watchdog::Continuous(Some(now + WATCHDOG_NS)),
                    (false, Watchdog::Continuous(_)) => self.watchdog = Watchdog::Off,
                    (false, _) => {}
                }
            }
            FAN_INTERRUPT_ENABLE => self.interrupt_enable = value & 0x1F,
            PWM_POLARITY => self.polarity = value & 0x1F,
            PWM_OUTPUT => self.output = value & 0x1F,
            PWM_BASE45 => self.base45 = value & 0x0F,
            PWM_BASE123 => self.base123 = value & 0x3F,
            SOFTWARE_LOCK => self.lock |= value & 0x01 != 0,
            _ => {
                if let Some((fan, offset)) = self.fan_register(addr) {
                    self.write_fan_register(fan, offset, value);
                }
            }
        }
    }

    fn write_fan_register(&mut self, index: usize, offset: u8, value: u8) {
        let now = self.now;
        let locked = self.lock;
        let fan = &mut self.fans[index];
        let i = usize::from(offset);
        match offset {
            SETTING => {
                if !fan.fsc() {
                    fan.written = value;
                    fan.held = false;
                    fan.set_direct_target(now, value);
                }
                self.fan_programmed();
            }
            DIVIDE => fan.regs[i] = value,
            CONFIG1 => {
                let was_fsc = fan.fsc();
                fan.regs[i] = value;
                if value & ENAG != 0 {
                    if fan.held {
                        fan.held = false;
                        fan.drive = f32::from(fan.spin_level());
                    }
                    if !was_fsc {
                        fan.enter_fsc(now);
                    }
                    self.fan_programmed();
                } else if was_fsc {
                    fan.leave_fsc(now);
                }
            }
            TARGET_LOW => fan.regs[i] = value & 0xF8,
            TARGET_HIGH => {
                fan.regs[i] = value;
                fan.target_written(now);
            }
            _ if locked => {}
            CONFIG2 => fan.regs[i] = value & 0x7E,
            GAIN | MAX_STEP => fan.regs[i] = value & 0x3F,
            FAIL_BAND_LOW => fan.regs[i] = value & 0xF8,
            SPIN_UP | MIN_DRIVE | VALID_TACH | FAIL_BAND_HIGH => fan.regs[i] = value,
            // The TACH Reading registers.
            _ => {}
        }
    }
}

impl I2cTarget for Emc230x {
    fn start(&mut self, read: bool) -> bool {
        self.expect_pointer = !read;
        if let Watchdog::Continuous(deadline) = &mut self.watchdog {
            *deadline = None;
        }
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        if self.expect_pointer {
            self.pointer = byte;
            self.expect_pointer = false;
        } else {
            self.write_register(self.pointer, byte);
            self.pointer = self.pointer.wrapping_add(1);
        }
        true
    }

    fn read(&mut self, ack: bool) -> u8 {
        let value = self.read_register(self.pointer);
        if ack {
            self.pointer = self.pointer.wrapping_add(1);
        }
        value
    }

    fn stop(&mut self) {
        self.expect_pointer = false;
        if let Watchdog::Continuous(deadline) = &mut self.watchdog {
            *deadline = Some(self.now + WATCHDOG_NS);
        }
    }
}

/// A drive setting, rounded.
fn round_u8(value: f32) -> u8 {
    (value + 0.5).clamp(0.0, 255.0) as u8
}

#[cfg(test)]
mod tests;
