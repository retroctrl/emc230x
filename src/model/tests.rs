// Copyright (c) 2026 Georges Palauqui
// SPDX-License-Identifier: MPL-2.0
//
// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at http://mozilla.org/MPL/2.0/.

use std::vec::Vec;

use i2c_target::I2cTarget;

use super::*;

const ADDRESS: u8 = 0x2F;

/// Writes the pointer and `data`, as the bus does.
fn write_bytes(m: &mut Emc230x, reg: u8, data: &[u8]) {
    assert!(m.start(false));
    assert!(m.write(reg));
    for &byte in data {
        assert!(m.write(byte));
    }
    m.stop();
}

/// Reads `n` bytes from the pointer as it is.
fn read_bytes(m: &mut Emc230x, n: usize) -> Vec<u8> {
    assert!(m.start(true));
    let bytes = (0..n).map(|i| m.read(i + 1 < n)).collect();
    m.stop();
    bytes
}

/// Reads a register: the pointer, then a byte.
fn read(m: &mut Emc230x, reg: u8) -> u8 {
    write_bytes(m, reg, &[]);
    read_bytes(m, 1)[0]
}

fn fan_reg(fan: u8, offset: u8) -> u8 {
    FAN_BASE + 0x10 * fan + offset
}

/// An EMC2302 whose fans spin at 3000 RPM.
fn spinning() -> Emc230x {
    let mut m = Emc230x::new(Variant::Emc2302, ADDRESS);
    m.set_fan_rpm(0, 3000.0);
    m.set_fan_rpm(1, 3000.0);
    m
}

/// Runs `ms` milliseconds with fan `fan`'s speed following its drive, up to `max_rpm`.
fn run_fan(m: &mut Emc230x, fan: usize, max_rpm: f32, ms: u64) {
    for _ in 0..ms / 10 {
        let rpm = max_rpm * f32::from(m.fan_drive(fan)) / 255.0;
        m.set_fan_rpm(fan, rpm);
        m.advance(10 * MS);
    }
}

/// The TACH count of `rpm` at the power-up settings (5 edges, multiplier 2, 2 poles).
fn count_of(rpm: f32) -> u16 {
    (4.0 * 2.0 * TACH_CLOCK_MINUTE / (2.0 * rpm)) as u16
}

fn write_target(m: &mut Emc230x, fan: u8, count: u16) {
    write_bytes(m, fan_reg(fan, TARGET_LOW), &[((count & 0x1F) << 3) as u8, (count >> 5) as u8]);
}

#[test]
fn power_up_values() {
    let mut m = Emc230x::new(Variant::Emc2302, ADDRESS);
    let common = [
        (0x20, 0x40),
        (0x24, 0x00),
        (0x25, 0x00),
        (0x26, 0x00),
        (0x27, 0x00),
        (0x29, 0x00),
        (0x2A, 0x00),
        (0x2B, 0x00),
        (0x2C, 0x00),
        (0x2D, 0x00),
        (0xEF, 0x00),
        (0xFC, 0x00),
        (0xFD, 0x36),
        (0xFE, 0x5D),
        (0xFF, 0x80),
    ];
    for (reg, value) in common {
        assert_eq!(read(&mut m, reg), value, "{reg:#04x}");
    }
    let fan = [
        0x00, 0x01, 0x2B, 0x28, 0x00, 0x2A, 0x19, 0x10, 0x66, 0xF5, 0x00, 0x00, 0xF8, 0xFF, 0xFF,
        0xF8,
    ];
    for base in [0x30, 0x40] {
        for (offset, &value) in fan.iter().enumerate() {
            let reg = base + offset as u8;
            assert_eq!(read(&mut m, reg), value, "{reg:#04x}");
        }
    }
    // The registers of fans 3 to 5, and the undefined ones.
    for reg in [0x50, 0x52, 0x72, 0x21, 0x28, 0x80, 0xEE] {
        assert_eq!(read(&mut m, reg), 0x00, "{reg:#04x}");
    }
}

#[test]
fn products_and_their_fans() {
    for (variant, id, fans) in [
        (Variant::Emc2301, 0x37, 1),
        (Variant::Emc2302, 0x36, 2),
        (Variant::Emc2303, 0x35, 3),
        (Variant::Emc2305, 0x34, 5),
    ] {
        let mut m = Emc230x::new(variant, 0x2E);
        assert_eq!(m.variant().fans(), fans);
        assert_eq!(read(&mut m, PRODUCT_ID), id);
        for fan in 0..5u8 {
            let config1 = read(&mut m, fan_reg(fan, CONFIG1));
            assert_eq!(config1, if usize::from(fan) < fans { 0x2B } else { 0x00 });
        }
        // A fan the product lacks ignores writes.
        write_bytes(&mut m, fan_reg(fans as u8, DIVIDE), &[0x05]);
        assert_eq!(m.register(fan_reg(fans as u8, DIVIDE)), 0x00);
    }
}

#[test]
fn pull_ups_set_the_address_and_the_default_drive() {
    let m = Emc230x::with_pull_ups(Variant::Emc2305, PullUp::R22k, PullUp::R15k);
    assert_eq!(m.address(), 0x4C);
    assert_eq!(m.register(PRODUCT_FEATURES), 0x23);
    for fan in 0..5 {
        assert_eq!(m.fan_drive(fan), 191);
        assert_eq!(m.register(fan_reg(fan as u8, SETTING)), 191);
    }

    let m = Emc230x::with_pull_ups(Variant::Emc2303, PullUp::R33k, PullUp::R22k);
    assert_eq!(m.address(), 0x4D);
    assert_eq!(m.register(PRODUCT_FEATURES), 0x2C);
    assert_eq!(m.fan_drive(0), 255);

    // CLK is a clock pin: no default drive.
    let m = Emc230x::with_pull_ups(Variant::Emc2303, PullUp::R10k, PullUp::R22k);
    assert_eq!(m.address(), 0x2C);
    assert_eq!(m.register(PRODUCT_FEATURES), 0x10);
    assert_eq!(m.fan_drive(0), 0);

    assert_eq!(Emc230x::new(Variant::Emc2305, 0x4D).register(PRODUCT_FEATURES), 0x28);
    // The EMC2301 and EMC2302 have no Product Features register.
    assert_eq!(Emc230x::new(Variant::Emc2302, 0x2F).register(PRODUCT_FEATURES), 0x00);
}

#[test]
fn block_reads_and_writes_go_on_to_the_next_register() {
    let mut m = Emc230x::new(Variant::Emc2302, ADDRESS);
    write_bytes(&mut m, PRODUCT_ID, &[]);
    assert_eq!(read_bytes(&mut m, 3), [0x36, 0x5D, 0x80]);
    // The last byte was not acknowledged: the pointer stayed on it.
    assert_eq!(read_bytes(&mut m, 1), [0x80]);
    // From FFh to 00h.
    assert_eq!(read_bytes(&mut m, 2), [0x80, 0x00]);

    write_bytes(&mut m, fan_reg(0, DIVIDE), &[0x04, 0x0B, 0x6A]);
    assert_eq!(m.register(fan_reg(0, DIVIDE)), 0x04);
    assert_eq!(m.register(fan_reg(0, CONFIG1)), 0x0B);
    assert_eq!(m.register(fan_reg(0, CONFIG2)), 0x6A);
    // A Write Byte moves the pointer too.
    write_bytes(&mut m, fan_reg(0, MAX_STEP), &[0x20]);
    assert_eq!(read_bytes(&mut m, 1), [0x66]);
}

#[test]
fn writes_keep_the_implemented_bits() {
    let mut m = Emc230x::new(Variant::Emc2305, 0x2E);
    for (reg, value) in [
        (CONFIGURATION, 0xE3),
        (FAN_INTERRUPT_ENABLE, 0x1F),
        (PWM_POLARITY, 0x1F),
        (PWM_OUTPUT, 0x1F),
        (PWM_BASE45, 0x0F),
        (PWM_BASE123, 0x3F),
        (fan_reg(0, CONFIG2), 0x7E),
        (fan_reg(0, GAIN), 0x3F),
        (fan_reg(0, MAX_STEP), 0x3F),
        (fan_reg(0, FAIL_BAND_LOW), 0xF8),
        (fan_reg(0, FAIL_BAND_HIGH), 0xFF),
        (fan_reg(0, TARGET_LOW), 0xF8),
    ] {
        write_bytes(&mut m, reg, &[0xFF]);
        assert_eq!(m.register(reg), value, "{reg:#04x}");
    }
    // Read only.
    for reg in [
        FAN_STATUS,
        STALL_STATUS,
        fan_reg(0, READING_HIGH),
        PRODUCT_FEATURES,
        PRODUCT_ID,
        MANUFACTURER_ID,
        REVISION,
    ] {
        let before = m.register(reg);
        write_bytes(&mut m, reg, &[0x5A]);
        assert_eq!(m.register(reg), before, "{reg:#04x}");
    }
}

#[test]
fn tach_reading_follows_the_fan() {
    let mut m = Emc230x::new(Variant::Emc2302, ADDRESS);
    m.set_fan_rpm(0, 4000.0);
    assert_eq!(m.tach_count(0), 1966);
    assert_eq!(read(&mut m, fan_reg(0, READING_HIGH)), 0x3D);
    assert_eq!(read(&mut m, fan_reg(0, READING_LOW)), 0x70);
    // Range 500 RPM (multiplier 1), 9 edges.
    write_bytes(&mut m, fan_reg(0, CONFIG1), &[0x1B]);
    assert_eq!(m.tach_count(0), 1966);
    m.set_fan_poles(0, 4);
    assert_eq!(m.tach_count(0), 983);
    // A stopped fan.
    m.set_fan_rpm(1, 0.0);
    assert_eq!(read(&mut m, fan_reg(1, READING_HIGH)), 0xFF);
    assert_eq!(read(&mut m, fan_reg(1, READING_LOW)), 0xF8);
}

#[test]
fn direct_setting_spins_the_fan_up() {
    let mut m = spinning();
    write_bytes(&mut m, fan_reg(0, SETTING), &[128]);
    // The kick: full drive for a quarter of the 500 ms spin up time.
    assert_eq!(m.fan_drive(0), 255);
    m.advance(125 * MS - 1);
    assert_eq!(m.fan_drive(0), 255);
    m.advance(1);
    assert_eq!(m.fan_drive(0), 153);
    m.advance(375 * MS - 1);
    assert_eq!(m.fan_drive(0), 153);
    m.advance(1);
    assert_eq!(m.fan_drive(0), 128);
    assert_eq!(read(&mut m, fan_reg(0, SETTING)), 128);
    // From a spinning fan the setting applies at once, and 0 stops it at once.
    write_bytes(&mut m, fan_reg(0, SETTING), &[200]);
    assert_eq!(m.fan_drive(0), 200);
    write_bytes(&mut m, fan_reg(0, SETTING), &[0]);
    assert_eq!(m.fan_drive(0), 0);
    assert_eq!(m.fan_drive(1), 0);
}

#[test]
fn no_kick_spins_up_at_the_spin_level() {
    let mut m = spinning();
    // No kick, 35 %, 250 ms.
    write_bytes(&mut m, fan_reg(0, SPIN_UP), &[0x24]);
    write_bytes(&mut m, fan_reg(0, SETTING), &[100]);
    assert_eq!(m.fan_drive(0), 89);
    m.advance(250 * MS);
    assert_eq!(m.fan_drive(0), 100);
}

#[test]
fn ramp_rate_control_steps_at_each_update() {
    let mut m = spinning();
    write_bytes(&mut m, fan_reg(0, CONFIG2), &[0x68]);
    write_bytes(&mut m, fan_reg(0, SETTING), &[100]);
    m.advance(500 * MS);
    assert_eq!(m.fan_drive(0), 100);
    write_bytes(&mut m, fan_reg(0, SETTING), &[200]);
    assert_eq!(m.fan_drive(0), 100);
    // The updates every 400 ms, the first at 800 ms.
    m.advance(300 * MS);
    assert_eq!(m.fan_drive(0), 116);
    m.advance(400 * MS);
    assert_eq!(m.fan_drive(0), 132);
    m.advance(3_000 * MS);
    assert_eq!(m.fan_drive(0), 200);
    write_bytes(&mut m, fan_reg(0, SETTING), &[190]);
    m.advance(400 * MS);
    assert_eq!(m.fan_drive(0), 190);
}

#[test]
fn a_fan_that_does_not_start_fails_its_spin_up() {
    let mut m = Emc230x::new(Variant::Emc2302, ADDRESS);
    m.set_fan_rpm(0, 3000.0);
    write_bytes(&mut m, fan_reg(1, SETTING), &[128]);
    m.advance(500 * MS);
    assert_eq!(m.fan_drive(1), 128);
    assert_eq!(read(&mut m, FAN_STATUS), 0x03);
    assert_eq!(read(&mut m, SPIN_STATUS), 0x02);
    assert_eq!(read(&mut m, STALL_STATUS), 0x02);
    // The fan still stalled: the bits stay.
    assert_eq!(read(&mut m, SPIN_STATUS), 0x02);
    assert_eq!(read(&mut m, STALL_STATUS), 0x02);
    // Spinning again: the next reads clear them.
    m.set_fan_rpm(1, 3000.0);
    write_bytes(&mut m, fan_reg(1, SETTING), &[0]);
    write_bytes(&mut m, fan_reg(1, SETTING), &[128]);
    m.advance(500 * MS);
    assert_eq!(read(&mut m, STALL_STATUS), 0x02);
    assert_eq!(read(&mut m, STALL_STATUS), 0x00);
    assert_eq!(read(&mut m, SPIN_STATUS), 0x02);
    assert_eq!(read(&mut m, SPIN_STATUS), 0x00);
    assert_eq!(read(&mut m, FAN_STATUS), 0x00);
}

#[test]
fn a_stopped_fan_reads_stalled_once_the_power_up_watchdog_is_off() {
    let mut m = Emc230x::new(Variant::Emc2302, ADDRESS);
    m.advance(1_000 * MS);
    assert_eq!(m.register(STALL_STATUS), 0x00);
    write_bytes(&mut m, fan_reg(0, SETTING), &[0]);
    m.advance(MS);
    assert_eq!(m.register(STALL_STATUS), 0x03);
}

#[test]
fn direct_setting_detects_a_stall_after_the_spin_up_time() {
    let mut m = spinning();
    write_bytes(&mut m, fan_reg(0, SETTING), &[128]);
    m.advance(500 * MS);
    m.set_fan_rpm(0, 0.0);
    m.advance(MS);
    assert_eq!(m.register(STALL_STATUS), 0x01);
    assert_eq!(m.register(FAN_STATUS), 0x01);
}

#[test]
fn fan_speed_control_reaches_the_target() {
    let mut m = Emc230x::new(Variant::Emc2302, ADDRESS);
    m.set_fan_rpm(1, 3000.0);
    write_target(&mut m, 0, count_of(3000.0));
    write_bytes(&mut m, fan_reg(0, CONFIG1), &[0xAB]);
    // The spin up routine from a stopped fan.
    assert_eq!(m.fan_drive(0), 255);
    run_fan(&mut m, 0, 6000.0, 30_000);
    let rpm = m.fan_rpm(0);
    assert!((rpm - 3000.0).abs() < 30.0, "{rpm} RPM");
    assert_eq!(m.register(STALL_STATUS), 0x00);
    // The Fan Setting is read only.
    let drive = m.fan_drive(0);
    write_bytes(&mut m, fan_reg(0, SETTING), &[10]);
    assert_eq!(m.fan_drive(0), drive);
    assert_eq!(m.register(fan_reg(0, SETTING)), drive);
    // The minimum drive holds a target below it.
    write_target(&mut m, 0, count_of(1500.0));
    run_fan(&mut m, 0, 6000.0, 30_000);
    assert_eq!(m.fan_drive(0), 0x66);
    // A target beyond the Valid TACH Count is ignored.
    write_target(&mut m, 0, count_of(1000.0));
    run_fan(&mut m, 0, 6000.0, 5_000);
    assert_eq!(m.fan_drive(0), 0x66);
    // FFh stops the fan.
    write_bytes(&mut m, fan_reg(0, TARGET_HIGH), &[0xFF]);
    assert_eq!(m.fan_drive(0), 0);
}

#[test]
fn the_target_applies_when_its_high_byte_is_written() {
    let mut m = Emc230x::new(Variant::Emc2302, ADDRESS);
    write_bytes(&mut m, fan_reg(0, TARGET_LOW), &[0x48]);
    assert_eq!(m.register(fan_reg(0, TARGET_LOW)), 0x48);
    assert_eq!(m.fans[0].target, TACH_MAX);
    write_bytes(&mut m, fan_reg(0, TARGET_HIGH), &[0x51]);
    assert_eq!(m.fans[0].target, 0x51 << 5 | 0x09);
}

#[test]
fn fan_speed_control_respins_a_stalled_fan() {
    let mut m = Emc230x::new(Variant::Emc2302, ADDRESS);
    m.set_fan_rpm(1, 3000.0);
    write_target(&mut m, 0, count_of(3000.0));
    write_bytes(&mut m, fan_reg(0, CONFIG1), &[0xAB]);
    run_fan(&mut m, 0, 6000.0, 10_000);
    // The fan blocked: the next update finds it stalled and spins it up again.
    m.set_fan_rpm(0, 0.0);
    m.advance(400 * MS);
    assert_eq!(m.register(STALL_STATUS), 0x01);
    assert_eq!(m.fan_drive(0), 255);
    // Still blocked at the end of the spin up routine: it fails, and starts again.
    m.advance(500 * MS);
    assert_eq!(m.register(SPIN_STATUS), 0x01);
    assert_eq!(m.fan_drive(0), 255);
}

#[test]
fn drive_fail_flags_a_fan_too_slow_at_full_drive() {
    let mut m = Emc230x::new(Variant::Emc2302, ADDRESS);
    m.set_fan_rpm(1, 3000.0);
    // Drive fail after 16 updates.
    write_bytes(&mut m, fan_reg(0, SPIN_UP), &[0x59]);
    write_target(&mut m, 0, count_of(3000.0));
    write_bytes(&mut m, fan_reg(0, CONFIG1), &[0xAB]);
    // At full drive after some 3.5 s, then 16 updates of 400 ms.
    run_fan(&mut m, 0, 2000.0, 5_000);
    assert_eq!(m.fan_drive(0), 255);
    assert_eq!(m.register(DRIVE_FAIL_STATUS), 0x00);
    run_fan(&mut m, 0, 2000.0, 10_000);
    assert_eq!(m.register(DRIVE_FAIL_STATUS), 0x01);
    assert_eq!(m.register(FAN_STATUS), 0x04);
}

#[test]
fn power_up_watchdog_drives_the_fans_at_full_scale() {
    let mut m = spinning();
    // Other registers do not stop it.
    write_bytes(&mut m, fan_reg(0, DIVIDE), &[0x02]);
    m.advance(4_000 * MS - 1);
    assert_eq!(m.fan_drive(0), 0);
    assert!(!m.alert());
    m.advance(1);
    assert_eq!(m.fan_drive(0), 255);
    assert_eq!(m.fan_drive(1), 255);
    assert!(m.alert());
    assert_eq!(read(&mut m, FAN_STATUS), 0x80);
    assert_eq!(read(&mut m, FAN_STATUS), 0x00);
    assert!(!m.alert());
    // The fans stay at full scale until programmed, and the watchdog does not start again.
    m.advance(10_000 * MS);
    assert_eq!(m.fan_drive(0), 255);
    write_bytes(&mut m, fan_reg(0, SETTING), &[64]);
    assert_eq!(m.fan_drive(0), 64);
    assert_eq!(m.fan_drive(1), 255);
    assert_eq!(m.register(FAN_STATUS), 0x00);
}

#[test]
fn programming_a_fan_stops_the_power_up_watchdog() {
    let mut m = spinning();
    m.advance(1_000 * MS);
    write_bytes(&mut m, fan_reg(1, SETTING), &[0]);
    m.advance(10_000 * MS);
    assert_eq!(m.register(FAN_STATUS), 0x00);
    assert_eq!(m.fan_drive(0), 0);

    let mut m = spinning();
    write_bytes(&mut m, fan_reg(0, CONFIG1), &[0xAB]);
    m.advance(10_000 * MS);
    assert_eq!(m.register(FAN_STATUS), 0x00);
}

#[test]
fn continuous_watchdog_restarts_at_each_transaction() {
    let mut m = spinning();
    write_bytes(&mut m, fan_reg(0, SETTING), &[100]);
    write_bytes(&mut m, CONFIGURATION, &[0x60]);
    m.advance(3_000 * MS);
    read(&mut m, PRODUCT_ID);
    m.advance(3_000 * MS);
    assert_eq!(m.register(FAN_STATUS), 0x00);
    m.advance(1_000 * MS);
    assert_eq!(m.register(FAN_STATUS), 0x80);
    assert_eq!(m.fan_drive(0), 255);
    // Not again until a transaction.
    m.advance(10_000 * MS);
    assert_eq!(read(&mut m, FAN_STATUS), 0x80);
    m.advance(4_000 * MS);
    assert_eq!(m.register(FAN_STATUS), 0x80);
    // WD_EN cleared: off.
    read(&mut m, FAN_STATUS);
    write_bytes(&mut m, CONFIGURATION, &[0x40]);
    m.advance(10_000 * MS);
    assert_eq!(m.register(FAN_STATUS), 0x00);
}

#[test]
fn alert_follows_the_interrupt_enables_and_mask() {
    let mut m = Emc230x::new(Variant::Emc2302, ADDRESS);
    m.set_fan_rpm(0, 3000.0);
    write_bytes(&mut m, fan_reg(1, SETTING), &[128]);
    m.advance(500 * MS);
    assert_eq!(m.register(STALL_STATUS), 0x02);
    assert!(!m.alert());
    write_bytes(&mut m, FAN_INTERRUPT_ENABLE, &[0x01]);
    assert!(!m.alert());
    write_bytes(&mut m, FAN_INTERRUPT_ENABLE, &[0x02]);
    assert!(m.alert());
    write_bytes(&mut m, CONFIGURATION, &[0xC0]);
    assert!(!m.alert());
    assert_eq!(m.alert_response(), None);
    write_bytes(&mut m, CONFIGURATION, &[0x40]);
    // The Alert Response Address sets MASK.
    assert_eq!(m.alert_response(), Some(ADDRESS));
    assert!(!m.alert());
    assert_eq!(m.register(CONFIGURATION), 0xC0);
}

#[test]
fn software_lock_freezes_the_locked_registers() {
    let mut m = spinning();
    write_bytes(&mut m, SOFTWARE_LOCK, &[0x01]);
    for reg in [
        CONFIGURATION,
        fan_reg(0, CONFIG2),
        fan_reg(0, GAIN),
        fan_reg(0, SPIN_UP),
        fan_reg(0, MAX_STEP),
        fan_reg(0, MIN_DRIVE),
        fan_reg(0, VALID_TACH),
        fan_reg(0, FAIL_BAND_LOW),
        fan_reg(0, FAIL_BAND_HIGH),
    ] {
        let before = m.register(reg);
        write_bytes(&mut m, reg, &[0x00]);
        assert_eq!(m.register(reg), before, "{reg:#04x}");
    }
    // The others stay writable, and the lock stays until a power cycle.
    write_bytes(&mut m, fan_reg(0, DIVIDE), &[0x03]);
    assert_eq!(m.register(fan_reg(0, DIVIDE)), 0x03);
    write_bytes(&mut m, fan_reg(0, SETTING), &[90]);
    assert_eq!(m.fan_drive(0), 255);
    write_bytes(&mut m, SOFTWARE_LOCK, &[0x00]);
    assert_eq!(m.register(SOFTWARE_LOCK), 0x01);
    m.power_on_reset();
    assert_eq!(m.register(SOFTWARE_LOCK), 0x00);
    assert_eq!(m.register(fan_reg(0, DIVIDE)), 0x01);
    assert_eq!(m.fan_rpm(0), 3000.0);
}

#[test]
fn pwm_outputs_follow_polarity_base_and_divide() {
    let mut m = Emc230x::new(Variant::Emc2305, 0x2E);
    write_bytes(&mut m, fan_reg(0, SETTING), &[0]);
    assert_eq!(m.pwm_duty(1), 0.0);
    write_bytes(&mut m, PWM_POLARITY, &[0x02]);
    assert_eq!(m.pwm_duty(1), 1.0);
    assert_eq!(m.pwm_duty(0), 0.0);
    assert_eq!(m.pwm_frequency(0), 26_000.0);
    write_bytes(&mut m, PWM_BASE123, &[0b11_01_00]);
    write_bytes(&mut m, PWM_BASE45, &[0b10_00]);
    write_bytes(&mut m, fan_reg(1, DIVIDE), &[4]);
    let frequencies: Vec<f32> = (0..5).map(|fan| m.pwm_frequency(fan)).collect();
    assert_eq!(frequencies, [26_000.0, 19_531.0 / 4.0, 2_441.0, 26_000.0, 4_882.0]);
    // A divide of 0 is 1.
    write_bytes(&mut m, fan_reg(2, DIVIDE), &[0]);
    assert_eq!(m.pwm_frequency(2), 2_441.0);
}

mod driver {
    use std::sync::{Arc, Mutex};

    use i2c_target::{Controller, I2cTarget};

    use super::*;
    use crate::{Emc230x as Driver, FanControl, FanSelect};

    #[derive(Clone)]
    struct Shared(Arc<Mutex<Emc230x>>);

    impl Shared {
        fn new(device: Emc230x) -> Self {
            Shared(Arc::new(Mutex::new(device)))
        }

        fn lock(&self) -> std::sync::MutexGuard<'_, Emc230x> {
            self.0.lock().unwrap()
        }
    }

    impl I2cTarget for Shared {
        fn start(&mut self, read: bool) -> bool {
            self.lock().start(read)
        }

        fn write(&mut self, byte: u8) -> bool {
            self.lock().write(byte)
        }

        fn read(&mut self, ack: bool) -> u8 {
            self.lock().read(ack)
        }

        fn stop(&mut self) {
            self.lock().stop()
        }
    }

    async fn driver(device: &Shared) -> Driver<Controller<Shared>> {
        Driver::new(Controller::new(ADDRESS, device.clone()), ADDRESS)
            .await
            .unwrap()
    }

    #[tokio::test]
    async fn configures_the_device() {
        let device = Shared::new(Emc230x::new(Variant::Emc2302, ADDRESS));
        let dev = driver(&device).await;
        assert_eq!(dev.count(), 2);
        let m = device.lock();
        assert_eq!(m.register(PWM_OUTPUT), 0x03);
        assert_eq!(m.register(fan_reg(0, CONFIG1)), 0x0B);
        assert_eq!(m.register(fan_reg(1, CONFIG1)), 0x0B);
    }

    #[tokio::test]
    async fn sets_the_duty_cycle_and_reads_the_speed() {
        let device = Shared::new(spinning());
        let mut dev = driver(&device).await;
        dev.set_duty_cycle(FanSelect(1), 75).await.unwrap();
        device.lock().advance(500 * MS);
        assert_eq!(device.lock().fan_drive(0), 191);
        assert_eq!(dev.duty_cycle(FanSelect(1)).await.unwrap(), 75);
        assert_eq!(dev.mode(FanSelect(1)).await.unwrap(), FanControl::DutyCycle(75));
        let rpm = dev.rpm(FanSelect(2)).await.unwrap();
        assert!(rpm.abs_diff(3000) <= 2, "{rpm} RPM");
        assert!(dev.fan_detected(FanSelect(1)).await.unwrap());
    }

    #[tokio::test]
    async fn detects_a_stalled_fan() {
        let device = Shared::new(spinning());
        let mut dev = driver(&device).await;
        dev.set_duty_cycle(FanSelect(2), 50).await.unwrap();
        device.lock().set_fan_rpm(1, 0.0);
        device.lock().advance(500 * MS);
        assert!(!dev.fan_detected(FanSelect(2)).await.unwrap());
        assert!(dev.fan_detected(FanSelect(1)).await.unwrap());
    }

    #[tokio::test]
    async fn keeps_a_fan_at_its_speed() {
        let device = Shared::new(Emc230x::new(Variant::Emc2302, ADDRESS));
        let mut dev = driver(&device).await;
        dev.set_mode(FanSelect(1), FanControl::Rpm(3000))
            .await
            .unwrap();
        run_fan(&mut device.lock(), 0, 6000.0, 30_000);
        let rpm = dev.rpm(FanSelect(1)).await.unwrap();
        assert!(rpm.abs_diff(3000) <= 30, "{rpm} RPM");
        let FanControl::Rpm(target) = dev.mode(FanSelect(1)).await.unwrap() else {
            panic!("not in RPM mode");
        };
        assert!(target.abs_diff(3000) <= 2, "{target} RPM");
    }
}
