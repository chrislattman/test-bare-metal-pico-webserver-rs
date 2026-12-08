//! Over-the-air firmware update with A/B partitions and automatic rollback, using the RP2350
//! bootrom. The Rust counterpart of ota.c in ../test-bare-metal-pico-webserver.
//!
//! - Slots are the bootrom's A/B partitions from the partition table (pt.json).
//! - An uploaded ELF file is streamed into the other partition. Only the PT_LOAD segments that
//!   land in flash are written. The file name and extension don't matter.
//! - The image is marked "try before you buy" (TBYB, see `IMAGE_DEF` in main.rs). After a
//!   "flash update" reboot it runs once on trial, and `confirm()` buys it. If the watchdog
//!   resets the chip first, the bootrom boots the previous image instead.

use embassy_rp::flash::{Blocking, ERASE_SIZE, Flash};
use embassy_rp::peripherals::FLASH;
use embassy_rp::rom_data;
use embassy_rp::watchdog::Watchdog;
use embassy_time::{Duration, Instant, Timer};

/// The Pico 2 W's flash size
pub const FLASH_SIZE: usize = 4 * 1024 * 1024;
pub type FlashDev = Flash<'static, FLASH, Blocking, FLASH_SIZE>;

/// How long a trial boot gets to call `confirm()` before it is rolled back
pub const TRIAL_DEADLINE: Duration = Duration::from_secs(120);
/// Watchdog period while on trial; `boot_guard` feeds it every second until the deadline
const WATCHDOG_PERIOD: Duration = Duration::from_secs(8);

const SECTOR: u32 = ERASE_SIZE as u32;
const XIP_BASE: u32 = 0x1000_0000;
/// Untranslated, uncached view of flash, for checking writes to the other partition
const XIP_NOTRANSLATE_BASE: u32 = 0x1c00_0000;

// Bootrom constants (pico-sdk boot/bootrom_constants.h, boot/picobin.h)
const BOOTROM_OK: i32 = 0;
const SYS_INFO_BOOT_INFO: u32 = 0x0040;
const PT_INFO_PARTITION_LOCATION_AND_FLAGS: u32 = 0x0010;
const PT_INFO_SINGLE_PARTITION: u32 = 0x8000;
const BOOT_TYPE_FLASH_UPDATE: u8 = 4;
const BOOT_TYPE_CHAINED_FLAG: u8 = 0x80;
const BOOT_TBYB_AND_UPDATE_FLAG_BUY_PENDING: u8 = 0x1;
const REBOOT2_FLAG_REBOOT_TYPE_FLASH_UPDATE: u32 = 0x4;
const PICOBIN_BLOCK_MARKER_START: u32 = 0xffff_ded3;

/// The partition table this firmware expects (see pt.json)
const PARTITION_A: i32 = 0;

/// Watchdog scratch registers 0 and 1 record which partition the last upload went to, so the
/// next boot can tell whether that update stuck. They survive a watchdog reset, not a power cycle.
const MARKER_REG: usize = 0;
const MARKER_PART_REG: usize = 1;
const MARKER_MAGIC: u32 = 0x07a0_b007;

/// Work area for bootrom calls (explicit_buy needs 4 KiB)
static mut WORKAREA: [u8; 4096] = [0; 4096];

fn workarea() -> (*mut u8, usize) {
    (&raw mut WORKAREA as *mut u8, 4096)
}

/// rom_pick_ab_partition with all four arguments. embassy-rp's `pick_ab_parition` leaves out
/// `flash_update_boot_window_base`, which is needed to check a freshly written image.
fn pick_ab_partition(partition_a: i32, flash_update_base: u32) -> i32 {
    type PickAb = unsafe extern "C" fn(*mut u8, u32, u32, u32) -> i32;
    // 0x0004: RT_FLAG_FUNC_ARM_SEC
    let f: PickAb = unsafe { core::mem::transmute(rom_data::rom_table_lookup(*b"AB", 0x0004)) };
    let (w, n) = workarea();
    unsafe { f(w, n as u32, partition_a as u32, flash_update_base) }
}

/// Boot info from get_sys_info: (boot_type, partition, tbyb_and_update_info)
fn boot_info() -> Option<(u8, i8, u8)> {
    let mut buf = [0u32; 5];
    let n = unsafe { rom_data::get_sys_info(buf.as_mut_ptr(), buf.len(), SYS_INFO_BOOT_INFO) };
    if n != 5 || buf[0] != SYS_INFO_BOOT_INFO {
        return None;
    }
    let b = buf[1].to_le_bytes();
    Some((b[1], b[2] as i8, b[3]))
}

/// Flash offset and size of a partition
fn partition_location(partition: i32) -> Option<(u32, u32)> {
    let mut buf = [0u32; 3];
    let flags = PT_INFO_PARTITION_LOCATION_AND_FLAGS | PT_INFO_SINGLE_PARTITION | ((partition as u32) << 24);
    let n = unsafe { rom_data::get_partition_table_info(buf.as_mut_ptr(), buf.len(), flags) };
    if n != 3 || buf[0] != (PT_INFO_PARTITION_LOCATION_AND_FLAGS | PT_INFO_SINGLE_PARTITION) {
        return None;
    }
    let first = buf[1] & 0x1fff;
    let last = (buf[1] >> 13) & 0x1fff;
    Some((first * SECTOR, (last + 1 - first) * SECTOR))
}

fn scratch_reg(n: usize) -> embassy_rp::pac::common::Reg<u32, embassy_rp::pac::common::RW> {
    let w = embassy_rp::pac::WATCHDOG;
    if n == MARKER_REG { w.scratch0() } else { w.scratch1() }
}

fn scratch(n: usize) -> u32 {
    scratch_reg(n).read()
}

fn set_scratch(n: usize, v: u32) {
    scratch_reg(n).write_value(v);
}

/// Set by `confirm()`; tells `boot_guard` to stop the watchdog
static CONFIRMED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

pub struct Ota {
    flash: FlashDev,
    running: i32,
    target: i32,
    target_offset: u32,
    target_size: u32,
    boot_type: u8,
    trial: bool,
    confirmed: bool,
    buy_failed: bool,
    last_update: &'static str,
    setup_error: Option<&'static str>,
    up: Upload,
}

const HDR_MAX: usize = 1024; // ELF header + program headers must fit
const MAX_SEGS: usize = 16;
const EHDR_SIZE: usize = 52;
const PHDR_SIZE: usize = 32;

#[derive(Clone, Copy, Default)]
struct Seg {
    off: u32, // file offset of the segment's data
    end: u32, // off + p_filesz
    rel: u32, // p_paddr - XIP_BASE: offset within the partition
}

struct Upload {
    active: bool,
    max_len: u32,  // upper bound on the file size (from Content-Length)
    received: u32, // bytes of the file consumed so far
    hdr: [u8; HDR_MAX],
    hdr_len: usize,
    hdr_need: usize,
    hdr_done: bool,
    segs: [Seg; MAX_SEGS],
    nsegs: usize,
    data_end: u32,       // end of the last segment's data in the file
    cur_sector: i32,     // partition-relative sector held in sector_buf, or -1
    next_sector: u32,    // first sector (>= 1) not yet erased or written
    sector0: [u8; SECTOR as usize],
    sector_buf: [u8; SECTOR as usize],
}

fn rd16(b: &[u8], o: usize) -> u32 {
    u16::from_le_bytes([b[o], b[o + 1]]) as u32
}

fn rd32(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}

/// Result of the upload steps: Err holds a message for the web page
type Res = Result<(), &'static str>;

fn slot_name(partition: i32) -> &'static str {
    if partition == PARTITION_A {
        "A"
    } else if partition >= 0 && partition == unsafe { rom_data::get_b_partition(PARTITION_A as u32) } {
        "B"
    } else {
        "none"
    }
}

impl Ota {
    /// Reads the boot state. Call once at startup, before anything that could hang.
    pub fn new(flash: FlashDev) -> Self {
        let mut ota = Ota {
            flash,
            running: -1,
            target: -1,
            target_offset: 0,
            target_size: 0,
            boot_type: 0,
            trial: false,
            confirmed: false,
            buy_failed: false,
            last_update: "none",
            setup_error: Some("not initialised"),
            up: Upload {
                active: false,
                max_len: 0,
                received: 0,
                hdr: [0; HDR_MAX],
                hdr_len: 0,
                hdr_need: 0,
                hdr_done: false,
                segs: [Seg::default(); MAX_SEGS],
                nsegs: 0,
                data_end: 0,
                cur_sector: -1,
                next_sector: 1,
                sector0: [0xff; SECTOR as usize],
                sector_buf: [0xff; SECTOR as usize],
            },
        };
        ota.init();
        ota
    }

    fn init(&mut self) {
        if let Some((boot_type, partition, tbyb)) = boot_info() {
            self.running = partition as i32;
            self.boot_type = boot_type & !BOOT_TYPE_CHAINED_FLAG;
            self.trial = tbyb & BOOT_TBYB_AND_UPDATE_FLAG_BUY_PENDING != 0;
        }

        if scratch(MARKER_REG) == MARKER_MAGIC {
            if scratch(MARKER_PART_REG) as i32 != self.running {
                self.last_update = "rolled back";
                set_scratch(MARKER_REG, 0);
            } else if !self.trial {
                self.last_update = "applied";
                set_scratch(MARKER_REG, 0);
            }
            // else: on trial; confirm() records the result
        }

        // After a watchdog or RAM boot the bootrom may not have the partition table loaded;
        // this is a no-op if it already does
        let (w, n) = workarea();
        if unsafe { rom_data::load_partition_table(w, n, false) } != BOOTROM_OK || self.running < 0 {
            self.setup_error = Some("no partition table: load pt.json first (see README)");
            return;
        }
        let b = unsafe { rom_data::get_b_partition(PARTITION_A as u32) };
        if b < 0 {
            self.setup_error = Some("the partition table has no A/B pair (see pt.json)");
            return;
        }
        self.target = if self.running == PARTITION_A {
            b
        } else if self.running == b {
            PARTITION_A
        } else {
            self.setup_error = Some("not running from partition A or B");
            return;
        };
        match partition_location(self.target) {
            Some((offset, size)) => {
                self.target_offset = offset;
                self.target_size = size;
                self.setup_error = None;
            }
            None => {
                self.setup_error = Some("could not read the partition table");
                self.target = -1;
            }
        }
    }

    pub fn trial(&self) -> bool {
        self.trial
    }
    pub fn running_slot(&self) -> &'static str {
        slot_name(self.running)
    }
    pub fn target_slot(&self) -> &'static str {
        slot_name(self.target)
    }
    pub fn state(&self) -> &'static str {
        if self.confirmed { "confirmed" } else { "trial" }
    }
    pub fn last_update(&self) -> &'static str {
        self.last_update
    }
    /// None when uploads are possible, otherwise the reason they aren't
    pub fn unavailable_reason(&self) -> Option<&'static str> {
        if self.setup_error.is_some() {
            self.setup_error
        } else if self.buy_failed {
            Some("confirming this image failed; it will be rolled back")
        } else if !self.confirmed {
            Some("waiting for this image to be confirmed")
        } else {
            None
        }
    }

    /// Call once the firmware is known to work (network up, server listening). On a trial boot
    /// this buys the image and stops the rollback watchdog.
    pub fn confirm(&mut self) {
        if self.confirmed {
            return;
        }
        if self.trial {
            let (w, n) = workarea();
            if unsafe { rom_data::explicit_buy(w, n as u32) } != BOOTROM_OK {
                // Not confirmed: leave the guard running so the watchdog rolls back
                self.buy_failed = true;
                return;
            }
            CONFIRMED.store(true, core::sync::atomic::Ordering::Release);
        }
        self.after_confirm();
        self.confirmed = true;
    }

    /// After a flash update boot, make sure a normal boot picks this image too. With equal (or no)
    /// versions the bootrom could otherwise prefer the image in the other partition.
    fn after_confirm(&mut self) {
        if self.boot_type == BOOT_TYPE_FLASH_UPDATE && self.target >= 0 {
            let rc = pick_ab_partition(PARTITION_A, 0);
            if rc >= 0 && rc != self.running {
                // Invalidate the other image by erasing its first sector
                let _ = Self::flash_sector(&mut self.flash, self.target_offset, None);
            }
        }
        if scratch(MARKER_REG) == MARKER_MAGIC {
            set_scratch(MARKER_REG, 0);
            self.last_update = "applied";
        }
    }

    /// Erases, and optionally programs and verifies, one 4 KiB sector at a flash offset
    fn flash_sector(flash: &mut FlashDev, offset: u32, data: Option<&[u8; SECTOR as usize]>) -> bool {
        if flash.blocking_erase(offset, offset + SECTOR).is_err() {
            return false;
        }
        let Some(data) = data else { return true };
        if flash.blocking_write(offset, data).is_err() {
            return false;
        }
        let written = unsafe {
            core::slice::from_raw_parts((XIP_NOTRANSLATE_BASE + offset) as *const u8, SECTOR as usize)
        };
        written == data
    }

    /// Starts an upload of at most `max_len` bytes (the request's Content-Length bounds it)
    pub fn upload_begin(&mut self, max_len: u32) -> Res {
        if self.up.active {
            return Err("another upload is in progress");
        }
        if let Some(reason) = self.unavailable_reason() {
            return Err(reason);
        }
        if (max_len as usize) < EHDR_SIZE {
            return Err("the file is too small to be an ELF file");
        }
        // Invalidate the old image in the target partition before writing anything, so an
        // interrupted upload can never leave a bootable mix
        if !Self::flash_sector(&mut self.flash, self.target_offset, None) {
            return Err("erasing the target partition failed");
        }
        let up = &mut self.up;
        up.active = true;
        up.max_len = max_len;
        up.received = 0;
        up.hdr_len = 0;
        up.hdr_need = EHDR_SIZE;
        up.hdr_done = false;
        up.nsegs = 0;
        up.data_end = 0;
        up.cur_sector = -1;
        up.next_sector = 1;
        up.sector0.fill(0xff);
        Ok(())
    }

    /// Abandons the upload. The target's first sector was erased by `upload_begin()` and is
    /// only written once the whole image is checked, so the partition is not bootable.
    pub fn upload_abort(&mut self) {
        self.up.active = false;
    }

    fn flush_sector(&mut self) -> Res {
        let up = &mut self.up;
        if up.cur_sector < 0 {
            return Ok(());
        }
        // Erase any whole sectors skipped between segments
        while up.next_sector < up.cur_sector as u32 {
            if !Self::flash_sector(&mut self.flash, self.target_offset + up.next_sector * SECTOR, None) {
                return Err("flash erase failed");
            }
            up.next_sector += 1;
        }
        let off = self.target_offset + up.cur_sector as u32 * SECTOR;
        if !Self::flash_sector(&mut self.flash, off, Some(&up.sector_buf)) {
            return Err("flash write or verify failed");
        }
        up.next_sector = up.cur_sector as u32 + 1;
        up.cur_sector = -1;
        Ok(())
    }

    /// Copies image bytes destined for partition offset `rel`. Sector 0 is held back in
    /// `sector0`; other sectors must arrive in increasing order.
    fn image_write(&mut self, mut rel: u32, mut src: &[u8]) -> Res {
        while !src.is_empty() {
            let sector = rel / SECTOR;
            let in_sector = (rel % SECTOR) as usize;
            let chunk = src.len().min(SECTOR as usize - in_sector);
            if sector == 0 {
                self.up.sector0[in_sector..in_sector + chunk].copy_from_slice(&src[..chunk]);
            } else {
                if sector as i32 != self.up.cur_sector {
                    if sector < self.up.next_sector || (sector as i32) < self.up.cur_sector {
                        return Err("the ELF's flash segments are not in address order");
                    }
                    self.flush_sector()?;
                    self.up.cur_sector = sector as i32;
                    self.up.sector_buf.fill(0xff);
                }
                self.up.sector_buf[in_sector..in_sector + chunk].copy_from_slice(&src[..chunk]);
            }
            rel += chunk as u32;
            src = &src[chunk..];
        }
        Ok(())
    }

    /// Routes a run of file bytes at file offset `off` to the segments it overlaps
    fn segments_write(&mut self, off: u32, data: &[u8]) -> Res {
        for i in 0..self.up.nsegs {
            let seg = self.up.segs[i];
            let lo = off.max(seg.off);
            let hi = (off + data.len() as u32).min(seg.end);
            if lo < hi {
                let part = &data[(lo - off) as usize..(hi - off) as usize];
                self.image_write(seg.rel + (lo - seg.off), part)?;
            }
        }
        Ok(())
    }

    fn parse_ehdr(&mut self) -> Res {
        let h = &self.up.hdr;
        if h[..4] != *b"\x7fELF" {
            return Err("not an ELF file");
        }
        if h[4] != 1 || h[5] != 1 {
            return Err("not a 32-bit little-endian ELF file");
        }
        let (e_type, machine) = (rd16(h, 16), rd16(h, 18));
        // ET_EXEC; EM_ARM (40) or EM_RISCV (243)
        if e_type != 2 || (machine != 40 && machine != 243) {
            return Err("not an Arm or RISC-V executable");
        }
        let (phoff, phentsize, phnum) = (rd32(h, 28) as usize, rd16(h, 42) as usize, rd16(h, 44) as usize);
        if phentsize != PHDR_SIZE || phnum == 0 || phoff < EHDR_SIZE || phoff + phnum * PHDR_SIZE > HDR_MAX {
            return Err("unsupported ELF program header layout");
        }
        self.up.hdr_need = phoff + phnum * PHDR_SIZE;
        Ok(())
    }

    fn parse_phdrs(&mut self) -> Res {
        let up = &mut self.up;
        let (phoff, phnum) = (rd32(&up.hdr, 28) as usize, rd16(&up.hdr, 44) as usize);
        for i in 0..phnum {
            let p = phoff + i * PHDR_SIZE;
            let (p_type, offset, paddr, filesz) =
                (rd32(&up.hdr, p), rd32(&up.hdr, p + 4), rd32(&up.hdr, p + 12), rd32(&up.hdr, p + 16));
            // PT_LOAD with file data
            if p_type != 1 || filesz == 0 {
                continue;
            }
            if !(XIP_BASE..XIP_BASE + 0x0100_0000).contains(&paddr) {
                return Err("the image loads data outside flash (RAM-only images aren't supported)");
            }
            if paddr - XIP_BASE + filesz > self.target_size {
                return Err("the image is larger than the partition");
            }
            match offset.checked_add(filesz) {
                Some(end) if end <= up.max_len => {}
                _ => return Err("the ELF file is truncated"),
            }
            if up.nsegs == MAX_SEGS {
                return Err("too many ELF segments");
            }
            // Insert, keeping segs sorted by file offset
            let mut j = up.nsegs;
            up.nsegs += 1;
            while j > 0 && up.segs[j - 1].off > offset {
                up.segs[j] = up.segs[j - 1];
                j -= 1;
            }
            up.segs[j] = Seg { off: offset, end: offset + filesz, rel: paddr - XIP_BASE };
        }
        if up.nsegs == 0 {
            return Err("the ELF file has no flash contents");
        }
        for i in 1..up.nsegs {
            if up.segs[i].off < up.segs[i - 1].end {
                return Err("overlapping ELF segments");
            }
        }
        up.data_end = up.segs[up.nsegs - 1].end;
        Ok(())
    }

    /// Feeds the next bytes of the file
    pub fn upload_write(&mut self, mut data: &[u8]) -> Res {
        if !self.up.active {
            return Err("no upload in progress");
        }
        if data.len() as u32 > self.up.max_len - self.up.received {
            return Err("more data than Content-Length");
        }

        // Collect the ELF header and program headers first
        while !self.up.hdr_done && !data.is_empty() {
            let up = &mut self.up;
            let take = data.len().min(up.hdr_need - up.hdr_len);
            up.hdr[up.hdr_len..up.hdr_len + take].copy_from_slice(&data[..take]);
            up.hdr_len += take;
            up.received += take as u32;
            data = &data[take..];
            if up.hdr_len < up.hdr_need {
                break;
            }
            if up.hdr_need == EHDR_SIZE {
                self.parse_ehdr()?;
                if self.up.hdr_len < self.up.hdr_need {
                    continue;
                }
            }
            self.parse_phdrs()?;
            self.up.hdr_done = true;
            // The buffered header bytes may belong to a segment too
            let hdr = self.up.hdr;
            let hdr_len = self.up.hdr_len;
            self.segments_write(0, &hdr[..hdr_len])?;
        }

        if self.up.hdr_done && !data.is_empty() {
            self.segments_write(self.up.received, data)?;
            self.up.received += data.len() as u32;
        }
        Ok(())
    }

    /// Checks the image, writes its first sector, and marks it to be tried on the next boot
    pub fn upload_finish(&mut self) -> Res {
        if !self.up.active {
            return Err("no upload in progress");
        }
        self.up.active = false;
        // The caller knows whether the whole file arrived; here, check that everything
        // destined for flash did
        if !self.up.hdr_done || self.up.received < self.up.data_end {
            return Err("the upload was incomplete");
        }
        self.flush_sector()?;

        // The bootrom requires the image's first block (IMAGE_DEF) in the first 4 KiB
        if !self.up.sector0.chunks_exact(4).any(|w| rd32(w, 0) == PICOBIN_BLOCK_MARKER_START) {
            return Err("no RP2350 image block in the first 4 KB (not an RP2350 binary?)");
        }
        if !Self::flash_sector(&mut self.flash, self.target_offset, Some(&self.up.sector0)) {
            return Err("flash write or verify failed");
        }

        // Ask the bootrom which partition a flash update boot of the new image would pick. If it
        // would fall back to the running image, the new one is invalid.
        let rc = pick_ab_partition(PARTITION_A, XIP_BASE + self.target_offset);
        if rc != self.target {
            let _ = Self::flash_sector(&mut self.flash, self.target_offset, None);
            return Err(if rc < 0 {
                "the bootrom could not check the new image"
            } else {
                "the bootrom rejected the image (not a valid RP2350 executable?)"
            });
        }

        set_scratch(MARKER_PART_REG, self.target as u32);
        set_scratch(MARKER_REG, MARKER_MAGIC);
        Ok(())
    }

    /// Reboots into the new image after `delay_ms`. This is the same "flash update" reboot that
    /// `picotool load -x` uses: the partition at this address is preferred for one boot, which
    /// lets a TBYB image run on trial.
    pub fn reboot_into_update(&self, delay_ms: u32) {
        rom_data::reboot(REBOOT2_FLAG_REBOOT_TYPE_FLASH_UPDATE, delay_ms, XIP_BASE + self.target_offset, 0);
    }
}

/// Feeds the watchdog on a trial boot until the image is confirmed or the trial deadline passes.
/// After the deadline the watchdog resets the chip, and the previous image boots again.
#[embassy_executor::task]
pub async fn boot_guard(mut watchdog: Watchdog) {
    let start = Instant::now();
    watchdog.start(WATCHDOG_PERIOD);
    while !CONFIRMED.load(core::sync::atomic::Ordering::Acquire) {
        if start.elapsed() < TRIAL_DEADLINE {
            watchdog.feed(WATCHDOG_PERIOD);
        }
        Timer::after(Duration::from_secs(1)).await;
    }
    watchdog.stop();
}
