//! Which steps of reset, shutdown and recovery still run on a wedged GPU.
use super::*;
use crate::{amd_bus::GmcState, asic_sdma::CopyRing, discovery::Discovery};
use std::{cell::Cell, collections::BTreeMap, time::Duration};

#[derive(Default)]
struct Mock {
    registers: BTreeMap<u64, u32>,
    config: BTreeMap<u16, u8>,
    clock: Cell<u64>,
    /// HQD active and dequeue, then SMU and debug request/response registers.
    hqd: [u64; 2],
    smu: [u64; 2],
    debug: [u64; 2],
    wedged: bool,
    smu_dead: bool,
    reset_sent: bool,
    /// Config reads fail for this long after the reset message.
    absent_ms: u64,
    returns_at: u64,
}
impl Bus for Mock {
    fn mmio_words(&self) -> u64 {
        u64::MAX
    }
    fn vram_bar_size(&self) -> u64 {
        256 << 20
    }
    fn read_register(&mut self, index: u64) -> Result<u32, Error> {
        Ok(*self.registers.get(&index).unwrap_or(&0))
    }
    fn write_register(&mut self, index: u64, value: u32) -> Result<(), Error> {
        self.registers.insert(index, value);
        if index == self.hqd[1] && !self.wedged {
            self.registers.insert(self.hqd[0], 0);
        }
        if index == self.smu[0] && !self.smu_dead {
            self.registers.insert(self.smu[1], 1);
        }
        if index == self.debug[0] && value == 2 {
            self.reset_sent = true;
            self.returns_at = self.clock.get() + self.absent_ms;
            self.registers.insert(self.debug[1], 1);
        }
        Ok(())
    }
    fn read_vram(&mut self, _: u64, size: usize) -> Result<Vec<u8>, Error> {
        Ok(vec![0; size])
    }
    fn write_vram(&mut self, _: u64, _: &[u8]) -> Result<(), Error> {
        Ok(())
    }
    fn read_vram_scalar(&mut self, _: u64, _: u8) -> Result<u64, Error> {
        Ok(0)
    }
    fn write_vram_scalar(&mut self, _: u64, _: u8, _: u64) -> Result<(), Error> {
        Ok(())
    }
    fn write_doorbell(&mut self, _: u64, _: u64) -> Result<(), Error> {
        Ok(())
    }
    fn read_config(&mut self, offset: u16, size: u8) -> Result<u32, Error> {
        if self.clock.get() < self.returns_at {
            return Err(Error::Protocol(
                "TLP completion status: Unsupported Request: 0x4000000".into(),
            ));
        }
        Ok((0..u16::from(size)).fold(0, |value, i| {
            value | u32::from(*self.config.get(&(offset + i)).unwrap_or(&0xff)) << (8 * i)
        }))
    }
    fn write_config(&mut self, offset: u16, size: u8, value: u32) -> Result<(), Error> {
        for (i, byte) in (0u16..).zip(&value.to_le_bytes()[..usize::from(size)]) {
            self.config.insert(offset + i, *byte);
        }
        Ok(())
    }
    fn alloc_sram(&mut self, _: usize) -> Result<(u64, u64), Error> {
        Ok((0, 0))
    }
    fn write_sram(&mut self, _: u64, _: &[u8]) -> Result<(), Error> {
        Ok(())
    }
    fn read_sram(&mut self, _: u64, size: usize) -> Result<Vec<u8>, Error> {
        Ok(vec![0; size])
    }
    fn now(&self) -> Duration {
        self.clock.set(self.clock.get() + 1);
        Duration::from_millis(self.clock.get())
    }
    fn sleep(&mut self, duration: Duration) {
        self.clock
            .set(self.clock.get() + duration.as_millis() as u64);
    }
}

fn config(link_control: u8) -> BTreeMap<u16, u8> {
    // Vendor 0x1002, then capabilities 0x48 (vendor specific) and 0x64 (PCIe).
    BTreeMap::from([
        (0, 0x02),
        (1, 0x10),
        (0x34, 0x48),
        (0x48, 9),
        (0x49, 0x64),
        (0x64, 0x10),
        (0x65, 0),
        (0x74, link_control),
        (0x75, 0x01),
    ])
}

fn asic(wedged: bool, smu_dead: bool) -> Asic<Mock> {
    let catalog = Arc::new(Catalog::bundled().unwrap());
    let versions = BTreeMap::from([
        (1, [12, 0, 0]),
        (2, [7, 0, 0]),
        (3, [7, 0, 0]),
        (12, [4, 1, 0]),
        (14, [6, 3, 1]),
        (15, [14, 0, 2]),
        (16, [14, 0, 2]),
        (23, [7, 0, 0]),
    ]);
    let bases = versions
        .keys()
        .map(|&block| {
            let segments = (0..10).map(|s| u64::from(block) << 32 | s << 24);
            (block, BTreeMap::from([(0, segments.collect())]))
        })
        .collect();
    let discovery = Discovery {
        versions,
        bases,
        gc_version: [1, 0],
        gc_info: BTreeMap::new(),
    };
    let registers = discovery.registers(&catalog).unwrap();
    let mut hw = Hardware {
        bus: Mock::default(),
        catalog,
        discovery,
        registers,
        vram_size: 8 << 30,
        large_bar: false,
        gmc: Some(GmcState {
            physical_base: 0,
            framebuffer_base: 0,
            framebuffer_end: 0,
            memory_base: 0,
            virtual_base: 0,
            virtual_end: 0,
            scratch: 0,
            dummy: 0,
            mm_ready: false,
            gc_ready: false,
            vmhubs: 1,
            xccs: 1,
            xgmi_segment_size: 0,
        }),
    };
    let at = |name: &str| hw.reg(name).unwrap().address(0).unwrap();
    let bus = Mock {
        hqd: [at("regCP_HQD_ACTIVE"), at("regCP_HQD_DEQUEUE_REQUEST")],
        smu: [at("mmMP1_SMN_C2PMSG_66"), at("mmMP1_SMN_C2PMSG_90")],
        debug: [at("mmMP1_SMN_C2PMSG_75"), at("mmMP1_SMN_C2PMSG_54")],
        registers: BTreeMap::from([(at("regCP_HQD_ACTIVE"), 1)]),
        config: config(0x43),
        wedged,
        smu_dead,
        ..Default::default()
    };
    hw.bus = bus;
    let policy = PtePolicy {
        gfx_major: 12,
        uncached_type: 3,
        address_mask: (1 << 44) - 1,
        physical_base: 0,
    };
    let memory = Memory::new(
        &mut hw,
        7 << 30,
        32 << 20,
        true,
        policy,
        Arc::new(Mutex::new(Tlsf::new(1 << 44, 0x200000000000).unwrap())),
        false,
    )
    .unwrap();
    let mut result = Asic {
        hw,
        memory,
        firmware: Firmware {
            sos: BTreeMap::new(),
            descriptors: vec![],
            smu: None,
            ucode_start: ["PFP", "ME", "MEC"]
                .map(|name| (name.to_owned(), 0x1000))
                .into(),
        },
        partial_boot: false,
        error_state: false,
        ih: None,
        psp: None,
        gfx: None,
        sdma: None,
        smu: None,
        booted: false,
    };
    result.init_ih_software().unwrap();
    result.init_psp_software().unwrap();
    result.init_smu_software().unwrap();
    result.init_gfx_software().unwrap();
    result.init_sdma_software().unwrap();
    let clocks = ["PPCLK_UCLK", "PPCLK_FCLK", "PPCLK_SOCCLK", "PPCLK_GFXCLK"]
        .map(|name| (result.smu_constant(name).unwrap(), vec![500, 2000]));
    result.smu.as_mut().unwrap().clocks = clocks.into_iter().collect();
    result
}

#[test]
fn a_wedged_gpu_is_still_reset() {
    for (wedged, smu_dead) in [(false, false), (true, false), (false, true), (true, true)] {
        let mut asic = asic(wedged, smu_dead);
        asic.reset_live_gpu().unwrap();
        assert!(asic.hw.bus.reset_sent, "{wedged} {smu_dead}");
    }
}

#[test]
fn reset_waits_for_the_gpu_to_answer_again() {
    let mut late = asic(false, false);
    late.hw.bus.absent_ms = 1500;
    late.reset_live_gpu().unwrap();
    assert!(late.hw.bus.clock.get() >= late.hw.bus.returns_at);

    // Returning after the 2 s wait budget must time out instead of succeeding late.
    let mut boundary = asic(false, false);
    boundary.hw.bus.absent_ms = 2500;
    let error = boundary.reset_live_gpu().unwrap_err().to_string();
    assert!(
        crate::model_delivery::failure::gpu_reset_timeout(&error, "load"),
        "{error}"
    );

    let mut gone = asic(false, false);
    gone.hw.bus.absent_ms = 60_000;
    let error = gone.reset_live_gpu().unwrap_err().to_string();
    assert!(
        crate::model_delivery::failure::gpu_reset_timeout(&error, "load"),
        "{error}"
    );
}

#[test]
fn a_failed_partial_boot_marks_the_gpu_dirty_for_the_next_worker() {
    let mut asic = asic(false, true);
    asic.hw
        .write("regSCRATCH_REG7", 0, Asic::<Mock>::VERSION, &[])
        .unwrap();
    asic.hw.write("regSCRATCH_REG6", 0, 0, &[]).unwrap();
    let error = asic.start(BootOptions::default()).unwrap_err().to_string();
    assert!(asic.partial_boot);
    assert!(!asic.booted);
    assert_eq!(asic.hw.read("regSCRATCH_REG6", 0).unwrap(), 1);
    assert!(
        crate::model_delivery::failure::gpu_reset_timeout(&error, "load"),
        "{error}"
    );
}

#[test]
fn an_unclean_shutdown_requests_a_reset_from_the_next_worker() {
    for (wedged, smu_dead, expected) in [(false, false, 0), (true, false, 1), (false, true, 1)] {
        let mut asic = asic(wedged, smu_dead);
        asic.booted = true;
        asic.finish().unwrap();
        assert!(!asic.booted);
        assert_eq!(asic.hw.read("regSCRATCH_REG6", 0).unwrap(), expected);
    }
}

#[test]
fn recovery_restarts_the_copy_engine_and_accepts_its_ring_again() {
    for wedged in [false, true] {
        let mut asic = asic(wedged, false);
        let ring = CopyRing {
            address: 0x1000,
            size: 0x1000,
            read_pointer: 0x2000,
            write_pointer: 0x2008,
            index: 0,
        };
        asic.setup_copy_ring(ring).unwrap();
        assert!(asic.recover(true).unwrap());
        assert!(asic.sdma.as_ref().unwrap().rings.is_empty());
        let enabled = |asic: &mut Asic<Mock>| {
            asic.hw
                .field("regSDMA0_QUEUE0_RB_CNTL", 0, "rb_enable")
                .unwrap()
        };
        assert_eq!(enabled(&mut asic), 0);
        assert_eq!(asic.hw.field("regSDMA0_MCU_CNTL", 0, "halt").unwrap(), 0);
        asic.setup_copy_ring(ring).unwrap();
        assert_eq!(enabled(&mut asic), 1);
        assert_eq!(asic.sdma.as_ref().unwrap().rings.len(), 1);
    }
}

#[test]
fn link_l1_is_cleared_without_touching_other_bits_or_looping() {
    let mut bus = Mock {
        config: config(0x43),
        ..Default::default()
    };
    disable_link_l1(&mut bus).unwrap();
    assert_eq!(bus.config, config(0x40));

    // A dead link reads 0xff everywhere; a broken list may point at itself.
    for start in [
        BTreeMap::new(),
        BTreeMap::from([(0x34, 0x48), (0x48, 9), (0x49, 0x48)]),
        BTreeMap::from([(0x34, 0)]),
    ] {
        let mut bus = Mock {
            config: start.clone(),
            ..Default::default()
        };
        disable_link_l1(&mut bus).unwrap();
        assert_eq!(bus.config, start);
    }
}
