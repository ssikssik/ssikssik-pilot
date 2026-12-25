use crate::{
    allocator::Tlsf,
    amd_bus::{Bus, Hardware},
    amd_metadata::Catalog,
    firmware::{Firmware, FirmwareSource},
    memory::Memory,
    page_table::PtePolicy,
    Error,
};
use std::{
    collections::BTreeMap,
    sync::{Arc, Mutex, OnceLock},
};
#[derive(Clone, Copy, Default)]
pub struct BootOptions {
    pub reset: bool,
    pub power_limit: Option<f64>,
    pub disable_gmmu: bool,
}
pub(crate) struct IhState {
    pub rings: [(u64, u64); 2],
    pub size: u64,
}
pub(crate) struct PspState {
    pub prefix: String,
    pub message_region: u64,
    pub message_address: u64,
    pub message_size: usize,
    pub command: u64,
    pub fence: u64,
    pub ring: u64,
    pub ring_size: u64,
    pub tmr: u64,
    pub tmr_size: u64,
    pub boot_tmr: bool,
    pub autoload_tmr: bool,
}
pub(crate) struct GfxState {
    pub mqds: [u64; 2],
    pub xccs: u8,
}
pub(crate) struct SdmaState {
    pub name: &'static str,
    pub rings: Vec<(String, u8)>,
}
pub(crate) struct SmuState {
    pub module: String,
    pub driver_table: u64,
    pub clocks: BTreeMap<u32, Vec<u32>>,
}
pub struct Asic<B: Bus> {
    pub hw: Hardware<B>,
    pub memory: Memory,
    pub firmware: Firmware,
    pub partial_boot: bool,
    pub error_state: bool,
    pub(crate) ih: Option<IhState>,
    pub(crate) psp: Option<PspState>,
    pub(crate) gfx: Option<GfxState>,
    pub(crate) sdma: Option<SdmaState>,
    pub(crate) smu: Option<SmuState>,
    pub(crate) booted: bool,
}
impl<B: Bus> Asic<B> {
    // Rust-specific layout. Older workers did not save SCRATCH_REG5.
    pub const VERSION: u32 = 0x52530009;
    fn software(
        mut bus: B,
        source: &mut impl FirmwareSource,
        options: BootOptions,
    ) -> Result<Self, Error> {
        disable_link_l1(&mut bus)?;
        let catalog = Arc::new(Catalog::bundled()?);
        let mut hw = Hardware::discover(bus, catalog)?;
        let gfx = hw.gfx()?;
        let usable = hw
            .vram_size
            .checked_sub(hw.discovery.reserved_vram()?)
            .ok_or(Error::Contract("GPU VRAM smaller than reserved region"))?;
        static VIRTUAL: OnceLock<Arc<Mutex<Tlsf>>> = OnceLock::new();
        let virtual_allocator = Arc::clone(VIRTUAL.get_or_init(|| {
            Arc::new(Mutex::new(
                Tlsf::new(1 << 44, 0x200000000000).expect("fixed AMD virtual aperture"),
            ))
        }));
        let reserve = !hw.large_bar;
        let policy = PtePolicy {
            gfx_major: gfx[0],
            uncached_type: hw.soc_constant("MTYPE_UC")? as u8,
            address_mask: (1
                << if gfx[0] == 9 && [4, 5].contains(&gfx[1]) {
                    48
                } else {
                    44
                })
                - 1,
            physical_base: 0,
        };
        let mut memory = Memory::new(
            &mut hw,
            usable,
            32 << 20,
            reserve,
            policy,
            virtual_allocator,
            false,
        )?;
        memory.gmmu = !options.disable_gmmu;
        let firmware = Firmware::load(&hw.catalog, &hw.discovery, source)?;
        let mut result = Self {
            hw,
            memory,
            firmware,
            partial_boot: false,
            error_state: false,
            ih: None,
            psp: None,
            gfx: None,
            sdma: None,
            smu: None,
            booted: false,
        };
        result.init_gmc_software()?;
        result.init_ih_software()?;
        result.init_psp_software()?;
        result.init_smu_software()?;
        result.init_gfx_software()?;
        result.init_sdma_software()?;
        Ok(result)
    }
}

impl<B: Bus> Asic<B> {
    pub fn boot(
        bus: B,
        source: &mut impl FirmwareSource,
        options: BootOptions,
    ) -> Result<Self, Error> {
        let mut result = Self::software(bus, source, options)?;
        result.start(options)?;
        Ok(result)
    }
    pub(crate) fn start(&mut self, options: BootOptions) -> Result<(), Error> {
        self.partial_boot = self.hw.read("regSCRATCH_REG7", 0)? == Self::VERSION && !options.reset;
        if self.partial_boot
            && (self.hw.read("regSCRATCH_REG6", 0)? != 0
                || self.hw.read(&self.fault_register("GC")?, 0)? != 0
                || !self.restore_tmr()?)
        {
            self.partial_boot = false;
        }
        if self.partial_boot {
            // If this start fails, the next worker must reset the GPU.
            self.hw.write("regSCRATCH_REG6", 0, 1, &[])?;
        } else {
            if self.psp_alive()? && self.smu_alive()? {
                let command = self.hw.bus.read_config(4, 2)? & !4;
                self.hw.bus.write_config(4, 2, command)?;
                self.hw.bus.read_config(4, 2)?;
                if self.hw.gmc()?.xgmi_segment_size != 0 {
                    return Err(Error::Contract(
                        "malformed hive state requires coordinated reset",
                    ));
                }
                self.reset_live_gpu()?;
            }
            // Mode-1 reset restores the power-on default, which enables L1.
            disable_link_l1(&mut self.hw.bus)?;
            let command = self.hw.bus.read_config(4, 2)? | 4;
            self.hw.bus.write_config(4, 2, command)?;
            self.hw.bus.read_config(4, 2)?;
            self.init_soc()?;
            let hubs = self.hw.gmc()?.vmhubs;
            self.init_hub("MM", hubs)?;
            self.init_ih()?;
            self.init_psp()?;
            self.init_smu()?;
        }
        self.memory.is_booting = false;
        self.init_gfx()?;
        self.init_sdma()?;
        if let Some(power) = options.power_limit.filter(|v| *v > 0.) {
            self.set_power_limit(power)?;
            self.set_clocks(None)?;
        } else {
            self.set_clocks(Some(-1))?;
        }
        self.soc_clockgating()?;
        self.gfx_clockgating()?;
        self.save_tmr()?;
        self.hw.write("regSCRATCH_REG7", 0, Self::VERSION, &[])?;
        self.hw.write("regSCRATCH_REG6", 0, 1, &[])?;
        self.booted = true;
        Ok(())
    }
    fn reset_live_gpu(&mut self) -> Result<(), Error> {
        // Match AMDev's mode-1 reset sequence. Resetting live engines at high
        // clocks can leave the GPU unresponsive until power is removed.
        // A wedged queue or a silent SMU mailbox is why this reset is needed,
        // so neither timeout may prevent it.
        self.dequeue_compute()?;
        tolerate_timeout(self.set_clocks(Some(0)))?;
        self.halt_compute()?;
        self.halt_sdma()?;
        self.hw.bus.sleep(std::time::Duration::from_millis(100));
        self.smu_reset()
    }
    pub fn finish(&mut self) -> Result<(), Error> {
        if !self.booted {
            return Ok(());
        }
        self.stop_sdma()?;
        let drained = self.dequeue_compute()?;
        let settled = tolerate_timeout(self.set_clocks(Some(0)))?;
        self.handle_interrupts()?;
        // Nonzero makes the next worker reset the GPU instead of reusing it.
        let dirty = self.error_state || !drained || !settled;
        self.hw.write("regSCRATCH_REG6", 0, u32::from(dirty), &[])?;
        self.booted = false;
        Ok(())
    }
    pub fn recover(&mut self, force: bool) -> Result<bool, Error> {
        if !force && !self.error_state {
            return Ok(false);
        }
        self.handle_interrupts()?;
        self.reset_mec()?;
        // The caller sets up both rings again.
        self.stop_sdma()?;
        self.init_sdma()?;
        self.error_state = false;
        Ok(true)
    }
}
/// Reports whether the operation finished in time; other errors still fail.
fn tolerate_timeout(result: Result<(), Error>) -> Result<bool, Error> {
    match result {
        Ok(()) => Ok(true),
        Err(error @ Error::Timeout { .. }) => {
            eprintln!("usbgpu: {error}; continuing");
            Ok(false)
        }
        Err(error) => Err(error),
    }
}
/// PCIe L1 across a retimer can make reads return 0xffffffff. The link enters
/// L1 only when both ends allow it, so clearing the GPU side is enough.
fn disable_link_l1(bus: &mut impl Bus) -> Result<(), Error> {
    const PCI_EXPRESS: u32 = 0x10;
    let mut capability = bus.read_config(0x34, 1)? as u16 & 0xfc;
    // A dead link returns 0xff pointers; at most 48 capabilities fit below 256.
    for _ in 0..48 {
        if capability == 0 {
            return Ok(());
        }
        if bus.read_config(capability, 1)? == PCI_EXPRESS {
            let control = capability + 0x10;
            let value = bus.read_config(control, 2)?;
            bus.write_config(control, 2, value & !3)?;
            bus.read_config(control, 2)?;
            return Ok(());
        }
        capability = bus.read_config(capability + 1, 1)? as u16 & 0xfc;
    }
    Ok(())
}
#[cfg(test)]
#[path = "asic_reset_tests.rs"]
mod reset_tests;
impl<B: Bus> Drop for Asic<B> {
    fn drop(&mut self) {
        if self.booted {
            if let Err(error) = self.finish() {
                eprintln!("usbgpu AMD finalization failed: {error}");
            }
        }
    }
}
