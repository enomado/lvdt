use stm32g4xx_hal::gpio::AF14;
use stm32g4xx_hal::gpio::gpioa::{
    PA11,
    PA12,
};
use stm32g4xx_hal::pac::{
    CRS,
    RCC,
    USB,
};
use stm32g4xx_hal::rcc::{
    Enable,
    Rcc,
};
use stm32g4xx_hal::usb::{
    Peripheral,
    UsbBus,
};
use usb_device::class_prelude::{
    ControlIn,
    ControlOut,
    DescriptorWriter,
    EndpointAddress,
    UsbBusAllocator,
    UsbClass,
};
use usb_device::prelude::{
    StringDescriptors,
    UsbDevice,
    UsbDeviceBuilder,
    UsbDeviceState,
    UsbVidPid,
};
use usbd_serial::{
    CdcAcmClass,
    USB_CLASS_CDC,
};

use super::stream::{
    InPacket,
    PACKET_BYTES,
};

type BoardBus = UsbBus<Peripheral<PA11<AF14>, PA12<AF14>>>;
pub type BusStorage = Option<UsbBusAllocator<BoardBus>>;

pub struct Port {
    device: UsbDevice<'static, BoardBus>,
    class:  Cdc,
}

impl Port {
    pub fn poll(&mut self) -> bool {
        self.device.poll(&mut [&mut self.class]);
        self.device.state() == UsbDeviceState::Configured && self.class.serial.dtr()
    }

    pub fn in_packet(&self) -> InPacket {
        self.class.in_packet
    }

    pub fn send(&mut self, packet: &[u8]) -> bool {
        if self.class.serial.write_packet(packet).is_ok() {
            self.class.in_packet = InPacket::Pending;
            true
        } else {
            false
        }
    }
}

pub fn configure(
    storage: &'static mut BusStorage,
    usb: USB,
    crs: CRS,
    dm: PA11<AF14>,
    dp: PA12<AF14>,
    rcc: &mut Rcc,
) -> Port {
    // HSI48 is enabled by clocks::configure. Use SOF to trim it without
    // touching the PLL or the TIM6 sampling rate (RM0440, CRS chapter).
    // Init is the sole user of the clock selectors.
    let rcc_regs = unsafe { &*RCC::ptr() };
    rcc_regs.ccipr().modify(|_, w| w.clk48sel().hsi48());
    CRS::enable(rcc);
    crs.cfgr().modify(|_, w| w.syncsrc().usb_sof());
    crs.cr().modify(|_, w| w.autotrimen().set_bit().cen().set_bit());

    let bus = storage.insert(UsbBus::new(Peripheral {
        usb,
        pin_dm: dm,
        pin_dp: dp,
    }));
    let serial = CdcAcmClass::new(bus, PACKET_BYTES as u16);
    // Shared CDC development VID/PID, as in the HAL USB serial example.
    let device = UsbDeviceBuilder::new(bus, UsbVidPid(0x16c0, 0x27dd))
        .device_class(USB_CLASS_CDC)
        .strings(&[StringDescriptors::default().product("LVDT CDC")])
        .expect("one device string language")
        .build();
    Port {
        device,
        class: Cdc {
            serial,
            in_packet: InPacket::Idle,
        },
    }
}

struct Cdc {
    serial:    CdcAcmClass<'static, BoardBus>,
    in_packet: InPacket,
}

impl UsbClass<BoardBus> for Cdc {
    fn get_configuration_descriptors(&self, writer: &mut DescriptorWriter) -> usb_device::Result<()> {
        self.serial.get_configuration_descriptors(writer)
    }

    fn control_in(&mut self, transfer: ControlIn<BoardBus>) {
        self.serial.control_in(transfer);
    }

    fn control_out(&mut self, transfer: ControlOut<BoardBus>) {
        self.serial.control_out(transfer);
    }

    fn endpoint_out(&mut self, address: EndpointAddress) {
        if address == self.serial.read_ep().address() {
            // Consume OUT packets to clear CTR_RX. Control transfers handle DTR.
            let _ = self.serial.read_packet(&mut [0; PACKET_BYTES]);
        }
    }

    fn endpoint_in_complete(&mut self, address: EndpointAddress) {
        if address == self.serial.write_ep().address() {
            self.in_packet = InPacket::Idle;
        }
    }

    fn reset(&mut self) {
        self.serial.reset();
        if self.in_packet == InPacket::Pending {
            self.in_packet = InPacket::Aborted;
        }
    }
}
