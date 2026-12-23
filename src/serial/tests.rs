extern crate std;

use super::*;
use crate::pac::{usart1, RCC};
use crate::rcc::{Enable, RccBus, Reset};

/// USART whose registers live in RAM
struct FakeUsart;

struct Registers(usart1::RegisterBlock);
unsafe impl Sync for Registers {}
static REGISTERS: Registers = Registers(unsafe { core::mem::zeroed() });

impl crate::Sealed for FakeUsart {}
impl crate::Ptr for FakeUsart {
    type RB = usart1::RegisterBlock;
    const PTR: *const Self::RB = &raw const REGISTERS.0;
}
impl crate::Steal for FakeUsart {
    unsafe fn steal() -> Self {
        Self
    }
}
impl core::ops::Deref for FakeUsart {
    type Target = usart1::RegisterBlock;
    fn deref(&self) -> &Self::Target {
        &REGISTERS.0
    }
}
impl RccBus for FakeUsart {
    type Bus = crate::rcc::APB2;
}
impl Enable for FakeUsart {
    fn enable(_: &mut RCC) {}
    fn disable(_: &mut RCC) {}
    fn is_enabled() -> bool {
        true
    }
}
impl Reset for FakeUsart {
    fn reset(_: &mut RCC) {}
}
impl crate::rcc::Instance for FakeUsart {}
impl afio::SerialAsync for FakeUsart {
    type Rx = ();
    type Tx<Otype> = ();
}
impl Instance for FakeUsart {}

#[test]
fn split_halves_keep_each_others_control_bits() {
    let cr1 = || FakeUsart.cr1().read();
    FakeUsart.cr1().write(|w| w.ue().set_bit().te().set_bit());
    let initial = cr1().bits();

    // Each half checks that its own bits are not reverted by the other one
    std::thread::scope(|s| {
        s.spawn(|| {
            let (usart, pin) = (FakeUsart, None);
            let mut tx = Tx::<_, PushPull> { usart, pin };
            for _ in 0..100_000 {
                tx.listen();
                assert!(cr1().txeie().bit_is_set());
                tx.unlisten();
                assert!(cr1().txeie().bit_is_clear());
            }
        });
        s.spawn(|| {
            let (usart, pin) = (FakeUsart, None);
            let mut rx = Rx { usart, pin };
            for _ in 0..100_000 {
                rx.listen();
                rx.listen_idle();
                assert!(cr1().rxneie().bit_is_set() && cr1().idleie().bit_is_set());
                rx.unlisten();
                rx.unlisten_idle();
                assert!(cr1().rxneie().bit_is_clear() && cr1().idleie().bit_is_clear());
            }
        });
    });

    assert_eq!(cr1().bits(), initial);
}
