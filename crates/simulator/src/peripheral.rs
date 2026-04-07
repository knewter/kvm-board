/// A virtual peripheral that can respond to bus data.
///
/// Implement this trait for virtual sensors, bridges, or other devices
/// that exist in the simulation but don't have their own QEMU instance.
///
/// Not used in phase A — this is the extension point for adding virtual
/// peripherals (e.g., BME280 temperature sensor, KVMD bridge) later.
pub trait Peripheral: Send + Sync {
    fn name(&self) -> &str;

    /// Called when data arrives on a net this peripheral is connected to.
    /// Returns response bytes to send back on the same net, or None.
    fn on_data(&mut self, data: &[u8]) -> Option<Vec<u8>>;
}
