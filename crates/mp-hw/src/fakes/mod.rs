//! In-memory fake devices for tests and demos (public so the app's own tests can drive the same flows).

pub mod bootloader;
pub mod sik;

pub use bootloader::FakeBootloader;
pub use sik::FakeSikModem;
