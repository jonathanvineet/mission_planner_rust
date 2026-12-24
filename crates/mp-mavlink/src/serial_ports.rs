//! Serial port enumeration with USB identity and a best guess at which ports are ArduPilot boards.

/// Bus the port lives on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PortKind {
    Usb,
    Bluetooth,
    Pci,
    Unknown,
}

/// What we think is on the other end.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeviceHint {
    /// Flight controller running ArduPilot / PX4 firmware.
    Autopilot,
    /// Flight controller in its bootloader (firmware upload possible, no MAVLink).
    Bootloader,
    /// SiK / RFD telemetry radio (MAVLink, usually 57600).
    TelemetryRadio,
    /// Generic USB-serial adapter: could be anything.
    UsbSerialAdapter,
    Unknown,
}

/// One serial port.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SerialPortInfo {
    /// Name to pass to [`crate::ConnectionSpec::Serial`].
    pub name: String,
    pub kind: PortKind,
    pub vid: Option<u16>,
    pub pid: Option<u16>,
    pub manufacturer: Option<String>,
    pub product: Option<String>,
    pub serial_number: Option<String>,
    /// Human readable one-liner for the connect dropdown.
    pub description: String,
    pub hint: DeviceHint,
    /// Board name when recognised (e.g. "CubeOrange").
    pub board: Option<String>,
    /// Convenience: `hint` is Autopilot, Bootloader or TelemetryRadio.
    pub likely_ardupilot: bool,
}

/// Classify a USB device by VID/PID and descriptor strings. Returns (hint, board name).
pub fn classify_usb(
    vid: u16,
    pid: u16,
    manufacturer: Option<&str>,
    product: Option<&str>,
) -> (DeviceHint, Option<String>) {
    let text =
        format!("{} {}", manufacturer.unwrap_or(""), product.unwrap_or("")).to_ascii_lowercase();
    let prod = product.map(str::to_string);
    let bl = text.contains("bl")
        && (text.contains("-bl") || text.contains(" bl") || text.contains("bootloader"));
    let fw_or_bl = |name: &str| -> (DeviceHint, Option<String>) {
        let n = prod.clone().unwrap_or_else(|| name.to_string());
        if bl {
            (DeviceHint::Bootloader, Some(n))
        } else {
            (DeviceHint::Autopilot, Some(n))
        }
    };
    match (vid, pid) {
        // ArduPilot pid.codes allocation: 0x5740 firmware, 0x5741 ChibiOS bootloader
        (0x1209, 0x5741) => {
            return (
                DeviceHint::Bootloader,
                prod.or(Some("ArduPilot bootloader".into())),
            );
        }
        (0x1209, 0x5740) => return fw_or_bl("ArduPilot"),
        // 3D Robotics / PX4 FMU (Pixhawk 1, 2.4.8, fmuv2..v6 bootloaders and firmware)
        (0x26AC, 0x0010..=0x0013) => return fw_or_bl("Pixhawk"),
        (0x26AC, 0x0032 | 0x0033 | 0x0035 | 0x0036 | 0x0038) => return fw_or_bl("Pixhawk FMUv5+"),
        (0x26AC, _) => return fw_or_bl("PX4 FMU"),
        // CubePilot / ProfiCNC / Hex
        (0x2DAE, 0x1001 | 0x1011) => return fw_or_bl("CubeBlack"),
        (0x2DAE, 0x1002 | 0x1012) => return fw_or_bl("CubeYellow"),
        (0x2DAE, 0x1005 | 0x1015 | 0x1016) => return fw_or_bl("CubePurple/Orange"),
        (0x2DAE, 0x1058 | 0x1059) => return fw_or_bl("CubeOrangePlus"),
        (0x2DAE, _) => return fw_or_bl("CubePilot"),
        // Holybro
        (0x3162, _) => return fw_or_bl("Holybro"),
        // CUAV
        (0x3163, _) => return fw_or_bl("CUAV"),
        // mRo
        (0x1FC9, _) if text.contains("mro") => return fw_or_bl("mRo"),
        // APM 2.x (Arduino Mega 2560 USB)
        (0x2341, 0x0010 | 0x0042) => {
            return (DeviceHint::Autopilot, Some("APM2 / Arduino Mega".into()));
        }
        // STM32 virtual COM port used by many F4/F7/H7 ArduPilot boards (Matek, SpeedyBee, Omnibus ...)
        (0x0483, 0x5740) => return fw_or_bl("STM32 flight controller"),
        (0x0483, 0xDF11) => return (DeviceHint::Bootloader, Some("STM32 DFU".into())),
        _ => {}
    }
    if text.contains("ardupilot")
        || text.contains("pixhawk")
        || text.contains("px4")
        || text.contains("fmu")
        || text.contains("cube")
        || text.contains("matek")
        || text.contains("speedybee")
        || text.contains("kakute")
    {
        return fw_or_bl("Flight controller");
    }
    if text.contains("rfd")
        || text.contains("sik")
        || text.contains("3dr radio")
        || text.contains("telemetry")
    {
        return (DeviceHint::TelemetryRadio, prod);
    }
    match vid {
        // FTDI 0x6015 is the classic 3DR/SiK radio chip
        0x0403 if pid == 0x6015 => (DeviceHint::TelemetryRadio, Some("SiK radio (FTDI)".into())),
        0x0403 | 0x10C4 | 0x1A86 | 0x067B => (DeviceHint::UsbSerialAdapter, prod),
        _ => (DeviceHint::Unknown, prod),
    }
}

fn convert(p: serialport::SerialPortInfo) -> SerialPortInfo {
    let mut info = SerialPortInfo {
        name: p.port_name.clone(),
        kind: PortKind::Unknown,
        vid: None,
        pid: None,
        manufacturer: None,
        product: None,
        serial_number: None,
        description: p.port_name.clone(),
        hint: DeviceHint::Unknown,
        board: None,
        likely_ardupilot: false,
    };
    match p.port_type {
        serialport::SerialPortType::UsbPort(u) => {
            return usb_port_info(
                &p.port_name,
                u.vid,
                u.pid,
                u.manufacturer,
                u.product,
                u.serial_number,
            );
        }
        serialport::SerialPortType::BluetoothPort => {
            info.kind = PortKind::Bluetooth;
            info.description = format!("{} — Bluetooth", p.port_name);
        }
        serialport::SerialPortType::PciPort => {
            info.kind = PortKind::Pci;
        }
        serialport::SerialPortType::Unknown => {}
    }
    info.likely_ardupilot = matches!(
        info.hint,
        DeviceHint::Autopilot | DeviceHint::Bootloader | DeviceHint::TelemetryRadio
    );
    info
}

/// Build the info for a USB port from its descriptor fields.
pub fn usb_port_info(
    name: &str,
    vid: u16,
    pid: u16,
    manufacturer: Option<String>,
    product: Option<String>,
    serial_number: Option<String>,
) -> SerialPortInfo {
    let (hint, board) = classify_usb(vid, pid, manufacturer.as_deref(), product.as_deref());
    let label = product
        .clone()
        .or_else(|| manufacturer.clone())
        .unwrap_or_else(|| "USB serial".into());
    SerialPortInfo {
        name: name.to_string(),
        kind: PortKind::Usb,
        vid: Some(vid),
        pid: Some(pid),
        description: format!("{name} — {label} [{vid:04X}:{pid:04X}]"),
        manufacturer,
        product,
        serial_number,
        likely_ardupilot: matches!(
            hint,
            DeviceHint::Autopilot | DeviceHint::Bootloader | DeviceHint::TelemetryRadio
        ),
        hint,
        board,
    }
}

/// Sort: likely ArduPilot first, then USB, then by name. On macOS the `/dev/tty.*` twin of each `/dev/cu.*`
/// port is dropped (the call-out device is the one to open).
pub fn sort_ports(mut ports: Vec<SerialPortInfo>) -> Vec<SerialPortInfo> {
    let names: std::collections::HashSet<String> = ports.iter().map(|p| p.name.clone()).collect();
    ports.retain(|p| match p.name.strip_prefix("/dev/tty.") {
        Some(rest) => !names.contains(&format!("/dev/cu.{rest}")),
        None => true,
    });
    ports.sort_by(|a, b| {
        (!a.likely_ardupilot, a.kind != PortKind::Usb, a.name.clone()).cmp(&(
            !b.likely_ardupilot,
            b.kind != PortKind::Usb,
            b.name.clone(),
        ))
    });
    ports
}

/// All serial ports on this machine (empty on error).
pub fn list_serial_ports() -> Vec<SerialPortInfo> {
    match serialport::available_ports() {
        Ok(ports) => sort_ports(ports.into_iter().map(convert).collect()),
        Err(e) => {
            log::warn!("serial port enumeration failed: {e}");
            Vec::new()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classifies_known_boards() {
        assert_eq!(
            classify_usb(0x2DAE, 0x1016, Some("CubePilot"), Some("CubeOrange")).0,
            DeviceHint::Autopilot
        );
        assert_eq!(
            classify_usb(0x2DAE, 0x1016, Some("CubePilot"), Some("CubeOrange-BL")).0,
            DeviceHint::Bootloader
        );
        assert_eq!(
            classify_usb(0x1209, 0x5741, None, None).0,
            DeviceHint::Bootloader
        );
        assert_eq!(
            classify_usb(0x1209, 0x5740, None, Some("MatekH743"))
                .1
                .as_deref(),
            Some("MatekH743")
        );
        assert_eq!(
            classify_usb(0x26AC, 0x0011, None, None).0,
            DeviceHint::Autopilot
        );
        assert_eq!(
            classify_usb(0x0403, 0x6015, None, None).0,
            DeviceHint::TelemetryRadio
        );
        assert_eq!(
            classify_usb(0x10C4, 0xEA60, Some("Silicon Labs"), Some("CP2102")).0,
            DeviceHint::UsbSerialAdapter
        );
        assert_eq!(
            classify_usb(0x1234, 0x0001, Some("ACME"), Some("RFD900x")).0,
            DeviceHint::TelemetryRadio
        );
        assert_eq!(
            classify_usb(0x1234, 0x0001, Some("ArduPilot"), Some("fmuv3")).0,
            DeviceHint::Autopilot
        );
        assert_eq!(
            classify_usb(0x1234, 0x0001, None, None).0,
            DeviceHint::Unknown
        );
    }

    #[test]
    fn convert_and_sort() {
        let usb = usb_port_info(
            "/dev/cu.usbmodem1",
            0x1209,
            0x5740,
            Some("ArduPilot".into()),
            Some("CubeOrange".into()),
            Some("X".into()),
        );
        let bt = serialport::SerialPortInfo {
            port_name: "/dev/cu.Bluetooth".into(),
            port_type: serialport::SerialPortType::BluetoothPort,
        };
        let twin = serialport::SerialPortInfo {
            port_name: "/dev/tty.usbmodem1".into(),
            port_type: serialport::SerialPortType::Unknown,
        };
        let pci = serialport::SerialPortInfo {
            port_name: "/dev/ttyS0".into(),
            port_type: serialport::SerialPortType::PciPort,
        };
        let v = sort_ports(vec![convert(bt), convert(twin), convert(pci), usb]);
        assert_eq!(v.len(), 3);
        assert_eq!(v[0].name, "/dev/cu.usbmodem1");
        assert!(v[0].likely_ardupilot);
        assert!(v[0].description.contains("CubeOrange"));
        assert_eq!(v[0].vid, Some(0x1209));
        assert!(v.iter().any(|p| p.kind == PortKind::Bluetooth));
        assert!(v.iter().any(|p| p.kind == PortKind::Pci));
    }

    #[test]
    fn listing_does_not_panic() {
        let _ = list_serial_ports();
    }
}
