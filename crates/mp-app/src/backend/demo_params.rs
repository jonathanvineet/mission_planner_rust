//! A realistic ArduCopter parameter table with metadata for the demo backend. Values and
//! descriptions follow ArduPilot's parameter documentation (apm.pdef.xml).

use super::{ParamEntry, ParamMeta, VehicleType};

struct P {
    name: String,
    value: f64,
    meta: ParamMeta,
}

fn p(name: &str, value: f64, display: &str, desc: &str) -> P {
    P {
        name: name.to_owned(),
        value,
        meta: ParamMeta {
            display_name: display.to_owned(),
            description: desc.to_owned(),
            user_level: "Standard".into(),
            default: Some(value),
            ..Default::default()
        },
    }
}

impl P {
    fn units(mut self, u: &str) -> Self {
        self.meta.units = u.to_owned();
        self
    }
    fn range(mut self, lo: f64, hi: f64) -> Self {
        self.meta.range = Some((lo, hi));
        self
    }
    fn inc(mut self, i: f64) -> Self {
        self.meta.increment = Some(i);
        self
    }
    fn values(mut self, v: &[(f64, &str)]) -> Self {
        self.meta.values = v.iter().map(|(a, b)| (*a, (*b).to_owned())).collect();
        self
    }
    fn bits(mut self, v: &[(u32, &str)]) -> Self {
        self.meta.bitmask = v.iter().map(|(a, b)| (*a, (*b).to_owned())).collect();
        self
    }
    fn reboot(mut self) -> Self {
        self.meta.reboot_required = true;
        self
    }
    fn adv(mut self) -> Self {
        self.meta.user_level = "Advanced".into();
        self
    }
}

const SRC_POSXY: &[(f64, &str)] = &[
    (0.0, "None"),
    (3.0, "GPS"),
    (4.0, "Beacon"),
    (6.0, "ExternalNAV"),
];
const SRC_VELXY: &[(f64, &str)] = &[
    (0.0, "None"),
    (3.0, "GPS"),
    (4.0, "Beacon"),
    (5.0, "OpticalFlow"),
    (6.0, "ExternalNAV"),
    (7.0, "WheelEncoder"),
];
const SRC_POSZ: &[(f64, &str)] = &[
    (0.0, "None"),
    (1.0, "Baro"),
    (2.0, "RangeFinder"),
    (3.0, "GPS"),
    (4.0, "Beacon"),
    (6.0, "ExternalNAV"),
];
const SRC_VELZ: &[(f64, &str)] = &[
    (0.0, "None"),
    (3.0, "GPS"),
    (4.0, "Beacon"),
    (6.0, "ExternalNAV"),
];
const SRC_YAW: &[(f64, &str)] = &[
    (0.0, "None"),
    (1.0, "Compass"),
    (2.0, "GPS"),
    (3.0, "GPS with Compass Fallback"),
    (6.0, "ExternalNAV"),
    (8.0, "GSF"),
];

const SERIAL_PROTOCOLS: &[(f64, &str)] = &[
    (-1.0, "None"),
    (1.0, "MAVLink1"),
    (2.0, "MAVLink2"),
    (3.0, "Frsky D"),
    (4.0, "Frsky SPort"),
    (5.0, "GPS"),
    (7.0, "Alexmos Gimbal Serial"),
    (8.0, "Gimbal"),
    (9.0, "Rangefinder"),
    (10.0, "FrSky SPort Passthrough (OpenTX)"),
    (11.0, "Lidar360"),
    (13.0, "Beacon"),
    (14.0, "Volz servo out"),
    (15.0, "SBus servo out"),
    (16.0, "ESC Telemetry"),
    (23.0, "RCIN"),
    (28.0, "Scripting"),
    (32.0, "MSP"),
    (33.0, "DJI FPV"),
    (42.0, "DisplayPort"),
];

const BAUDS: &[(f64, &str)] = &[
    (1.0, "1200"),
    (2.0, "2400"),
    (4.0, "4800"),
    (9.0, "9600"),
    (19.0, "19200"),
    (38.0, "38400"),
    (57.0, "57600"),
    (111.0, "111100"),
    (115.0, "115200"),
    (230.0, "230400"),
    (460.0, "460800"),
    (500.0, "500000"),
    (921.0, "921600"),
    (1500.0, "1500000"),
];

const SERVO_FUNCTIONS: &[(f64, &str)] = &[
    (-1.0, "GPIO"),
    (0.0, "Disabled"),
    (1.0, "RCPassThru"),
    (6.0, "Mount1Yaw"),
    (7.0, "Mount1Pitch"),
    (8.0, "Mount1Roll"),
    (10.0, "CameraTrigger"),
    (28.0, "Gripper"),
    (33.0, "Motor1"),
    (34.0, "Motor2"),
    (35.0, "Motor3"),
    (36.0, "Motor4"),
    (37.0, "Motor5"),
    (38.0, "Motor6"),
    (39.0, "Motor7"),
    (40.0, "Motor8"),
    (4.0, "Aileron"),
    (19.0, "Elevator"),
    (21.0, "Rudder"),
    (26.0, "GroundSteering"),
    (70.0, "Throttle"),
    (73.0, "ThrottleLeft"),
    (74.0, "ThrottleRight"),
    (51.0, "RCIN1"),
    (52.0, "RCIN2"),
    (53.0, "RCIN3"),
    (54.0, "RCIN4"),
    (120.0, "NeoPixel1"),
];

const RC_OPTIONS: &[(f64, &str)] = &[
    (0.0, "Do Nothing"),
    (2.0, "Flip"),
    (3.0, "Simple Mode"),
    (4.0, "RTL"),
    (7.0, "Save WP"),
    (9.0, "Camera Trigger"),
    (16.0, "Auto"),
    (17.0, "AutoTune"),
    (18.0, "Land"),
    (19.0, "Gripper"),
    (31.0, "Motor Emergency Stop"),
    (41.0, "ArmDisarm"),
    (56.0, "Loiter"),
    (90.0, "EKF Source Set"),
    (153.0, "ArmDisarm (4.2)"),
];

const ORIENT: &[(f64, &str)] = &[
    (0.0, "None"),
    (1.0, "Yaw45"),
    (2.0, "Yaw90"),
    (3.0, "Yaw135"),
    (4.0, "Yaw180"),
    (5.0, "Yaw225"),
    (6.0, "Yaw270"),
    (7.0, "Yaw315"),
    (8.0, "Roll180"),
];

fn build() -> Vec<P> {
    let mut v: Vec<P> = Vec::with_capacity(900);

    // --- Frame / motors
    v.push(
        p(
            "FRAME_CLASS",
            1.0,
            "Frame Class",
            "Controls major frame class for multicopter component",
        )
        .values(&[
            (0.0, "Undefined"),
            (1.0, "Quad"),
            (2.0, "Hexa"),
            (3.0, "Octa"),
            (4.0, "OctaQuad"),
            (5.0, "Y6"),
            (6.0, "Heli"),
            (7.0, "Tri"),
            (8.0, "SingleCopter"),
            (9.0, "CoaxCopter"),
            (10.0, "BiCopter"),
            (11.0, "Heli_Dual"),
            (12.0, "DodecaHexa"),
            (13.0, "HeliQuad"),
            (14.0, "Deca"),
        ])
        .reboot(),
    );
    v.push(
        p(
            "FRAME_TYPE",
            1.0,
            "Frame Type (+, X, V, etc)",
            "Controls motor mixing for multicopters",
        )
        .values(&[
            (0.0, "Plus"),
            (1.0, "X"),
            (2.0, "V"),
            (3.0, "H"),
            (4.0, "V-Tail"),
            (5.0, "A-Tail"),
            (10.0, "Y6B"),
            (11.0, "Y6F"),
            (12.0, "BetaFlightX"),
            (13.0, "DJIX"),
            (14.0, "ClockwiseX"),
            (18.0, "BetaFlightXReversed"),
        ])
        .reboot(),
    );
    v.push(p("MOT_PWM_TYPE", 0.0, "Output PWM type", "This selects the output PWM type, allowing for normal PWM continuous output, OneShot, brushed or DShot motor output").values(&[(0.0, "Normal"), (1.0, "OneShot"), (2.0, "OneShot125"), (3.0, "Brushed"), (4.0, "DShot150"), (5.0, "DShot300"), (6.0, "DShot600"), (7.0, "DShot1200")]).reboot());
    v.push(p("MOT_SPIN_ARM", 0.10, "Motor Spin armed", "Point at which the motors start to spin expressed as a number from 0 to 1 in the entire output range").range(0.0, 0.2));
    v.push(p("MOT_SPIN_MIN", 0.15, "Motor Spin minimum", "Point at which the thrust starts expressed as a number from 0 to 1 in the entire output range").range(0.0, 0.3));
    v.push(p("MOT_SPIN_MAX", 0.95, "Motor Spin maximum", "Point at which the thrust saturates expressed as a number from 0 to 1 in the entire output range").range(0.9, 1.0));
    v.push(
        p(
            "MOT_THST_EXPO",
            0.65,
            "Thrust Curve Expo",
            "Motor thrust curve exponent (0.0 for linear to 1.0 for second order curve)",
        )
        .range(-1.0, 1.0),
    );
    v.push(
        p(
            "MOT_THST_HOVER",
            0.35,
            "Thrust Hover Value",
            "Motor thrust needed to hover expressed as a number from 0 to 1",
        )
        .range(0.125, 0.6876),
    );
    v.push(
        p(
            "MOT_BAT_VOLT_MAX",
            16.8,
            "Battery voltage compensation maximum voltage",
            "Battery voltage compensation maximum voltage",
        )
        .units("V")
        .range(6.0, 53.0),
    );
    v.push(
        p(
            "MOT_BAT_VOLT_MIN",
            13.2,
            "Battery voltage compensation minimum voltage",
            "Battery voltage compensation minimum voltage",
        )
        .units("V")
        .range(6.0, 42.0),
    );

    // --- Arming
    v.push(
        p("ARMING_CHECK", 1.0, "Arm Checks to Perform (bitmask)", "Checks prior to arming motor. This is a bitmask of checks that will be performed before allowing arming.")
            .bits(&[
                (0, "All"),
                (1, "Barometer"),
                (2, "Compass"),
                (3, "GPS lock"),
                (4, "INS"),
                (5, "Parameters"),
                (6, "RC Channels"),
                (7, "Board voltage"),
                (8, "Battery Level"),
                (10, "Logging Available"),
                (11, "Hardware safety switch"),
                (12, "GPS Configuration"),
                (13, "System"),
                (14, "Mission"),
                (15, "Rangefinder"),
                (16, "Camera"),
                (17, "AuxAuth"),
                (18, "VisualOdometry"),
                (19, "FFT"),
            ]),
    );
    v.push(
        p(
            "ARMING_RUDDER",
            2.0,
            "Arming with Rudder enable/disable",
            "Allow arm/disarm by rudder input",
        )
        .values(&[(0.0, "Disabled"), (1.0, "ArmingOnly"), (2.0, "ArmOrDisarm")]),
    );
    v.push(
        p(
            "ARMING_ACCTHRESH",
            0.75,
            "Accelerometer error threshold",
            "Accelerometer error threshold used to determine inconsistent accelerometers",
        )
        .units("m/s/s")
        .range(0.25, 3.0)
        .adv(),
    );

    // --- Battery
    v.push(
        p(
            "BATT_MONITOR",
            4.0,
            "Battery monitoring",
            "Controls enabling monitoring of the battery's voltage and current",
        )
        .values(&[
            (0.0, "Disabled"),
            (3.0, "Analog Voltage Only"),
            (4.0, "Analog Voltage and Current"),
            (5.0, "Solo"),
            (6.0, "Bebop"),
            (7.0, "SMBus-Generic"),
            (8.0, "DroneCAN-BatteryInfo"),
            (9.0, "ESC"),
            (10.0, "Sum Of Selected Monitors"),
            (11.0, "FuelFlow"),
            (13.0, "FuelLevelPWM"),
            (21.0, "INA2XX"),
            (24.0, "FuelLevelAnalog"),
        ])
        .reboot(),
    );
    v.push(
        p(
            "BATT_CAPACITY",
            5200.0,
            "Battery capacity",
            "Capacity of the battery in mAh when full",
        )
        .units("mAh")
        .inc(50.0),
    );
    v.push(
        p(
            "BATT_VOLT_PIN",
            14.0,
            "Battery Voltage sensing pin",
            "Sets the analog input pin that should be used for voltage monitoring.",
        )
        .reboot()
        .adv(),
    );
    v.push(
        p(
            "BATT_CURR_PIN",
            15.0,
            "Battery Current sensing pin",
            "Sets the analog input pin that should be used for current monitoring.",
        )
        .reboot()
        .adv(),
    );
    v.push(p("BATT_VOLT_MULT", 10.1, "Voltage Multiplier", "Used to convert the voltage of the voltage sensing pin to the actual battery's voltage").adv());
    v.push(
        p(
            "BATT_AMP_PERVLT",
            17.0,
            "Amps per volt",
            "Number of amps that a 1V reading on the current sensor corresponds to.",
        )
        .units("A/V")
        .adv(),
    );
    v.push(
        p(
            "BATT_ARM_VOLT",
            14.2,
            "Required arming voltage",
            "Battery voltage level which is required to arm the aircraft",
        )
        .units("V"),
    );
    v.push(
        p(
            "BATT_LOW_VOLT",
            14.0,
            "Low battery voltage",
            "Battery voltage that triggers a low battery failsafe",
        )
        .units("V")
        .inc(0.1),
    );
    v.push(
        p(
            "BATT_CRT_VOLT",
            13.5,
            "Critical battery voltage",
            "Battery voltage that triggers a critical battery failsafe",
        )
        .units("V")
        .inc(0.1),
    );
    v.push(
        p(
            "BATT_LOW_MAH",
            1000.0,
            "Low battery capacity",
            "Battery capacity at which the low battery failsafe is triggered",
        )
        .units("mAh"),
    );
    v.push(
        p(
            "BATT_CRT_MAH",
            500.0,
            "Battery critical capacity",
            "Battery capacity at which the critical battery failsafe is triggered",
        )
        .units("mAh"),
    );
    let batt_fs = [
        (0.0, "None"),
        (1.0, "Land"),
        (2.0, "RTL"),
        (3.0, "SmartRTL or RTL"),
        (4.0, "SmartRTL or Land"),
        (5.0, "Terminate"),
        (6.0, "Auto DO_LAND_START or RTL"),
    ];
    v.push(
        p(
            "BATT_FS_LOW_ACT",
            2.0,
            "Low battery failsafe action",
            "What action the vehicle should perform if it hits a low battery failsafe",
        )
        .values(&batt_fs),
    );
    v.push(
        p(
            "BATT_FS_CRT_ACT",
            1.0,
            "Critical battery failsafe action",
            "What action the vehicle should perform if it hits a critical battery failsafe",
        )
        .values(&batt_fs),
    );

    // --- Failsafes
    v.push(p("FS_THR_ENABLE", 1.0, "Throttle Failsafe Enable", "The throttle failsafe allows you to configure a software failsafe activated by a setting on the throttle input channel").values(&[(0.0, "Disabled"), (1.0, "Enabled always RTL"), (3.0, "Enabled always Land"), (4.0, "Enabled always SmartRTL or RTL"), (5.0, "Enabled always SmartRTL or Land"), (6.0, "Enabled Auto DO_LAND_START or RTL"), (7.0, "Enabled always Brake or Land")]));
    v.push(
        p(
            "FS_THR_VALUE",
            975.0,
            "Throttle Failsafe Value",
            "The PWM level in microseconds on channel 3 below which throttle failsafe triggers",
        )
        .units("PWM")
        .range(910.0, 1100.0),
    );
    v.push(p("FS_GCS_ENABLE", 0.0, "Ground Station Failsafe Enable", "Controls whether failsafe will be invoked (and what action to take) when connection with Ground station is lost for at least 5 seconds").values(&[(0.0, "Disabled/NoAction"), (1.0, "RTL"), (3.0, "SmartRTL or RTL"), (4.0, "SmartRTL or Land"), (5.0, "Land"), (6.0, "Auto DO_LAND_START or RTL"), (7.0, "Brake or Land")]));
    v.push(
        p(
            "FS_EKF_ACTION",
            1.0,
            "EKF Failsafe Action",
            "Controls the action that will be taken when an EKF failsafe is invoked",
        )
        .values(&[
            (1.0, "Land"),
            (2.0, "AltHold"),
            (3.0, "Land even in Stabilize"),
        ]),
    );
    v.push(
        p(
            "FS_EKF_THRESH",
            0.8,
            "EKF failsafe variance threshold",
            "Allows setting the maximum acceptable compass and velocity variance",
        )
        .values(&[
            (0.6, "Strict"),
            (0.8, "Default"),
            (1.0, "Relaxed"),
            (0.0, "Disabled"),
        ]),
    );
    v.push(p("FS_CRASH_CHECK", 1.0, "Crash check enable", "This enables automatic crash checking. When enabled the motors will disarm if a crash is detected.").values(&[(0.0, "Disabled"), (1.0, "Enabled")]));
    v.push(p("FS_VIBE_ENABLE", 1.0, "Vibration Failsafe enable", "This enables the vibration failsafe which will use modified altitude estimation and control during high vibrations").values(&[(0.0, "Disabled"), (1.0, "Enabled")]));
    v.push(
        p(
            "FS_OPTIONS",
            16.0,
            "Failsafe options bitmask",
            "Bitmask of additional options for battery, radio, & GCS failsafes.",
        )
        .bits(&[
            (0, "Continue if in Auto on RC failsafe"),
            (1, "Continue if in Auto on GCS failsafe"),
            (2, "Continue if in Guided on RC failsafe"),
            (3, "Continue if landing on any failsafe"),
            (4, "Continue if in pilot controlled modes on GCS failsafe"),
            (5, "Release Gripper"),
        ]),
    );
    v.push(p("FS_DR_ENABLE", 2.0, "DeadReckon Failsafe Action", "Failsafe action taken immediately as deadreckoning starts. Deadreckoning starts when EKF loses position and velocity source and relies only on wind estimates").values(&[(0.0, "Disabled/NoAction"), (1.0, "Land"), (2.0, "RTL"), (3.0, "SmartRTL or RTL"), (4.0, "SmartRTL or Land"), (6.0, "Auto DO_LAND_START or RTL")]));
    v.push(p("FS_DR_TIMEOUT", 30.0, "DeadReckon Failsafe Timeout", "DeadReckoning is available for this many seconds after losing position and/or velocity source.").units("s").range(0.0, 120.0));

    // --- Flight modes
    for i in 1..=6usize {
        let def = [0.0, 2.0, 5.0, 3.0, 6.0, 9.0][i - 1];
        v.push(
            p(
                &format!("FLTMODE{i}"),
                def,
                &format!("Flight Mode {i}"),
                &format!("Flight mode when pwm of Flightmode channel (FLTMODE_CH) is in slot {i}"),
            )
            .values(&modes(VehicleType::Copter)),
        );
    }
    v.push(
        p(
            "FLTMODE_CH",
            5.0,
            "Flightmode channel",
            "RC Channel to use for flight mode control",
        )
        .values(&[
            (0.0, "Disabled"),
            (5.0, "Channel5"),
            (6.0, "Channel6"),
            (7.0, "Channel7"),
            (8.0, "Channel8"),
            (9.0, "Channel9"),
            (10.0, "Channel 10"),
        ])
        .adv(),
    );
    v.push(p("SIMPLE", 0.0, "Simple mode bitmask", "Bitmask which holds which flight modes use simple heading mode (eg bit 0 = 1 means Flight Mode 0 uses simple mode)").bits(&[(0, "Mode1"), (1, "Mode2"), (2, "Mode3"), (3, "Mode4"), (4, "Mode5"), (5, "Mode6")]));
    v.push(
        p(
            "SUPER_SIMPLE",
            0.0,
            "Super Simple Mode",
            "Bitmask to enable Super Simple mode for some flight modes.",
        )
        .bits(&[
            (0, "Mode1"),
            (1, "Mode2"),
            (2, "Mode3"),
            (3, "Mode4"),
            (4, "Mode5"),
            (5, "Mode6"),
        ]),
    );

    // --- Attitude control
    for (ax, nm, pv, iv, dv) in [
        ("RLL", "Roll", 0.135, 0.135, 0.0036),
        ("PIT", "Pitch", 0.135, 0.135, 0.0036),
        ("YAW", "Yaw", 0.18, 0.018, 0.0),
    ] {
        v.push(p(&format!("ATC_RAT_{ax}_P"), pv, &format!("{nm} axis rate controller P gain"), &format!("{nm} axis rate controller P gain. Corrects in proportion to the difference between the desired {nm} rate vs actual {nm} rate")).range(0.01, 0.5).inc(0.005));
        v.push(p(&format!("ATC_RAT_{ax}_I"), iv, &format!("{nm} axis rate controller I gain"), &format!("{nm} axis rate controller I gain. Corrects long-term difference in desired {nm} rate vs actual {nm} rate")).range(0.01, 2.0).inc(0.01));
        v.push(p(&format!("ATC_RAT_{ax}_D"), dv, &format!("{nm} axis rate controller D gain"), &format!("{nm} axis rate controller D gain. Compensates for short-term change in desired {nm} rate vs actual {nm} rate")).range(0.0, 0.05).inc(0.001));
        v.push(
            p(
                &format!("ATC_RAT_{ax}_FF"),
                0.0,
                &format!("{nm} axis rate controller feed forward"),
                &format!("{nm} axis rate controller feed forward"),
            )
            .range(0.0, 0.5)
            .inc(0.001)
            .adv(),
        );
        v.push(p(&format!("ATC_RAT_{ax}_IMAX"), 0.5, &format!("{nm} axis rate controller I gain maximum"), &format!("{nm} axis rate controller I gain maximum. Constrains the maximum motor output that the I gain will output")).range(0.0, 1.0).inc(0.01).adv());
        v.push(
            p(
                &format!("ATC_RAT_{ax}_FLTT"),
                20.0,
                &format!("{nm} axis rate controller target frequency"),
                "Rate controller target frequency in Hz",
            )
            .units("Hz")
            .range(5.0, 100.0)
            .adv(),
        );
        v.push(
            p(
                &format!("ATC_RAT_{ax}_FLTD"),
                20.0,
                &format!("{nm} axis rate controller derivative frequency"),
                "Rate controller derivative frequency in Hz",
            )
            .units("Hz")
            .range(5.0, 100.0)
            .adv(),
        );
        v.push(
            p(
                &format!("ATC_RAT_{ax}_FLTE"),
                if ax == "YAW" { 2.5 } else { 0.0 },
                &format!("{nm} axis rate controller error frequency"),
                "Rate controller error frequency in Hz",
            )
            .units("Hz")
            .range(0.0, 100.0)
            .adv(),
        );
        v.push(p(&format!("ATC_ANG_{ax}_P"), 4.5, &format!("{nm} axis angle controller P gain"), &format!("{nm} axis angle controller P gain. Converts the error between the desired {nm} angle and actual angle to a desired {nm} rate")).range(3.0, 12.0));
    }
    v.push(
        p(
            "ATC_ACCEL_R_MAX",
            110000.0,
            "Acceleration Max for Roll",
            "Maximum acceleration in roll axis",
        )
        .units("cdeg/s/s")
        .range(0.0, 180000.0)
        .inc(1000.0),
    );
    v.push(
        p(
            "ATC_ACCEL_P_MAX",
            110000.0,
            "Acceleration Max for Pitch",
            "Maximum acceleration in pitch axis",
        )
        .units("cdeg/s/s")
        .range(0.0, 180000.0)
        .inc(1000.0),
    );
    v.push(
        p(
            "ATC_ACCEL_Y_MAX",
            27000.0,
            "Acceleration Max for Yaw",
            "Maximum acceleration in yaw axis",
        )
        .units("cdeg/s/s")
        .range(0.0, 72000.0)
        .inc(1000.0),
    );
    v.push(p("ATC_INPUT_TC", 0.15, "Attitude control input time constant", "Attitude control input time constant. Low numbers lead to sharper response, higher numbers to softer response").units("s").range(0.0, 1.0).inc(0.01));
    v.push(
        p(
            "ATC_THR_MIX_MAN",
            0.1,
            "Throttle Mix Manual",
            "Throttle vs attitude control prioritisation used during manual flight",
        )
        .range(0.1, 0.9)
        .adv(),
    );

    // --- Position control
    for (nm, val, desc) in [
        (
            "PSC_POSXY_P",
            1.0,
            "Position controller P gain. Converts the distance to the target location into a desired speed",
        ),
        (
            "PSC_VELXY_P",
            2.0,
            "Velocity (horizontal) P gain. Converts the difference between desired and actual velocity to a target acceleration",
        ),
        (
            "PSC_VELXY_I",
            1.0,
            "Velocity (horizontal) I gain. Corrects long-term difference between desired and actual velocity",
        ),
        (
            "PSC_VELXY_D",
            0.5,
            "Velocity (horizontal) D gain. Corrects short-term changes in velocity",
        ),
        (
            "PSC_POSZ_P",
            1.0,
            "Position (vertical) controller P gain. Converts the difference between the desired altitude and actual altitude into a climb or descent rate",
        ),
        (
            "PSC_VELZ_P",
            5.0,
            "Velocity (vertical) controller P gain. Converts the difference between desired vertical speed and actual speed into a desired acceleration",
        ),
        (
            "PSC_ACCZ_P",
            0.5,
            "Acceleration (vertical) controller P gain. Converts the difference between desired vertical acceleration and actual acceleration into a motor output",
        ),
        (
            "PSC_ACCZ_I",
            1.0,
            "Acceleration (vertical) controller I gain. Corrects long-term difference in desired vertical acceleration and actual acceleration",
        ),
        (
            "PSC_ACCZ_D",
            0.0,
            "Acceleration (vertical) controller D gain. Compensates for short-term change in desired vertical acceleration vs actual acceleration",
        ),
    ] {
        v.push(
            p(nm, val, &nm.replace('_', " "), desc)
                .range(0.0, 10.0)
                .inc(0.01),
        );
    }
    v.push(
        p(
            "PILOT_SPEED_UP",
            250.0,
            "Pilot maximum vertical speed ascending",
            "The maximum vertical ascending velocity the pilot may request in cm/s",
        )
        .units("cm/s")
        .range(50.0, 500.0)
        .inc(10.0),
    );
    v.push(p("PILOT_SPEED_DN", 0.0, "Pilot maximum vertical speed descending", "The maximum vertical descending velocity the pilot may request in cm/s. If 0 PILOT_SPEED_UP value is used.").units("cm/s").range(0.0, 500.0).inc(10.0));
    v.push(
        p(
            "PILOT_ACCEL_Z",
            250.0,
            "Pilot vertical acceleration",
            "The vertical acceleration used when pilot is controlling the altitude",
        )
        .units("cm/s/s")
        .range(50.0, 500.0),
    );
    v.push(p("PILOT_THR_FILT", 0.0, "Throttle filter cutoff", "Throttle filter cutoff (Hz) - active whenever altitude control is inactive - 0 to disable").units("Hz").range(0.0, 10.0).adv());
    v.push(p("THR_DZ", 100.0, "Throttle deadzone", "The deadzone above and below mid throttle in PWM microseconds. Used in AltHold, Loiter, PosHold flight modes").units("PWM").range(0.0, 300.0));
    v.push(
        p(
            "ANGLE_MAX",
            3000.0,
            "Angle Max",
            "Maximum lean angle in all flight modes",
        )
        .units("cdeg")
        .range(1000.0, 8000.0)
        .inc(10.0),
    );

    // --- Waypoint nav / loiter / RTL
    v.push(p("WPNAV_SPEED", 1000.0, "Waypoint Horizontal Speed Target", "Defines the speed in cm/s which the aircraft will attempt to maintain horizontally during a WP mission").units("cm/s").range(20.0, 2000.0).inc(50.0));
    v.push(p("WPNAV_RADIUS", 200.0, "Waypoint Radius", "Defines the distance from a waypoint, that when crossed indicates the wp has been hit.").units("cm").range(5.0, 1000.0).inc(1.0));
    v.push(p("WPNAV_SPEED_UP", 250.0, "Waypoint Climb Speed Target", "Defines the speed in cm/s which the aircraft will attempt to maintain while climbing during a WP mission").units("cm/s").range(10.0, 1000.0).inc(50.0));
    v.push(p("WPNAV_SPEED_DN", 150.0, "Waypoint Descent Speed Target", "Defines the speed in cm/s which the aircraft will attempt to maintain while descending during a WP mission").units("cm/s").range(10.0, 500.0).inc(10.0));
    v.push(
        p(
            "WPNAV_ACCEL",
            250.0,
            "Waypoint Acceleration",
            "Defines the horizontal acceleration in cm/s/s used during missions",
        )
        .units("cm/s/s")
        .range(50.0, 500.0)
        .inc(10.0),
    );
    v.push(
        p(
            "WPNAV_RFND_USE",
            1.0,
            "Waypoint missions use rangefinder for terrain following",
            "This controls if waypoint missions use rangefinder for terrain following",
        )
        .values(&[(0.0, "Disable"), (1.0, "Enable")])
        .adv(),
    );
    v.push(p("LOIT_SPEED", 1250.0, "Loiter Horizontal Maximum Speed", "Defines the maximum speed in cm/s which the aircraft will travel horizontally while in loiter mode").units("cm/s").range(20.0, 3500.0).inc(50.0));
    v.push(
        p(
            "LOIT_ACC_MAX",
            500.0,
            "Loiter maximum correction acceleration",
            "Loiter maximum correction acceleration in cm/s/s.",
        )
        .units("cm/s/s")
        .range(100.0, 981.0)
        .inc(1.0)
        .adv(),
    );
    v.push(
        p(
            "LOIT_BRK_ACCEL",
            250.0,
            "Loiter braking acceleration",
            "Loiter braking acceleration in cm/s/s.",
        )
        .units("cm/s/s")
        .range(25.0, 250.0)
        .inc(1.0)
        .adv(),
    );
    v.push(p("RTL_ALT", 1500.0, "RTL Altitude", "The minimum alt above home the vehicle will climb to before returning. If the vehicle is flying higher than this value it will return at its current altitude.").units("cm").range(30.0, 300000.0).inc(1.0));
    v.push(p("RTL_ALT_FINAL", 0.0, "RTL Final Altitude", "This is the altitude the vehicle will move to as the final stage of Returning to Launch or after completing a mission in auto. Set to zero to land.").units("cm").range(0.0, 1000.0));
    v.push(p("RTL_SPEED", 0.0, "RTL speed", "Defines the speed in cm/s which the aircraft will attempt to maintain horizontally while flying home. If this is set to zero, WPNAV_SPEED will be used instead.").units("cm/s").range(0.0, 2000.0).inc(50.0));
    v.push(
        p(
            "RTL_LOIT_TIME",
            5000.0,
            "RTL loiter time",
            "Time (in milliseconds) to loiter above home before beginning final descent",
        )
        .units("ms")
        .range(0.0, 60000.0)
        .inc(1000.0),
    );
    v.push(
        p(
            "RTL_CLIMB_MIN",
            0.0,
            "RTL minimum climb",
            "The vehicle will climb this many cm during the initial climb portion of the RTL",
        )
        .units("cm")
        .range(0.0, 3000.0),
    );
    v.push(
        p(
            "LAND_SPEED",
            50.0,
            "Land speed",
            "The descent speed for the final stage of landing in cm/s",
        )
        .units("cm/s")
        .range(30.0, 200.0)
        .inc(10.0),
    );
    v.push(p("LAND_SPEED_HIGH", 0.0, "Land speed high", "The descent speed for the first stage of landing in cm/s. If this is zero then WPNAV_SPEED_DN is used").units("cm/s").range(0.0, 500.0).inc(10.0));
    v.push(
        p(
            "LAND_ALT_LOW",
            1000.0,
            "Land alt low",
            "Altitude during Landing at which vehicle slows to LAND_SPEED",
        )
        .units("cm")
        .range(100.0, 10000.0)
        .inc(10.0)
        .adv(),
    );

    // --- Fence
    v.push(
        p(
            "FENCE_ENABLE",
            0.0,
            "Fence enable/disable",
            "Allows you to enable (1) or disable (0) the fence functionality",
        )
        .values(&[(0.0, "Disabled"), (1.0, "Enabled")]),
    );
    v.push(p("FENCE_TYPE", 7.0, "Fence Type", "Configured fence types held as bitmask. Max altitude, Circle and Polygon fences will be immediately enabled if configured.").bits(&[(0, "Max altitude"), (1, "Circle"), (2, "Polygon"), (3, "Min altitude")]));
    v.push(
        p(
            "FENCE_ACTION",
            1.0,
            "Fence Action",
            "What action should be taken when fence is breached",
        )
        .values(&[
            (0.0, "Report Only"),
            (1.0, "RTL or Land"),
            (2.0, "Always Land"),
            (3.0, "SmartRTL or RTL or Land"),
            (4.0, "Brake or Land"),
            (5.0, "SmartRTL or Land"),
        ]),
    );
    v.push(
        p(
            "FENCE_ALT_MAX",
            100.0,
            "Fence Maximum Altitude",
            "Maximum altitude allowed before geofence triggers",
        )
        .units("m")
        .range(10.0, 1000.0)
        .inc(1.0),
    );
    v.push(
        p(
            "FENCE_ALT_MIN",
            -10.0,
            "Fence Minimum Altitude",
            "Minimum altitude allowed before geofence triggers",
        )
        .units("m")
        .range(-100.0, 100.0)
        .inc(1.0),
    );
    v.push(
        p(
            "FENCE_RADIUS",
            300.0,
            "Circular Fence Radius",
            "Circle fence radius which when breached will cause an RTL",
        )
        .units("m")
        .range(30.0, 10000.0),
    );
    v.push(
        p(
            "FENCE_MARGIN",
            2.0,
            "Fence Margin",
            "Distance that autopilot's should maintain from the fence to avoid a breach",
        )
        .units("m")
        .range(1.0, 10.0),
    );
    v.push(
        p(
            "FENCE_TOTAL",
            0.0,
            "Fence polygon point total",
            "Number of polygon points saved in eeprom (do not update manually)",
        )
        .range(1.0, 20.0)
        .adv(),
    );
    v.push(
        p(
            "FENCE_AUTOENABLE",
            0.0,
            "Fence Auto-Enable",
            "Auto-enable of fences",
        )
        .values(&[
            (0.0, "AutoEnableOff"),
            (1.0, "AutoEnableOnTakeoff"),
            (2.0, "AutoEnableDisableFloorOnLanding"),
            (3.0, "AutoEnableOnlyWhenArmed"),
        ])
        .adv(),
    );

    // --- Compass
    v.push(p("COMPASS_ENABLE", 1.0, "Enable Compass", "Setting this to Enabled(1) will enable the compass. Setting this to Disabled(0) will disable the compass.").values(&[(0.0, "Disabled"), (1.0, "Enabled")]).reboot());
    v.push(
        p(
            "COMPASS_AUTODEC",
            1.0,
            "Auto Declination",
            "Enable or disable the automatic calculation of the declination based on gps location",
        )
        .values(&[(0.0, "Disabled"), (1.0, "Enabled")]),
    );
    v.push(
        p(
            "COMPASS_LEARN",
            0.0,
            "Learn compass offsets automatically",
            "Enable or disable the automatic learning of compass offsets.",
        )
        .values(&[
            (0.0, "Disabled"),
            (2.0, "EKF-Learning"),
            (3.0, "InFlight-Learning"),
        ])
        .adv(),
    );
    v.push(
        p(
            "COMPASS_ORIENT",
            0.0,
            "Compass orientation",
            "The orientation of the first external compass relative to the vehicle frame.",
        )
        .values(ORIENT),
    );
    for (i, suffix) in [(1, ""), (2, "2"), (3, "3")] {
        for ax in ["X", "Y", "Z"] {
            let val = match ax {
                "X" => 12.0 * i as f64,
                "Y" => -34.0,
                _ => 51.0,
            };
            v.push(
                p(
                    &format!("COMPASS_OFS{suffix}_{ax}"),
                    val,
                    &format!("Compass{i} offsets in milligauss on the {ax} axis"),
                    "Offset to be added to the compass values to compensate for metal in the frame",
                )
                .units("mGauss")
                .range(-400.0, 400.0)
                .inc(1.0)
                .adv(),
            );
        }
        v.push(p(&format!("COMPASS_USE{suffix}"), if i == 3 { 0.0 } else { 1.0 }, &format!("Compass{i} use for yaw"), "Enable or disable the use of the compass (instead of the GPS) for determining heading").values(&[(0.0, "Disabled"), (1.0, "Enabled")]));
        v.push(
            p(
                &format!("COMPASS_EXTERN{suffix}"),
                if i == 1 { 1.0 } else { 0.0 },
                &format!("Compass{i} is attached via an external cable"),
                "Configure compass so it is attached externally.",
            )
            .values(&[
                (0.0, "Internal"),
                (1.0, "External"),
                (2.0, "ForcedExternal"),
            ])
            .adv(),
        );
    }
    v.push(p("COMPASS_CAL_FIT", 16.0, "Compass calibration fitness", "This controls the fitness level required for a successful compass calibration. A lower value makes for a stricter fit").values(&[(4.0, "Very Strict"), (8.0, "Strict"), (16.0, "Default"), (32.0, "Relaxed")]).range(4.0, 32.0));

    // --- INS
    for ax in ["X", "Y", "Z"] {
        v.push(p(&format!("INS_ACCOFFS_{ax}"), 0.01, &format!("Accelerometer offsets of {ax} axis"), "Accelerometer offsets. This is setup using the acceleration calibration or level operations").units("m/s/s").range(-3.5, 3.5).adv());
        v.push(
            p(
                &format!("INS_ACCSCAL_{ax}"),
                1.0,
                &format!("Accelerometer scaling of {ax} axis"),
                "Accelerometer scaling. Calculated during acceleration calibration routine",
            )
            .range(0.8, 1.2)
            .adv(),
        );
        v.push(
            p(
                &format!("INS_GYROFFS_{ax}"),
                0.002,
                &format!("Gyro offsets of {ax} axis"),
                "Gyro sensor offsets. This is setup on each boot during gyro calibrations",
            )
            .units("rad/s")
            .adv(),
        );
    }
    v.push(p("INS_GYRO_FILTER", 20.0, "Gyro filter cutoff frequency", "Filter cutoff frequency for gyroscopes. This can be set to a lower value to try to cope with very high vibration levels in aircraft.").units("Hz").range(0.0, 256.0));
    v.push(
        p(
            "INS_ACCEL_FILTER",
            20.0,
            "Accel filter cutoff frequency",
            "Filter cutoff frequency for accelerometers.",
        )
        .units("Hz")
        .range(0.0, 256.0),
    );
    v.push(
        p(
            "INS_HNTCH_ENABLE",
            0.0,
            "Harmonic Notch Filter enable",
            "Harmonic Notch Filter enable",
        )
        .values(&[(0.0, "Disabled"), (1.0, "Enabled")])
        .reboot()
        .adv(),
    );
    v.push(
        p(
            "INS_HNTCH_FREQ",
            80.0,
            "Harmonic Notch Filter base frequency",
            "Harmonic Notch Filter base center frequency in Hz.",
        )
        .units("Hz")
        .range(10.0, 495.0)
        .adv(),
    );
    v.push(
        p(
            "INS_HNTCH_MODE",
            1.0,
            "Harmonic Notch Filter dynamic frequency tracking mode",
            "Harmonic Notch Filter dynamic frequency tracking mode",
        )
        .values(&[
            (0.0, "Disabled"),
            (1.0, "Throttle"),
            (2.0, "RPM Sensor"),
            (3.0, "ESC Telemetry"),
            (4.0, "Dynamic FFT"),
            (5.0, "Second RPM Sensor"),
        ])
        .adv(),
    );
    v.push(
        p(
            "INS_FAST_SAMPLE",
            1.0,
            "Fast sampling mask",
            "Mask of IMUs to enable fast sampling on, if available",
        )
        .bits(&[(0, "FirstIMU"), (1, "SecondIMU"), (2, "ThirdIMU")])
        .adv(),
    );
    v.push(
        p(
            "AHRS_ORIENTATION",
            0.0,
            "Board Orientation",
            "Overall board orientation relative to the standard orientation for the board type.",
        )
        .values(ORIENT)
        .reboot(),
    );
    v.push(p("AHRS_EKF_TYPE", 3.0, "Use NavEKF Kalman filter for attitude and position estimation", "This controls which NavEKF Kalman filter version is used for attitude and position estimation").values(&[(0.0, "Disabled"), (2.0, "Enable EKF2"), (3.0, "Enable EKF3"), (11.0, "ExternalAHRS")]).reboot().adv());

    // --- EKF3 incl. source sets
    v.push(p("EK3_ENABLE", 1.0, "Enable EKF3", "This enables EKF3. Enabling EKF3 only makes the maths run, it does not mean it will be used for flight control.").values(&[(0.0, "Disabled"), (1.0, "Enabled")]).reboot().adv());
    v.push(p("EK3_IMU_MASK", 3.0, "Bitmask of active IMUs", "1 byte bitmap of IMUs to use in EKF3. A separate instance of EKF3 will be started for each IMU selected.").bits(&[(0, "FirstIMU"), (1, "SecondIMU"), (2, "ThirdIMU")]).reboot().adv());
    let sets = [
        (1, 3.0, 3.0, 1.0, 3.0, 1.0),
        (2, 6.0, 6.0, 1.0, 6.0, 6.0),
        (3, 0.0, 5.0, 2.0, 0.0, 1.0),
    ];
    for (n, pxy, vxy, pz, vz, yaw) in sets {
        let which = match n {
            1 => "Primary",
            2 => "Secondary",
            _ => "Tertiary",
        };
        v.push(
            p(
                &format!("EK3_SRC{n}_POSXY"),
                pxy,
                &format!("Position Horizontal Source ({which})"),
                "Position Horizontal Source",
            )
            .values(SRC_POSXY),
        );
        v.push(
            p(
                &format!("EK3_SRC{n}_VELXY"),
                vxy,
                &format!("Velocity Horizontal Source ({which})"),
                "Velocity Horizontal Source",
            )
            .values(SRC_VELXY),
        );
        v.push(
            p(
                &format!("EK3_SRC{n}_POSZ"),
                pz,
                &format!("Position Vertical Source ({which})"),
                "Position Vertical Source",
            )
            .values(SRC_POSZ),
        );
        v.push(
            p(
                &format!("EK3_SRC{n}_VELZ"),
                vz,
                &format!("Velocity Vertical Source ({which})"),
                "Velocity Vertical Source",
            )
            .values(SRC_VELZ),
        );
        v.push(
            p(
                &format!("EK3_SRC{n}_YAW"),
                yaw,
                &format!("Yaw Source ({which})"),
                "Yaw Source",
            )
            .values(SRC_YAW),
        );
    }
    v.push(
        p(
            "EK3_SRC_OPTIONS",
            1.0,
            "EKF Source Options",
            "EKF Source Options",
        )
        .bits(&[
            (0, "FuseAllVelocities"),
            (1, "AlignExtNavPosWhenUsingOptFlow"),
        ])
        .adv(),
    );
    v.push(
        p(
            "EK3_GPS_CHECK",
            31.0,
            "GPS preflight check",
            "This is a 1 byte bitmap controlling which GPS preflight checks are performed.",
        )
        .bits(&[
            (0, "NSats"),
            (1, "HDoP"),
            (2, "speed error"),
            (3, "position error"),
            (4, "yaw error"),
            (5, "pos drift"),
            (6, "vert speed"),
            (7, "horiz speed"),
        ])
        .adv(),
    );
    v.push(p("EK3_POSNE_M_NSE", 0.5, "GPS horizontal position measurement noise (m)", "This sets the GPS horizontal position or external navigation system position observation noise.").units("m").range(0.1, 10.0).adv());
    v.push(
        p(
            "EK3_VELNE_M_NSE",
            0.3,
            "GPS horizontal velocity measurement noise (m/s)",
            "This sets a lower limit on the speed accuracy reported by the GPS receiver",
        )
        .units("m/s")
        .range(0.05, 5.0)
        .adv(),
    );
    v.push(p("EK3_POS_I_GATE", 500.0, "GPS position measurement gate size", "This sets the percentage number of standard deviations applied to the GPS position measurement innovation consistency check.").range(100.0, 1000.0).adv());
    v.push(
        p(
            "EK3_ALT_M_NSE",
            2.0,
            "Altitude measurement noise (m)",
            "This is the RMS value of noise in the altitude measurement.",
        )
        .units("m")
        .range(0.1, 100.0)
        .adv(),
    );
    v.push(p("EK3_FLOW_DELAY", 10.0, "Optical Flow measurement delay (msec)", "This is the number of msec that the optical flow measurements lag behind the inertial measurements.").units("ms").range(0.0, 250.0).reboot().adv());
    v.push(
        p(
            "EK3_AFFINITY",
            0.0,
            "EKF3 Sensor Affinity Options",
            "These options control the affinity between sensor instances and EKF cores",
        )
        .bits(&[
            (0, "EnableGPSAffinity"),
            (1, "EnableBaroAffinity"),
            (2, "EnableCompassAffinity"),
            (3, "EnableAirspeedAffinity"),
        ])
        .reboot()
        .adv(),
    );

    // --- Visual odometry (external nav)
    v.push(
        p(
            "VISO_TYPE",
            0.0,
            "Visual odometry camera connection type",
            "Visual odometry camera connection type",
        )
        .values(&[
            (0.0, "None"),
            (1.0, "MAVLink"),
            (2.0, "IntelT265"),
            (3.0, "VOXL(ModalAI)"),
        ])
        .reboot(),
    );
    for ax in ["X", "Y", "Z"] {
        v.push(p(&format!("VISO_POS_{ax}"), 0.0, &format!("Visual odometry camera {ax} position offset"), "Camera position offset relative to the frame's origin, in body frame (forward/right/down).").units("m").range(-5.0, 5.0).inc(0.01));
    }
    v.push(
        p(
            "VISO_ORIENT",
            0.0,
            "Visual odometry camera orientation",
            "Visual odometry camera orientation",
        )
        .values(&[
            (0.0, "Forward"),
            (2.0, "Right"),
            (4.0, "Back"),
            (6.0, "Left"),
            (24.0, "Up"),
            (25.0, "Down"),
        ]),
    );
    v.push(
        p(
            "VISO_SCALE",
            1.0,
            "Visual odometry scaling factor",
            "Visual odometry scaling factor applied to position estimates from sensor",
        )
        .range(0.5, 2.0),
    );
    v.push(
        p(
            "VISO_DELAY_MS",
            10.0,
            "Visual odometry sensor delay",
            "Visual odometry sensor delay relative to inertial measurements",
        )
        .units("ms")
        .range(0.0, 250.0),
    );
    v.push(
        p(
            "VISO_VEL_M_NSE",
            0.1,
            "Visual odometry velocity measurement noise",
            "Visual odometry velocity measurement noise in m/s",
        )
        .units("m/s")
        .range(0.05, 5.0),
    );
    v.push(p("VISO_POS_M_NSE", 0.2, "Visual odometry position measurement noise", "Visual odometry position measurement noise minimum (meters). This value will be used if the sensor provides a lower noise value (or no noise value)").units("m").range(0.1, 10.0));
    v.push(
        p(
            "VISO_YAW_M_NSE",
            0.2,
            "Visual odometry yaw measurement noise",
            "Visual odometry yaw measurement noise minimum (radians)",
        )
        .units("rad")
        .range(0.05, 1.0),
    );
    v.push(
        p(
            "VISO_QUAL_MIN",
            0.0,
            "Visual odometry minimum quality",
            "Visual odometry will only be sent to EKF if over this value. -1 to always send.",
        )
        .units("%")
        .range(-1.0, 100.0),
    );

    // --- GPS
    v.push(
        p("GPS_TYPE", 1.0, "1st GPS type", "GPS type of 1st GPS")
            .values(&[
                (0.0, "None"),
                (1.0, "AUTO"),
                (2.0, "uBlox"),
                (5.0, "NMEA"),
                (9.0, "DroneCAN"),
                (10.0, "SBF"),
                (11.0, "GSOF"),
                (14.0, "MAV"),
                (15.0, "NOVA"),
                (17.0, "UBlox moving baseline base"),
                (18.0, "UBlox moving baseline rover"),
                (25.0, "UnicoreMovingBaselineNMEA"),
            ])
            .reboot(),
    );
    v.push(
        p("GPS_TYPE2", 0.0, "2nd GPS type", "GPS type of 2nd GPS")
            .values(&[
                (0.0, "None"),
                (1.0, "AUTO"),
                (2.0, "uBlox"),
                (5.0, "NMEA"),
                (9.0, "DroneCAN"),
            ])
            .reboot(),
    );
    v.push(p("GPS_GNSS_MODE", 0.0, "GNSS system configuration", "Bitmask for what GNSS system to use on the first GPS (all unchecked or zero to leave GPS as configured)").bits(&[(0, "GPS"), (1, "SBAS"), (2, "Galileo"), (3, "Beidou"), (4, "IMES"), (5, "QZSS"), (6, "GLONASS")]).adv());
    v.push(
        p(
            "GPS_AUTO_SWITCH",
            1.0,
            "Automatic Switchover Setting",
            "Automatic switchover to GPS reporting best lock",
        )
        .values(&[
            (0.0, "Use primary"),
            (1.0, "UseBest"),
            (2.0, "Blend"),
            (4.0, "Use primary if 3D fix or better"),
        ]),
    );
    v.push(
        p(
            "GPS_RATE_MS",
            200.0,
            "GPS update rate in milliseconds",
            "Controls how often the GPS should provide a position update.",
        )
        .units("ms")
        .range(50.0, 200.0)
        .values(&[(100.0, "10Hz"), (125.0, "8Hz"), (200.0, "5Hz")])
        .adv(),
    );
    v.push(p("GPS_HDOP_GOOD", 140.0, "GPS Hdop Good", "GPS Hdop value at or below this value represent a good position.  Used for pre-arm checks").range(100.0, 900.0));
    v.push(p("GPS_MIN_ELEV", -100.0, "Minimum elevation", "This sets the minimum elevation of satellites above the horizon for them to be used for navigation.").units("deg").range(-100.0, 90.0).adv());

    // --- Serial ports
    v.push(
        p(
            "SERIAL0_BAUD",
            115.0,
            "Serial0 baud rate",
            "The baud rate used on the USB console.",
        )
        .values(BAUDS),
    );
    v.push(
        p(
            "SERIAL0_PROTOCOL",
            2.0,
            "Console protocol selection",
            "Control what protocol to use on the console.",
        )
        .values(&[(1.0, "MAVLink1"), (2.0, "MAVLink2")])
        .reboot(),
    );
    for (n, proto, baud) in [
        (1, 2.0, 57.0),
        (2, 2.0, 57.0),
        (3, 5.0, 230.0),
        (4, 5.0, 38.0),
        (5, -1.0, 57.0),
        (6, -1.0, 57.0),
        (7, -1.0, 57.0),
    ] {
        v.push(
            p(
                &format!("SERIAL{n}_PROTOCOL"),
                proto,
                &format!("Serial{n} protocol selection"),
                &format!("Control what protocol to use on the Serial{n} port."),
            )
            .values(SERIAL_PROTOCOLS)
            .reboot(),
        );
        v.push(
            p(
                &format!("SERIAL{n}_BAUD"),
                baud,
                &format!("Serial {n} Baud Rate"),
                &format!("The baud rate used for Serial{n}."),
            )
            .values(BAUDS),
        );
        v.push(
            p(
                &format!("SERIAL{n}_OPTIONS"),
                0.0,
                &format!("Serial{n} options"),
                "Control over UART options.",
            )
            .bits(&[
                (0, "InvertRX"),
                (1, "InvertTX"),
                (2, "HalfDuplex"),
                (3, "SwapTXRX"),
                (4, "RX_PullDown"),
                (5, "RX_PullUp"),
                (6, "TX_PullDown"),
                (7, "TX_PullUp"),
                (8, "RX_NoDMA"),
                (9, "TX_NoDMA"),
                (10, "Don't forward mavlink to/from"),
                (11, "DisableFIFO"),
                (12, "Ignore Streamrate"),
            ])
            .adv(),
        );
    }

    // --- RC input
    for n in 1..=16 {
        v.push(p(&format!("RC{n}_MIN"), 1100.0, &format!("RC min PWM (ch {n})"), "RC minimum PWM pulse width in microseconds. Typically 1000 is lower limit, 1500 is neutral and 2000 is upper limit.").units("PWM").range(800.0, 2200.0).inc(1.0).adv());
        v.push(
            p(
                &format!("RC{n}_TRIM"),
                1500.0,
                &format!("RC trim PWM (ch {n})"),
                "RC trim (neutral) PWM pulse width in microseconds.",
            )
            .units("PWM")
            .range(800.0, 2200.0)
            .inc(1.0)
            .adv(),
        );
        v.push(
            p(
                &format!("RC{n}_MAX"),
                1900.0,
                &format!("RC max PWM (ch {n})"),
                "RC maximum PWM pulse width in microseconds.",
            )
            .units("PWM")
            .range(800.0, 2200.0)
            .inc(1.0)
            .adv(),
        );
        v.push(p(&format!("RC{n}_REVERSED"), 0.0, &format!("RC reversed (ch {n})"), "Reverse channel input. Set to 0 for normal operation. Set to 1 to reverse this input channel.").values(&[(0.0, "Normal"), (1.0, "Reversed")]).adv());
        v.push(
            p(
                &format!("RC{n}_DZ"),
                if n <= 4 { 20.0 } else { 0.0 },
                &format!("RC dead-zone (ch {n})"),
                "PWM dead zone in microseconds around trim or bottom",
            )
            .units("PWM")
            .range(0.0, 200.0)
            .adv(),
        );
        if n >= 5 {
            v.push(
                p(
                    &format!("RC{n}_OPTION"),
                    if n == 7 { 90.0 } else { 0.0 },
                    &format!("RC input option (ch {n})"),
                    "Function assigned to this RC channel",
                )
                .values(RC_OPTIONS),
            );
        }
    }
    v.push(
        p("RCMAP_ROLL", 1.0, "Roll channel", "Roll channel number.")
            .range(1.0, 16.0)
            .reboot(),
    );
    v.push(
        p("RCMAP_PITCH", 2.0, "Pitch channel", "Pitch channel number.")
            .range(1.0, 16.0)
            .reboot(),
    );
    v.push(
        p(
            "RCMAP_THROTTLE",
            3.0,
            "Throttle channel",
            "Throttle channel number.",
        )
        .range(1.0, 16.0)
        .reboot(),
    );
    v.push(
        p("RCMAP_YAW", 4.0, "Yaw channel", "Yaw channel number.")
            .range(1.0, 16.0)
            .reboot(),
    );
    v.push(
        p("RC_OPTIONS", 32.0, "RC options", "RC input options")
            .bits(&[
                (0, "Ignore RC Receiver"),
                (1, "Ignore MAVLink Overrides"),
                (2, "Ignore Receiver Failsafe bit"),
                (3, "FPort Pad"),
                (4, "Log RC input bytes"),
                (5, "Arming check throttle for 0 input"),
                (6, "Skip the arming check for neutral Roll/Pitch/Yaw sticks"),
                (7, "Allow Switch reverse"),
            ])
            .adv(),
    );

    // --- Servo outputs
    for n in 1..=16 {
        let func = if n <= 4 { 32.0 + n as f64 } else { 0.0 };
        v.push(
            p(
                &format!("SERVO{n}_FUNCTION"),
                func,
                &format!("Servo output function (ch {n})"),
                "Function assigned to this servo output",
            )
            .values(SERVO_FUNCTIONS)
            .reboot(),
        );
        v.push(
            p(
                &format!("SERVO{n}_MIN"),
                1100.0,
                &format!("Minimum PWM (ch {n})"),
                "minimum PWM pulse width in microseconds.",
            )
            .units("PWM")
            .range(500.0, 2200.0)
            .inc(1.0)
            .adv(),
        );
        v.push(
            p(
                &format!("SERVO{n}_MAX"),
                1900.0,
                &format!("Maximum PWM (ch {n})"),
                "maximum PWM pulse width in microseconds.",
            )
            .units("PWM")
            .range(800.0, 2200.0)
            .inc(1.0)
            .adv(),
        );
        v.push(
            p(
                &format!("SERVO{n}_TRIM"),
                1500.0,
                &format!("Trim PWM (ch {n})"),
                "Trim PWM pulse width in microseconds.",
            )
            .units("PWM")
            .range(800.0, 2200.0)
            .inc(1.0)
            .adv(),
        );
        v.push(
            p(
                &format!("SERVO{n}_REVERSED"),
                0.0,
                &format!("Servo reverse (ch {n})"),
                "Reverse servo operation.",
            )
            .values(&[(0.0, "Normal"), (1.0, "Reversed")])
            .adv(),
        );
    }
    v.push(
        p(
            "SERVO_RATE",
            50.0,
            "Servo default output rate",
            "Default output rate in Hz for all PWM outputs.",
        )
        .units("Hz")
        .range(25.0, 400.0)
        .adv(),
    );
    v.push(
        p(
            "SERVO_BLH_MASK",
            0.0,
            "BLHeli Channel Bitmask",
            "Enable of BLHeli pass-thru servo protocol support to specific channels.",
        )
        .bits(&[
            (0, "Channel1"),
            (1, "Channel2"),
            (2, "Channel3"),
            (3, "Channel4"),
            (4, "Channel5"),
            (5, "Channel6"),
            (6, "Channel7"),
            (7, "Channel8"),
        ])
        .reboot()
        .adv(),
    );

    // --- Rangefinder / optical flow / airspeed / OSD / CAN
    v.push(
        p(
            "RNGFND1_TYPE",
            0.0,
            "Rangefinder type",
            "Type of connected rangefinder",
        )
        .values(&[
            (0.0, "None"),
            (1.0, "Analog"),
            (2.0, "MaxbotixI2C"),
            (3.0, "LidarLite-I2C"),
            (5.0, "PWM"),
            (8.0, "LightWareI2C"),
            (9.0, "LightWareSerial"),
            (10.0, "MAVLink"),
            (11.0, "uLanding"),
            (15.0, "LidarLightV3HP"),
            (16.0, "MaxbotixSerial"),
            (17.0, "Benewake-TF02"),
            (20.0, "Benewake-TFmini"),
            (24.0, "DroneCAN"),
            (25.0, "BenewakeTFminiPlus-I2C"),
            (36.0, "Leddar One"),
        ])
        .reboot(),
    );
    v.push(
        p(
            "RNGFND1_MIN_CM",
            20.0,
            "Rangefinder minimum distance",
            "Minimum distance in centimeters that rangefinder can reliably read",
        )
        .units("cm")
        .inc(1.0),
    );
    v.push(
        p(
            "RNGFND1_MAX_CM",
            700.0,
            "Rangefinder maximum distance",
            "Maximum distance in centimeters that rangefinder can reliably read",
        )
        .units("cm")
        .inc(1.0),
    );
    v.push(
        p(
            "RNGFND1_ORIENT",
            25.0,
            "Rangefinder orientation",
            "Orientation of rangefinder",
        )
        .values(&[
            (0.0, "Forward"),
            (4.0, "Back"),
            (24.0, "Up"),
            (25.0, "Down"),
        ]),
    );
    v.push(p("RNGFND1_GNDCLEAR", 10.0, "Distance (in cm) from the range finder to the ground", "This parameter sets the expected range measurement(in cm) that the range finder should return when the vehicle is on the ground.").units("cm").range(5.0, 127.0));
    v.push(
        p(
            "FLOW_TYPE",
            0.0,
            "Optical flow sensor type",
            "Optical flow sensor type",
        )
        .values(&[
            (0.0, "None"),
            (1.0, "PX4Flow"),
            (2.0, "Pixart"),
            (3.0, "Bebop"),
            (4.0, "CXOF"),
            (5.0, "MAVLink"),
            (6.0, "DroneCAN"),
            (7.0, "MSP"),
            (8.0, "UPFLOW"),
        ])
        .reboot(),
    );
    v.push(p("FLOW_FXSCALER", 0.0, "X axis optical flow scale factor correction", "This sets the parts per thousand scale factor correction applied to the flow sensor X axis optical rate.").range(-800.0, 800.0).inc(1.0));
    v.push(p("FLOW_FYSCALER", 0.0, "Y axis optical flow scale factor correction", "This sets the parts per thousand scale factor correction applied to the flow sensor Y axis optical rate.").range(-800.0, 800.0).inc(1.0));
    v.push(p("FLOW_ORIENT_YAW", 0.0, "Flow sensor yaw alignment", "Specifies the number of centi-degrees that the flow sensor is yawed relative to the vehicle.").units("cdeg").range(-17999.0, 18000.0).inc(10.0));
    v.push(
        p(
            "ARSPD_TYPE",
            0.0,
            "Airspeed type",
            "Type of airspeed sensor",
        )
        .values(&[
            (0.0, "None"),
            (1.0, "I2C-MS4525D0"),
            (2.0, "Analog"),
            (3.0, "I2C-MS5525"),
            (6.0, "I2C-SDP3X"),
            (8.0, "UAVCAN"),
            (11.0, "DLVR-10in"),
        ])
        .reboot(),
    );
    v.push(
        p(
            "ARSPD_USE",
            0.0,
            "Airspeed use",
            "Enables airspeed use for automatic throttle modes and replaces control from THR_TRIM.",
        )
        .values(&[
            (0.0, "DoNotUse"),
            (1.0, "Use"),
            (2.0, "UseWhenZeroThrottle"),
        ]),
    );
    v.push(
        p(
            "ARSPD_RATIO",
            1.9936,
            "Airspeed ratio",
            "Calibrates pitot tube pressure to velocity.",
        )
        .inc(0.1)
        .adv(),
    );
    v.push(p("OSD_TYPE", 0.0, "OSD type", "OSD type. TXONLY makes the OSD parameter selection available to other modules even if there is no native OSD support on the board").values(&[(0.0, "None"), (1.0, "MAX7456"), (2.0, "SITL"), (3.0, "MSP"), (4.0, "TXONLY"), (5.0, "MSP_DISPLAYPORT")]).reboot());
    v.push(
        p(
            "OSD_CHAN",
            0.0,
            "Screen switch transmitter channel",
            "This sets the channel used to switch different OSD screens.",
        )
        .values(&[
            (0.0, "Disable"),
            (5.0, "Chan5"),
            (6.0, "Chan6"),
            (7.0, "Chan7"),
            (8.0, "Chan8"),
        ]),
    );
    v.push(
        p(
            "OSD_UNITS",
            0.0,
            "Display Units",
            "Sets the units to use in displaying items",
        )
        .values(&[
            (0.0, "Metric"),
            (1.0, "Imperial"),
            (2.0, "SI"),
            (3.0, "Aviation"),
        ]),
    );
    v.push(
        p(
            "CAN_P1_DRIVER",
            0.0,
            "Index of virtual driver to be used with physical CAN interface",
            "Enabling this option enables use of CAN buses.",
        )
        .values(&[
            (0.0, "Disabled"),
            (1.0, "First driver"),
            (2.0, "Second driver"),
        ])
        .reboot(),
    );
    v.push(
        p(
            "CAN_P1_BITRATE",
            1000000.0,
            "Bitrate of CAN interface",
            "Bit rate can be set up to from 10000 to 1000000",
        )
        .range(10000.0, 1000000.0)
        .adv(),
    );
    v.push(
        p(
            "CAN_D1_PROTOCOL",
            1.0,
            "Enable use of specific protocol over virtual driver",
            "Enabling this option starts selected protocol that will use this virtual driver",
        )
        .values(&[
            (0.0, "Disabled"),
            (1.0, "DroneCAN"),
            (4.0, "PiccoloCAN"),
            (6.0, "EFI_NWPMU"),
            (7.0, "USD1"),
            (8.0, "KDECAN"),
            (10.0, "Scripting"),
        ])
        .reboot(),
    );
    v.push(
        p(
            "CAN_D1_UC_NODE",
            10.0,
            "Own node ID",
            "DroneCAN node ID used by the driver itself on this network",
        )
        .range(1.0, 125.0)
        .reboot()
        .adv(),
    );

    // --- Logging / misc
    v.push(
        p(
            "LOG_BITMASK",
            176126.0,
            "Log bitmask",
            "Bitmap of what on-board log types to enable.",
        )
        .bits(&[
            (0, "ATTITUDE_FAST"),
            (1, "ATTITUDE_MED"),
            (2, "GPS"),
            (3, "PM"),
            (4, "CTUN"),
            (5, "NTUN"),
            (6, "RCIN"),
            (7, "IMU"),
            (8, "CMD"),
            (9, "CURRENT"),
            (10, "RCOUT"),
            (11, "OPTFLOW"),
            (12, "PID"),
            (13, "COMPASS"),
            (14, "INAV"),
            (15, "CAMERA"),
            (17, "MOTBATT"),
            (18, "IMU_FAST"),
            (19, "IMU_RAW"),
            (20, "VideoStabilization"),
            (21, "FFT"),
        ]),
    );
    v.push(
        p(
            "LOG_BACKEND_TYPE",
            1.0,
            "AP_Logger Backend Storage type",
            "Bitmap of what Logger backend types to enable.",
        )
        .bits(&[(0, "File"), (1, "MAVLink"), (2, "Block")])
        .reboot(),
    );
    v.push(p("LOG_DISARMED", 0.0, "Enable logging while disarmed", "If LOG_DISARMED is set to 1 then logging will be enabled at all times including when disarmed.").values(&[(0.0, "Disabled"), (1.0, "Enabled"), (2.0, "Disabled on USB connection"), (3.0, "Discard log on reboot if never armed")]));
    v.push(p("SYSID_THISMAV", 1.0, "MAVLink system ID of this vehicle", "Allows setting an individual MAVLink system id for this vehicle to distinguish it from others on the same network").range(1.0, 255.0));
    v.push(
        p(
            "SYSID_MYGCS",
            255.0,
            "My ground station number",
            "Allows restricting radio overrides to only come from my ground station",
        )
        .range(1.0, 255.0)
        .adv(),
    );
    v.push(
        p(
            "BRD_SAFETYENABLE",
            1.0,
            "Enable use of safety arming switch",
            "This controls the default state of the safety switch at startup.",
        )
        .values(&[(0.0, "Disabled"), (1.0, "Enabled")])
        .reboot(),
    );
    v.push(
        p(
            "BRD_BOOT_DELAY",
            0.0,
            "Boot delay",
            "This adds a delay in milliseconds to boot to ensure peripherals initialise fully",
        )
        .units("ms")
        .range(0.0, 10000.0)
        .adv(),
    );
    v.push(
        p(
            "SCR_ENABLE",
            0.0,
            "Enable Scripting",
            "Controls if scripting is enabled",
        )
        .values(&[(0.0, "None"), (1.0, "Lua Scripts")])
        .reboot(),
    );
    v.push(
        p(
            "SCR_HEAP_SIZE",
            43008.0,
            "Scripting Heap Size",
            "Amount of memory available for scripting",
        )
        .range(1024.0, 1048576.0)
        .inc(1024.0)
        .reboot()
        .adv(),
    );
    v.push(p("TERRAIN_ENABLE", 1.0, "Terrain data enable", "enable terrain data. This enables the vehicle storing a database of terrain data on the SD card.").values(&[(0.0, "Disable"), (1.0, "Enable")]));
    v.push(
        p(
            "TERRAIN_SPACING",
            100.0,
            "Terrain grid spacing",
            "Distance between terrain grid points in meters.",
        )
        .units("m")
        .inc(1.0),
    );
    v.push(
        p(
            "AVOID_ENABLE",
            3.0,
            "Avoidance control enable/disable",
            "Enabled/disable avoidance input sources",
        )
        .bits(&[
            (0, "UseFence"),
            (1, "UseProximitySensor"),
            (2, "UseBeaconFence"),
        ]),
    );
    v.push(
        p(
            "PRX1_TYPE",
            0.0,
            "Proximity type",
            "What type of proximity sensor is connected",
        )
        .values(&[
            (0.0, "None"),
            (2.0, "MAVLink"),
            (3.0, "TeraRangerTower"),
            (4.0, "RangeFinder"),
            (5.0, "RPLidarA2"),
            (7.0, "LightwareSF40c"),
            (8.0, "LightwareSF45B"),
            (10.0, "SITL"),
            (12.0, "AirSimSITL"),
            (13.0, "CygbotD1"),
            (14.0, "DroneCAN"),
        ])
        .reboot(),
    );
    v.push(
        p(
            "ACRO_RP_RATE",
            360.0,
            "Acro Roll and Pitch Rate",
            "Acro mode maximum roll and pitch rate.",
        )
        .units("deg/s")
        .range(1.0, 1080.0)
        .inc(1.0),
    );
    v.push(
        p(
            "ACRO_Y_RATE",
            202.5,
            "Acro Yaw Rate",
            "Acro mode maximum yaw rate.",
        )
        .units("deg/s")
        .range(1.0, 360.0)
        .inc(1.0),
    );
    v.push(
        p(
            "CIRCLE_RADIUS",
            1000.0,
            "Circle Radius",
            "Defines the radius of the circle the vehicle will fly when in Circle flight mode",
        )
        .units("cm")
        .range(0.0, 200000.0)
        .inc(100.0),
    );
    v.push(p("CIRCLE_RATE", 20.0, "Circle rate", "Circle mode's turn rate in deg/sec.  Positive to turn clockwise, negative for counter clockwise").units("deg/s").range(-90.0, 90.0).inc(1.0));
    v.push(p("TUNE", 0.0, "Channel 6 Tuning", "Controls which parameters (normally PID gains) are being tuned with transmitter's channel 6 knob").values(&[(0.0, "None"), (1.0, "Stab Roll/Pitch kP"), (4.0, "Rate Roll/Pitch kP"), (5.0, "Rate Roll/Pitch kI"), (21.0, "Rate Roll/Pitch kD"), (3.0, "Stab Yaw kP"), (6.0, "Rate Yaw kP"), (26.0, "Rate Yaw kD"), (14.0, "Altitude Hold kP"), (7.0, "Throttle Rate kP"), (34.0, "Throttle Accel kP"), (35.0, "Throttle Accel kI"), (36.0, "Throttle Accel kD"), (12.0, "Loiter Pos kP"), (22.0, "Velocity XY kP"), (28.0, "Velocity XY kI"), (10.0, "WP Speed"), (25.0, "Acro RollPitch kP"), (40.0, "Acro Yaw kP"), (45.0, "RC Feel"), (38.0, "Declination"), (39.0, "Circle Rate")]));
    v.push(p("TUNE_MIN", 0.0, "Tuning minimum", "Minimum value that the parameter currently being tuned with the transmitter's channel 6 knob will be set to"));
    v.push(p("TUNE_MAX", 0.0, "Tuning maximum", "Maximum value that the parameter currently being tuned with the transmitter's channel 6 knob will be set to"));
    v.push(
        p(
            "DISARM_DELAY",
            10.0,
            "Disarm delay",
            "Delay before automatic disarm in seconds. A value of zero disables auto disarm.",
        )
        .units("s")
        .range(0.0, 127.0),
    );
    v.push(
        p(
            "RELAY1_PIN",
            54.0,
            "First Relay Pin",
            "Digital pin number for first relay control.",
        )
        .values(&[
            (-1.0, "Disabled"),
            (50.0, "AUXOUT1"),
            (51.0, "AUXOUT2"),
            (54.0, "AUXOUT5"),
            (55.0, "AUXOUT6"),
        ]),
    );
    v.push(
        p(
            "RELAY2_PIN",
            55.0,
            "Second Relay Pin",
            "Digital pin number for 2nd relay control.",
        )
        .values(&[(-1.0, "Disabled"), (54.0, "AUXOUT5"), (55.0, "AUXOUT6")]),
    );
    v.push(
        p(
            "NTF_LED_TYPES",
            199.0,
            "LED Driver Types",
            "Controls what types of LEDs will be enabled",
        )
        .bits(&[
            (0, "Built-in LED"),
            (1, "Internal ToshibaLED"),
            (2, "External ToshibaLED"),
            (3, "External PCA9685"),
            (4, "Oreo LED"),
            (5, "DroneCAN"),
            (6, "NCP5623 External"),
            (7, "NCP5623 Internal"),
            (8, "NeoPixel"),
            (9, "ProfiLED"),
        ]),
    );
    v.push(
        p(
            "NTF_BUZZ_VOLUME",
            100.0,
            "Buzzer volume",
            "Control the volume of the buzzer",
        )
        .units("%")
        .range(0.0, 100.0),
    );
    v.push(
        p(
            "STAT_RUNTIME",
            12345.0,
            "Total RunTime",
            "Total time autopilot has run",
        )
        .units("s")
        .adv(),
    );
    v.push(
        p(
            "STAT_FLTTIME",
            5432.0,
            "Total FlightTime",
            "Total FlightTime (seconds)",
        )
        .units("s")
        .adv(),
    );
    v.push(
        p(
            "STAT_BOOTCNT",
            87.0,
            "Boot Count",
            "Number of times board has been booted",
        )
        .adv(),
    );
    v.push(
        p(
            "FORMAT_VERSION",
            120.0,
            "Eeprom format version number",
            "This value is incremented when changes are made to the eeprom format",
        )
        .adv(),
    );

    v
}

fn modes(vt: VehicleType) -> Vec<(f64, &'static str)> {
    vt.mode_table()
        .iter()
        .map(|(n, s)| (*n as f64, *s))
        .collect()
}

/// Parameter groups that only exist on multicopters.
const COPTER_ONLY: [&str; 16] = [
    "ATC_",
    "PSC_",
    "MOT_",
    "WPNAV_",
    "LOIT_",
    "PILOT_",
    "FRAME_",
    "LAND_",
    "ACRO_",
    "CIRCLE_",
    "RTL_",
    "FLTMODE",
    "SIMPLE",
    "SUPER_SIMPLE",
    "TUNE",
    "FS_",
];

fn set(v: &mut [P], name: &str, value: f64) {
    for x in v.iter_mut().filter(|x| x.name == name) {
        x.value = value;
        x.meta.default = Some(value);
    }
}

fn mode_slots(
    v: &mut Vec<P>,
    vt: VehicleType,
    prefix: &str,
    ch_name: &str,
    ch: f64,
    defaults: [f64; 6],
) {
    let mv = modes(vt);
    for (i, def) in defaults.iter().enumerate() {
        let n = i + 1;
        v.push(
            p(
                &format!("{prefix}{n}"),
                *def,
                &format!("Mode {n}"),
                &format!("Flight mode for switch position {n} of {ch_name}"),
            )
            .values(&mv),
        );
    }
    v.push(
        p(
            ch_name,
            ch,
            "Mode channel",
            "RC Channel to use for driving mode control",
        )
        .values(&[
            (0.0, "Disabled"),
            (5.0, "Channel5"),
            (6.0, "Channel6"),
            (7.0, "Channel7"),
            (8.0, "Channel8"),
        ])
        .adv(),
    );
}

fn heli(v: &mut Vec<P>) {
    set(v, "FRAME_CLASS", 6.0);
    v.push(p("H_SW_TYPE", 3.0, "Swashplate Type", "H3 is generic, three-servo only. H3_120/H3_140 plates have Motor1 left side, Motor2 right side, Motor3 elevator in rear.").values(&[(0.0, "H3 Generic"), (1.0, "H1 non-CCPM"), (2.0, "H3_140"), (3.0, "H3_120"), (4.0, "H4_90"), (5.0, "H4_45")]));
    v.push(
        p(
            "H_COL_MIN",
            1250.0,
            "Minimum Collective Pitch",
            "Lowest possible servo position in PWM microseconds for the swashplate",
        )
        .units("PWM")
        .range(1000.0, 2000.0),
    );
    v.push(
        p(
            "H_COL_MAX",
            1750.0,
            "Maximum Collective Pitch",
            "Highest possible servo position in PWM microseconds for the swashplate",
        )
        .units("PWM")
        .range(1000.0, 2000.0),
    );
    v.push(
        p(
            "H_COL_HOVER",
            0.5,
            "Collective Hover Value",
            "Collective needed to hover expressed as a number from 0 to 1",
        )
        .range(0.3, 0.8),
    );
    v.push(
        p(
            "H_CYC_MAX",
            2500.0,
            "Maximum Cyclic Pitch Angle",
            "Maximum cyclic pitch angle of the swash plate",
        )
        .units("cdeg")
        .range(0.0, 4500.0),
    );
    v.push(
        p(
            "H_RSC_MODE",
            2.0,
            "Rotor Speed Control Mode",
            "Selects the type of rotor speed control used",
        )
        .values(&[
            (1.0, "RC Passthrough"),
            (2.0, "External Gov SetPoint"),
            (3.0, "Throttle Curve"),
            (4.0, "Governor"),
        ]),
    );
    v.push(
        p(
            "H_RSC_SETPOINT",
            70.0,
            "External Motor Governor Setpoint",
            "Throttle (HeliRSC Servo) output in percent to the external motor governor",
        )
        .units("%")
        .range(0.0, 100.0),
    );
    v.push(
        p(
            "H_RSC_RUNUP_TIME",
            10.0,
            "Rotor Runup Time",
            "Actual time in seconds for the main rotor to reach full speed",
        )
        .units("s")
        .range(0.0, 60.0),
    );
    v.push(
        p(
            "H_RSC_RAMP_TIME",
            1.0,
            "Throttle Ramp Time",
            "Time in seconds for throttle to ramp from ground idle to flight idle throttle setting",
        )
        .units("s")
        .range(0.0, 60.0),
    );
    v.push(
        p("H_TAIL_TYPE", 0.0, "Tail Type", "Tail type selection").values(&[
            (0.0, "Servo only"),
            (1.0, "Servo with ExtGyro"),
            (2.0, "DirectDrive VarPitch"),
            (3.0, "DirectDrive FixedPitch CW"),
            (4.0, "DirectDrive FixedPitch CCW"),
        ]),
    );
    v.push(
        p(
            "H_SV_MAN",
            0.0,
            "Manual Servo Mode",
            "Manual servo override for swash set-up",
        )
        .values(&[
            (0.0, "Disabled"),
            (1.0, "Passthrough"),
            (2.0, "Max collective"),
            (3.0, "Mid collective"),
            (4.0, "Min collective"),
        ]),
    );
    v.push(
        p(
            "H_GYR_GAIN",
            350.0,
            "External Gyro Gain",
            "PWM in microseconds sent to external gyro on ch7 when tail type is Servo w/ ExtGyro",
        )
        .units("PWM")
        .range(0.0, 1000.0),
    );
}

fn plane(v: &mut Vec<P>, quad: bool) {
    let vt = if quad {
        VehicleType::QuadPlane
    } else {
        VehicleType::Plane
    };
    mode_slots(
        v,
        vt,
        "FLTMODE",
        "FLTMODE_CH",
        8.0,
        [10.0, 11.0, 12.0, 5.0, 2.0, 0.0],
    );
    let tecs: [(&str, f64, &str, &str, &str, f64, f64); 10] = [
        (
            "TECS_CLMB_MAX",
            5.0,
            "Maximum Climb Rate",
            "Maximum demanded climb rate. Do not set higher than the climb speed at THR_MAX at TRIM_ARSPD_CM.",
            "m/s",
            0.1,
            20.0,
        ),
        (
            "TECS_SINK_MIN",
            2.0,
            "Minimum Sink Rate",
            "Minimum sink rate when at THR_MIN and TRIM_ARSPD_CM.",
            "m/s",
            0.1,
            10.0,
        ),
        (
            "TECS_SINK_MAX",
            5.0,
            "Maximum Descent Rate",
            "Maximum demanded descent rate.",
            "m/s",
            0.0,
            20.0,
        ),
        (
            "TECS_TIME_CONST",
            5.0,
            "Controller time constant",
            "Time constant of the TECS control algorithm. Smaller values make it faster to respond.",
            "s",
            3.0,
            10.0,
        ),
        (
            "TECS_THR_DAMP",
            0.5,
            "Controller throttle damping",
            "Damping gain for throttle demand loop.",
            "",
            0.1,
            1.0,
        ),
        (
            "TECS_INTEG_GAIN",
            0.1,
            "Controller integrator",
            "Integrator gain to trim out long-term speed and height errors.",
            "",
            0.0,
            0.5,
        ),
        (
            "TECS_PTCH_DAMP",
            0.3,
            "Controller pitch damping",
            "Damping gain for pitch control from TECS control.",
            "",
            0.1,
            1.0,
        ),
        (
            "TECS_SPDWEIGHT",
            1.0,
            "Weighting applied to speed control",
            "Mixing of pitch and throttle correction for height and airspeed errors.",
            "",
            0.0,
            2.0,
        ),
        (
            "TECS_PITCH_MAX",
            15.0,
            "Maximum pitch in auto flight",
            "Overrides LIM_PITCH_MAX in automatic throttle modes.",
            "deg",
            0.0,
            45.0,
        ),
        (
            "TECS_PITCH_MIN",
            -15.0,
            "Minimum pitch in auto flight",
            "Overrides LIM_PITCH_MIN in automatic throttle modes.",
            "deg",
            -45.0,
            0.0,
        ),
    ];
    for (n, val, d, desc, u, lo, hi) in tecs {
        v.push(p(n, val, d, desc).units(u).range(lo, hi));
    }
    v.push(
        p(
            "NAVL1_PERIOD",
            17.0,
            "L1 control period",
            "Period in seconds of L1 tracking loop. Must be increased for slower aircraft.",
        )
        .units("s")
        .range(1.0, 60.0)
        .inc(1.0),
    );
    v.push(
        p(
            "NAVL1_DAMPING",
            0.75,
            "L1 control damping ratio",
            "Damping ratio for L1 control.",
        )
        .range(0.6, 1.0)
        .inc(0.05),
    );
    v.push(
        p(
            "NAVL1_XTRACK_I",
            0.02,
            "L1 control crosstrack integrator gain",
            "Crosstrack error integrator gain.",
        )
        .range(0.0, 0.1),
    );
    for (axis, pre) in [("Roll", "RLL_RATE"), ("Pitch", "PTCH_RATE")] {
        v.push(
            p(
                &format!("{pre}_P"),
                0.08,
                &format!("{axis} axis rate controller P gain"),
                "Converts the difference between desired and actual rate into a motor speed output",
            )
            .range(0.0, 0.35),
        );
        v.push(
            p(
                &format!("{pre}_I"),
                0.15,
                &format!("{axis} axis rate controller I gain"),
                "Corrects long-term difference in desired and actual rate",
            )
            .range(0.0, 0.6),
        );
        v.push(
            p(
                &format!("{pre}_D"),
                0.003,
                &format!("{axis} axis rate controller D gain"),
                "Compensates for short-term change in desired and actual rate",
            )
            .range(0.0, 0.03),
        );
        v.push(
            p(
                &format!("{pre}_FF"),
                0.35,
                &format!("{axis} axis rate controller feed forward"),
                "Feed forward from desired rate to output",
            )
            .range(0.0, 3.0),
        );
        v.push(
            p(
                &format!("{pre}_IMAX"),
                0.666,
                &format!("{axis} axis rate controller I gain maximum"),
                "Constrains the maximum output of the I term",
            )
            .range(0.0, 1.0),
        );
    }
    v.push(
        p(
            "RLL2SRV_TCONST",
            0.5,
            "Roll Time Constant",
            "Time constant in seconds from demanded to achieved roll angle.",
        )
        .units("s")
        .range(0.4, 1.0),
    );
    v.push(
        p(
            "PTCH2SRV_TCONST",
            0.5,
            "Pitch Time Constant",
            "Time constant in seconds from demanded to achieved pitch angle.",
        )
        .units("s")
        .range(0.4, 1.0),
    );
    v.push(
        p(
            "YAW2SRV_DAMP",
            0.0,
            "Yaw damping",
            "Gain from yaw rate to rudder.",
        )
        .range(0.0, 2.0),
    );
    v.push(
        p(
            "ARSPD_FBW_MIN",
            9.0,
            "Minimum Airspeed",
            "Minimum airspeed demanded in automatic throttle modes.",
        )
        .units("m/s")
        .range(5.0, 100.0),
    );
    v.push(
        p(
            "ARSPD_FBW_MAX",
            22.0,
            "Maximum Airspeed",
            "Maximum airspeed demanded in automatic throttle modes.",
        )
        .units("m/s")
        .range(5.0, 100.0),
    );
    v.push(
        p(
            "TRIM_ARSPD_CM",
            1200.0,
            "Target airspeed",
            "Target airspeed in cm/s in automatic throttle modes.",
        )
        .units("cm/s"),
    );
    v.push(
        p(
            "TRIM_THROTTLE",
            45.0,
            "Throttle cruise percentage",
            "Target percentage of throttle to apply for normal flight",
        )
        .units("%")
        .range(0.0, 100.0),
    );
    v.push(
        p(
            "THR_MAX",
            100.0,
            "Maximum Throttle",
            "Maximum throttle percentage used in all modes except manual",
        )
        .units("%")
        .range(0.0, 100.0),
    );
    v.push(
        p(
            "THR_MIN",
            0.0,
            "Minimum Throttle",
            "Minimum throttle percentage used in all modes except manual",
        )
        .units("%")
        .range(-100.0, 100.0),
    );
    v.push(
        p(
            "LIM_ROLL_CD",
            4500.0,
            "Maximum Bank Angle",
            "Maximum bank angle commanded in modes with stabilized limits.",
        )
        .units("cdeg")
        .range(0.0, 9000.0),
    );
    v.push(
        p(
            "LIM_PITCH_MAX",
            2000.0,
            "Maximum Pitch Angle",
            "Maximum pitch up angle commanded in modes with stabilized limits.",
        )
        .units("cdeg")
        .range(0.0, 9000.0),
    );
    v.push(
        p(
            "LIM_PITCH_MIN",
            -2500.0,
            "Minimum Pitch Angle",
            "Maximum pitch down angle commanded in modes with stabilized limits",
        )
        .units("cdeg")
        .range(-9000.0, 0.0),
    );
    v.push(
        p(
            "THR_FAILSAFE",
            1.0,
            "Throttle and RC Failsafe Enable",
            "Enables failsafe on throttle PWM below THR_FS_VALUE",
        )
        .values(&[
            (0.0, "Disabled"),
            (1.0, "Enabled"),
            (2.0, "EnabledNoFailsafe"),
        ]),
    );
    v.push(
        p(
            "THR_FS_VALUE",
            950.0,
            "Throttle Failsafe Value",
            "PWM level on the throttle channel below which failsafe triggers",
        )
        .units("PWM")
        .range(925.0, 2200.0),
    );
    v.push(
        p(
            "FS_SHORT_ACTN",
            0.0,
            "Short failsafe action",
            "Action on short (1.5 s) failsafe",
        )
        .values(&[
            (0.0, "CIRCLE/no change"),
            (1.0, "CIRCLE"),
            (2.0, "FBWA at zero throttle"),
            (3.0, "Disable"),
            (4.0, "FBWB"),
        ]),
    );
    v.push(
        p(
            "FS_LONG_ACTN",
            1.0,
            "Long failsafe action",
            "Action on long failsafe",
        )
        .values(&[
            (0.0, "Continue"),
            (1.0, "ReturnToLaunch"),
            (2.0, "Glide"),
            (3.0, "Deploy Parachute"),
            (4.0, "Auto"),
        ]),
    );
    v.push(
        p(
            "FS_LONG_TIMEOUT",
            5.0,
            "Long failsafe timeout",
            "Seconds of lost RC/GCS before long failsafe",
        )
        .units("s")
        .range(1.0, 300.0),
    );
    v.push(
        p(
            "ALT_HOLD_RTL",
            10000.0,
            "RTL altitude",
            "Target altitude above home for RTL mode",
        )
        .units("cm"),
    );
    v.push(
        p(
            "WP_RADIUS",
            90.0,
            "Waypoint Radius",
            "Distance from a waypoint at which it is considered reached",
        )
        .units("m")
        .range(1.0, 32767.0),
    );
    v.push(
        p(
            "WP_LOITER_RAD",
            60.0,
            "Waypoint Loiter Radius",
            "Radius used for loiter waypoints and Loiter mode",
        )
        .units("m")
        .range(-32767.0, 32767.0),
    );
    for (n, f) in [(1, 4.0), (2, 19.0), (3, 70.0), (4, 21.0)] {
        set(v, &format!("SERVO{n}_FUNCTION"), f);
    }
    if quad {
        v.push(
            p(
                "Q_ENABLE",
                1.0,
                "Enable QuadPlane",
                "Enables QuadPlane functionality",
            )
            .values(&[(0.0, "Disable"), (1.0, "Enable"), (2.0, "Enable VTOL AUTO")])
            .reboot(),
        );
        v.push(
            p(
                "Q_FRAME_CLASS",
                1.0,
                "Frame Class",
                "Controls major frame class for multicopter component",
            )
            .values(&[
                (1.0, "Quad"),
                (2.0, "Hexa"),
                (3.0, "Octa"),
                (4.0, "OctaQuad"),
                (5.0, "Y6"),
                (7.0, "Tri"),
                (10.0, "Tailsitter"),
                (12.0, "DodecaHexa"),
                (14.0, "Deca"),
            ])
            .reboot(),
        );
        v.push(
            p(
                "Q_FRAME_TYPE",
                1.0,
                "Frame Type (+, X or V)",
                "Controls motor mixing for multicopter component",
            )
            .values(&[
                (0.0, "Plus"),
                (1.0, "X"),
                (2.0, "V"),
                (3.0, "H"),
                (10.0, "Y6B"),
                (11.0, "Y6F"),
                (12.0, "BetaFlightX"),
                (13.0, "DJIX"),
                (14.0, "ClockwiseX"),
            ])
            .reboot(),
        );
        v.push(
            p(
                "Q_ASSIST_SPEED",
                12.0,
                "Quadplane assistance speed",
                "Airspeed below which the VTOL motors assist",
            )
            .units("m/s")
            .range(0.0, 100.0),
        );
        v.push(
            p(
                "Q_TRANSITION_MS",
                5000.0,
                "Transition time",
                "Transition time from VTOL to forward flight",
            )
            .units("ms")
            .range(500.0, 30000.0),
        );
        v.push(
            p(
                "Q_RTL_MODE",
                0.0,
                "VTOL RTL mode",
                "Use QRTL instead of RTL",
            )
            .values(&[
                (0.0, "Disabled"),
                (1.0, "Enabled"),
                (2.0, "VTOL approach"),
                (3.0, "QRTL Always"),
            ]),
        );
        v.push(
            p(
                "Q_M_SPIN_MIN",
                0.15,
                "Motor Spin minimum",
                "Point at which the thrust starts expressed as a number from 0 to 1",
            )
            .range(0.0, 0.3),
        );
        v.push(
            p(
                "Q_A_RAT_RLL_P",
                0.25,
                "Q Roll axis rate controller P gain",
                "VTOL roll rate P",
            )
            .range(0.01, 0.5),
        );
        v.push(
            p(
                "Q_A_RAT_PIT_P",
                0.25,
                "Q Pitch axis rate controller P gain",
                "VTOL pitch rate P",
            )
            .range(0.01, 0.5),
        );
        for n in 5..=8 {
            set(v, &format!("SERVO{n}_FUNCTION"), 28.0 + n as f64);
        }
    }
}

fn rover(v: &mut Vec<P>) {
    mode_slots(
        v,
        VehicleType::Rover,
        "MODE",
        "MODE_CH",
        8.0,
        [0.0, 10.0, 11.0, 4.0, 3.0, 15.0],
    );
    v.push(
        p("FRAME_CLASS", 1.0, "Frame Class", "Frame Class")
            .values(&[
                (0.0, "Undefined"),
                (1.0, "Rover"),
                (2.0, "Boat"),
                (3.0, "BalanceBot"),
            ])
            .reboot(),
    );
    for (n, val, d, desc, lo, hi) in [
        (
            "ATC_STR_RAT_P",
            0.2,
            "Steering control rate P gain",
            "Converts the turn rate error (in radians/sec) to a steering control output",
            0.0,
            2.0,
        ),
        (
            "ATC_STR_RAT_I",
            0.2,
            "Steering control I gain",
            "Corrects long term error between the desired turn rate and actual",
            0.0,
            2.0,
        ),
        (
            "ATC_STR_RAT_D",
            0.0,
            "Steering control D gain",
            "Compensates for short-term change in desired turn rate vs actual",
            0.0,
            0.4,
        ),
        (
            "ATC_STR_RAT_FF",
            0.2,
            "Steering control feed forward",
            "Steering control feed forward",
            0.0,
            3.0,
        ),
        (
            "ATC_STR_RAT_MAX",
            120.0,
            "Steering control rotation rate maximum",
            "Rotation rate maximum in deg/s",
            0.0,
            1000.0,
        ),
        (
            "ATC_STR_ACC_MAX",
            120.0,
            "Steering control angular acceleration maximum",
            "Angular acceleration maximum in deg/s/s",
            0.0,
            1000.0,
        ),
        (
            "ATC_SPEED_P",
            0.2,
            "Speed control P gain",
            "Converts the error between the desired speed (in m/s) and actual speed to a motor output",
            0.01,
            2.0,
        ),
        (
            "ATC_SPEED_I",
            0.2,
            "Speed control I gain",
            "Corrects long-term error between the desired speed and actual speed",
            0.0,
            2.0,
        ),
        (
            "ATC_SPEED_D",
            0.0,
            "Speed control D gain",
            "Compensates for short-term change in desired speed vs actual",
            0.0,
            0.4,
        ),
        (
            "ATC_ACCEL_MAX",
            1.0,
            "Speed control acceleration maximum",
            "Speed control acceleration (and deceleration) maximum in m/s/s",
            0.0,
            10.0,
        ),
        (
            "CRUISE_SPEED",
            2.0,
            "Target cruise speed in auto modes",
            "The target speed in auto missions",
            0.0,
            100.0,
        ),
        (
            "CRUISE_THROTTLE",
            50.0,
            "Base throttle percentage in auto",
            "The base throttle percentage to use in auto mode",
            0.0,
            100.0,
        ),
        (
            "WP_SPEED",
            2.0,
            "Waypoint speed default",
            "Default waypoint speed (0 = use CRUISE_SPEED)",
            0.0,
            100.0,
        ),
        (
            "WP_RADIUS",
            2.0,
            "Waypoint radius",
            "The distance in meters from a waypoint when we consider the waypoint has been reached",
            0.0,
            100.0,
        ),
        (
            "TURN_MAX_G",
            0.6,
            "Turning maximum G force",
            "The maximum turning acceleration (in units of gravities)",
            0.1,
            10.0,
        ),
        (
            "PIVOT_TURN_ANGLE",
            60.0,
            "Pivot turn angle",
            "Navigation angle threshold in degrees to switch to pivot steering",
            0.0,
            360.0,
        ),
        (
            "MOT_THR_MIN",
            0.0,
            "Throttle minimum",
            "Throttle minimum percentage the autopilot will apply",
            0.0,
            20.0,
        ),
        (
            "MOT_THR_MAX",
            100.0,
            "Throttle maximum",
            "Throttle maximum percentage the autopilot will apply",
            30.0,
            100.0,
        ),
        (
            "MOT_SLEWRATE",
            100.0,
            "Throttle slew rate",
            "Throttle slew rate as a percentage of total range per second",
            0.0,
            1000.0,
        ),
        (
            "FS_TIMEOUT",
            1.5,
            "Failsafe timeout",
            "How long a failsafe event needs to persist before triggering",
            1.0,
            100.0,
        ),
    ] {
        v.push(p(n, val, d, desc).range(lo, hi));
    }
    v.push(
        p(
            "FS_ACTION",
            2.0,
            "Failsafe Action",
            "What to do on a failsafe event",
        )
        .values(&[
            (0.0, "Nothing"),
            (1.0, "RTL"),
            (2.0, "Hold"),
            (3.0, "SmartRTL or RTL"),
            (4.0, "SmartRTL or Hold"),
        ]),
    );
    v.push(
        p(
            "FS_THR_ENABLE",
            1.0,
            "Throttle Failsafe Enable",
            "Throttle failsafe",
        )
        .values(&[
            (0.0, "Disabled"),
            (1.0, "Enabled"),
            (2.0, "Enabled Continue with Mission in Auto"),
        ]),
    );
    v.push(
        p(
            "NAVL1_PERIOD",
            8.0,
            "L1 control period",
            "Period in seconds of L1 tracking loop",
        )
        .units("s")
        .range(1.0, 60.0),
    );
    set(v, "SERVO1_FUNCTION", 26.0);
    set(v, "SERVO3_FUNCTION", 70.0);
    set(v, "SERVO2_FUNCTION", 0.0);
    set(v, "SERVO4_FUNCTION", 0.0);
}

const SUB_BTN: &[(f64, &str)] = &[
    (0.0, "Disabled"),
    (1.0, "shift"),
    (2.0, "arm_toggle"),
    (3.0, "arm"),
    (4.0, "disarm"),
    (5.0, "mode_manual"),
    (6.0, "mode_stabilize"),
    (7.0, "mode_depth_hold"),
    (8.0, "mode_poshold"),
    (9.0, "mode_auto"),
    (10.0, "mode_circle"),
    (11.0, "mode_guided"),
    (12.0, "mode_acro"),
    (21.0, "mount_center"),
    (22.0, "mount_tilt_up"),
    (23.0, "mount_tilt_down"),
    (31.0, "lights1_cycle"),
    (32.0, "lights1_brighter"),
    (33.0, "lights1_dimmer"),
    (42.0, "gain_toggle"),
    (43.0, "gain_inc"),
    (44.0, "gain_dec"),
    (48.0, "input_hold_toggle"),
    (51.0, "relay_1_on"),
    (52.0, "relay_1_off"),
];

fn sub(v: &mut Vec<P>) {
    v.push(
        p(
            "FRAME_CONFIG",
            1.0,
            "Frame configuration",
            "Set this parameter according to your vehicle/motor configuration",
        )
        .values(&[
            (0.0, "BlueROV1"),
            (1.0, "Vectored"),
            (2.0, "Vectored_6DOF"),
            (3.0, "Vectored_6DOF_90"),
            (4.0, "SimpleROV-3"),
            (5.0, "SimpleROV-4"),
            (6.0, "SimpleROV-5"),
            (7.0, "Custom"),
        ])
        .reboot(),
    );
    v.push(
        p(
            "JS_GAIN_DEFAULT",
            0.5,
            "Default gain at boot",
            "Default gain at boot, must be in range [JS_GAIN_MIN , JS_GAIN_MAX]",
        )
        .range(0.1, 1.0),
    );
    v.push(
        p(
            "JS_GAIN_MAX",
            1.0,
            "Maximum joystick gain",
            "Maximum joystick gain",
        )
        .range(0.2, 1.0),
    );
    v.push(
        p(
            "JS_GAIN_MIN",
            0.25,
            "Minimum joystick gain",
            "Minimum joystick gain",
        )
        .range(0.1, 0.8),
    );
    v.push(
        p(
            "JS_GAIN_STEPS",
            4.0,
            "Gain steps",
            "Controls the number of steps between minimum and maximum joystick gain",
        )
        .range(1.0, 10.0),
    );
    v.push(
        p(
            "JS_LIGHTS_STEPS",
            8.0,
            "Lights brightness steps",
            "Number of steps in brightness between minimum and maximum brightness",
        )
        .range(1.0, 10.0),
    );
    v.push(
        p(
            "JS_THR_GAIN",
            1.0,
            "Throttle gain scalar",
            "Scalar for gain on the throttle channel",
        )
        .range(0.5, 4.0),
    );
    v.push(
        p(
            "JS_CAM_TILT_STEP",
            50.0,
            "Camera tilt step size",
            "Size of PWM increment on camera tilt servo",
        )
        .units("PWM")
        .range(30.0, 400.0),
    );
    v.push(p("SURFACE_DEPTH", -10.0, "Depth reading at surface", "The depth the external pressure sensor will read when the vehicle is considered at the surface").units("cm").range(-100.0, 0.0));
    v.push(
        p(
            "FS_LEAK_ENABLE",
            1.0,
            "Leak Failsafe Enable",
            "Controls what action to take if a leak is detected.",
        )
        .values(&[
            (0.0, "Disabled"),
            (1.0, "Warn only"),
            (2.0, "Enter SURFACE mode"),
        ]),
    );
    v.push(
        p(
            "FS_PRESS_ENABLE",
            0.0,
            "Internal Pressure Failsafe Enable",
            "Controls what action to take if internal pressure exceeds FS_PRESS_MAX",
        )
        .values(&[(0.0, "Disabled"), (1.0, "Warn only")]),
    );
    v.push(
        p(
            "FS_PILOT_INPUT",
            1.0,
            "Pilot input failsafe action",
            "Action to take on loss of pilot input",
        )
        .values(&[(0.0, "Disabled"), (1.0, "Warn Only"), (2.0, "Disarm")]),
    );
    let defaults = [
        0.0, 6.0, 8.0, 7.0, 0.0, 0.0, 0.0, 0.0, 0.0, 22.0, 23.0, 21.0, 42.0, 43.0, 44.0, 31.0,
    ];
    for (i, d) in defaults.iter().enumerate() {
        v.push(
            p(
                &format!("BTN{i}_FUNCTION"),
                *d,
                &format!("Function for button {i}"),
                "Set to 0 to disable or choose a function",
            )
            .values(SUB_BTN),
        );
        v.push(
            p(
                &format!("BTN{i}_SFUNCTION"),
                0.0,
                &format!("Function for button {i} when shift is pressed"),
                "Set to 0 to disable or choose a function",
            )
            .values(SUB_BTN)
            .adv(),
        );
    }
    for n in 1..=8 {
        set(v, &format!("SERVO{n}_FUNCTION"), 32.0 + n as f64);
    }
}

/// Parameter table for a vehicle type (sorted, unique).
pub fn demo_params_for(vt: VehicleType) -> Vec<ParamEntry> {
    let mut v = build();
    match vt {
        VehicleType::Copter => {}
        VehicleType::Heli => heli(&mut v),
        VehicleType::Plane | VehicleType::QuadPlane | VehicleType::Rover => {
            v.retain(|p| !COPTER_ONLY.iter().any(|pre| p.name.starts_with(pre)));
            match vt {
                VehicleType::Rover => rover(&mut v),
                _ => plane(&mut v, vt == VehicleType::QuadPlane),
            }
        }
        VehicleType::Sub => {
            v.retain(|p| {
                ![
                    "FRAME_",
                    "FLTMODE",
                    "SIMPLE",
                    "SUPER_SIMPLE",
                    "LAND_",
                    "TUNE",
                    "ACRO_",
                ]
                .iter()
                .any(|pre| p.name.starts_with(pre))
            });
            sub(&mut v);
        }
    }
    finish(v)
}

/// Build the full demo parameter table (ArduCopter), sorted by name, duplicates removed.
pub fn demo_params() -> Vec<ParamEntry> {
    demo_params_for(VehicleType::Copter)
}

fn finish(v: Vec<P>) -> Vec<ParamEntry> {
    let mut out: Vec<ParamEntry> = v
        .into_iter()
        .map(|p| ParamEntry {
            name: p.name,
            value: p.value,
            meta: p.meta,
        })
        .collect();
    out.sort_by(|a, b| a.name.cmp(&b.name));
    out.dedup_by(|a, b| a.name == b.name);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_is_large_sorted_and_unique() {
        let p = demo_params();
        assert!(p.len() > 400, "only {}", p.len());
        assert!(p.windows(2).all(|w| w[0].name < w[1].name));
    }

    #[test]
    fn source_sets_present_with_values() {
        let p = demo_params();
        for n in 1..=3 {
            for f in ["POSXY", "VELXY", "POSZ", "VELZ", "YAW"] {
                let name = format!("EK3_SRC{n}_{f}");
                let e = p.iter().find(|e| e.name == name).unwrap();
                assert!(!e.meta.values.is_empty(), "{name}");
            }
        }
    }

    #[test]
    fn per_vehicle_tables() {
        let names = |vt| {
            demo_params_for(vt)
                .into_iter()
                .map(|e| e.name)
                .collect::<Vec<_>>()
        };
        let plane = names(VehicleType::Plane);
        assert!(plane.iter().any(|n| n == "TECS_CLMB_MAX"));
        assert!(!plane.iter().any(|n| n.starts_with("ATC_RAT")));
        assert!(plane.iter().any(|n| n == "FLTMODE6"));
        let qp = names(VehicleType::QuadPlane);
        assert!(qp.iter().any(|n| n == "Q_FRAME_CLASS"));
        let rover = names(VehicleType::Rover);
        assert!(rover.iter().any(|n| n == "ATC_STR_RAT_P") && rover.iter().any(|n| n == "MODE1"));
        assert!(!rover.iter().any(|n| n == "FLTMODE1"));
        let sub = names(VehicleType::Sub);
        assert!(
            sub.iter().any(|n| n == "BTN15_FUNCTION") && sub.iter().any(|n| n == "FRAME_CONFIG")
        );
        assert!(!sub.iter().any(|n| n == "FRAME_CLASS"));
        let heli = demo_params_for(VehicleType::Heli);
        assert_eq!(
            heli.iter()
                .find(|e| e.name == "FRAME_CLASS")
                .map(|e| e.value),
            Some(6.0)
        );
        for vt in VehicleType::ALL {
            let t = demo_params_for(vt);
            assert!(t.windows(2).all(|w| w[0].name < w[1].name));
        }
    }

    #[test]
    fn bitmask_params_exist() {
        let p = demo_params();
        let a = p.iter().find(|e| e.name == "ARMING_CHECK").unwrap();
        assert!(a.meta.bitmask.len() > 10);
    }
}
