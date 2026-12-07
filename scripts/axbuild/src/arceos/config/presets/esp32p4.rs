use ax_config::{CommonDefaults, CommonPreset, LogLevel, RuntimeOptions, boards};

use super::ArceosPreset;

pub(super) static ESP32P4: ArceosPreset = ArceosPreset {
    name: "esp32p4",
    common: CommonPreset::new(
        &boards::ESP32P4,
        CommonDefaults {
            log: LogLevel::Warn,
            max_cpu_num: Some(1),
            runtime: RuntimeOptions {
                task_stack_size: Some(8 * 1024),
                scheduler_tick_ms: Some(1),
                ..CommonDefaults::DEFAULT.runtime
            },
        },
    )
    .with_feature_sets(&[&["esp32p4"]])
    .with_rustflags(&[
        "-Crelocation-model=static",
        "-Clink-arg=--no-pie",
        "-Clink-arg=--no-relax",
    ]),
    package: "arceos-esp32p4-hello",
    to_bin: false,
    freestanding: true,
    app_c: None,
};
