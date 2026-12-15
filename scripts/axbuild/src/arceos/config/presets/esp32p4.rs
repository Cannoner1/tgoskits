use ax_config::{CommonDefaults, CommonPreset, LogLevel, RuntimeOptions, boards};

use super::ArceosPreset;

pub(super) const ESP32P4: ArceosPreset = ArceosPreset {
    name: "esp32p4",
    common: CommonPreset::new(
        &boards::ESP32P4,
        CommonDefaults {
            log: LogLevel::Info,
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
    no_default_features: false,
    app_c: None,
};

pub(super) static ESP32P4_SHELL: ArceosPreset = ArceosPreset {
    name: "esp32p4-shell",
    common: CommonPreset {
        defaults: CommonDefaults {
            max_cpu_num: Some(1),
            // Leave time for the flash-resident Shell between periodic ticks.
            runtime: RuntimeOptions {
                scheduler_tick_ms: Some(10),
                ..ESP32P4.common.defaults.runtime
            },
            ..ESP32P4.common.defaults
        },
        ..ESP32P4
            .common
            .with_feature_sets(&[&["esp32p4-shell"]])
            .with_env(&[("AX_ARCH", "riscv32"), ("AX_PLATFORM", "esp32p4")])
    },
    package: "arceos-shell",
    no_default_features: true,
    ..ESP32P4
};
