fn main() {
    println!("cargo:rerun-if-changed=axplat-esp32p4.x");
    println!("cargo:rustc-link-search={}", env!("CARGO_MANIFEST_DIR"));
}
