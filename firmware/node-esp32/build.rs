fn main() {
    // esp-hal's linker script (memory map, vector table, esp-rtos sections).
    println!("cargo:rustc-link-arg=-Tlinkall.x");
}
