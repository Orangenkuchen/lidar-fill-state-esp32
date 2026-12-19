//! Link-only RAM probe. No board startup or linker script required.
//! The entry point takes caller-provided geometry via the exported buffers.
#![cfg_attr(target_os = "none", no_std)]
#![cfg_attr(target_os = "none", no_main)]
use mesh_cut::*;
#[cfg(not(target_os = "none"))]
fn main() {
    println!(
        "Host bytes: input {}, output {}, workspace {}",
        size_of::<Mesh>(),
        size_of::<CutMesh>(),
        size_of::<Workspace>()
    );
}
#[cfg(target_os = "none")]
mod bare {
    use super::*;
    #[no_mangle]
    static mut SOLID: Mesh = Mesh::new();
    #[no_mangle]
    static mut SURFACE: Mesh = Mesh::new();
    #[no_mangle]
    static mut OUTPUT: CutMesh = CutMesh::new();
    #[no_mangle]
    static mut WORK: Workspace = Workspace::new();
    #[no_mangle]
    pub unsafe extern "C" fn _start() -> ! {
        // Probe only. Exclusive access is assumed at entry.
        let result = cut_with_workspace(
            &*(&raw const SOLID),
            &*(&raw const SURFACE),
            &mut *(&raw mut OUTPUT),
            &mut *(&raw mut WORK),
        );
        core::hint::black_box(result.is_ok());
        loop {
            core::hint::spin_loop()
        }
    }
    #[panic_handler]
    fn panic(_: &core::panic::PanicInfo) -> ! {
        loop {
            core::hint::spin_loop()
        }
    }
}
