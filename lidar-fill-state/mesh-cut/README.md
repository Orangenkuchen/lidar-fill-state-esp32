# mesh_cut

Heap-free Rust library for cutting a watertight triangular solid with an oriented, possibly folded triangular sheet. The output includes the actual faces of the cutter inside the solid. A cut can return several disconnected pieces in one indexed mesh.

## Integration

Use the extracted directory as a path dependency in your firmware.

```toml
[dependencies]
mesh_cut = { path = "../mesh_cut" }
```

Allocate two `Mesh::new()` inputs, one `CutMesh::new()` output and one `Workspace::new()` in static storage. All four constructors are const. Use your firmware's single-owner static resource mechanism. Avoid creating copies or large local temporaries on the task stack. Populate the inputs with `add_vertex(Vec3::new(x,y,z))` and `add_triangle(Triangle { indices: [a,b,c] })`. Reuse the returned u16 vertex IDs across neighboring faces.

```rust
use mesh_cut::{cut_with_workspace, CutError, CutMesh, Mesh, Workspace};

fn run_cut(solid: &Mesh, sheet: &Mesh, result: &mut CutMesh,
           scratch: &mut Workspace) -> Result<(), CutError> {
    cut_with_workspace(solid, sheet, result, scratch)?;
    let positions = &result.vertices[..result.vertex_count];
    let faces = &result.triangles[..result.triangle_count];
    // Use positions[face.indices[k] as usize] for each corner k.
    Ok(())
}
```

See [tests/solid.rs](tests/solid.rs) for runnable input construction and volume checks. Use the explicit workspace on ESP32-C6. The three-argument convenience function `cut_negative_side` puts scratch on the stack. The original plane clip, intersection graph and planar cap helpers remain separate utilities. They are unnecessary for this operation.

## Input and output contract

- Supply a closed, consistently wound manifold solid with shared indices. The code compensates for globally reversed solid winding using signed volume. Use outward normals on outer shells and inward normals on cavity walls.
- Supply a consistently oriented, non-self-intersecting sheet. The discard direction of [a,b,c] is (b ÔêÆ a) ├ù (c ÔêÆ a). Swap the last two indices of every sheet triangle to keep the opposite side.
- The sheet may double back and cross one face repeatedly. Extend its free edges outside the solid so that it separates the volume. A sheet ending inside the solid leaves an open boundary. The algorithm assumes valid input topology and does not exhaustively detect self-intersections.
- An open sheet has no universal inside or outside. For a solid shell with no seam, the implementation uses the closest oriented sheet feature to the first subdivided face centroid of that shell. This convention is useful for a plane missing the solid. It can depend on face order near a finite sheet's rim. Ambiguous signs can return `KeepPointAmbiguous`.
- Use coordinates near the origin with typical dimensions around 1 to 10. Input and output positions are f32. Absolute weld and plane tolerance is 1e-5. Cross-product magnitude must exceed 1e-6 for accepted triangles. Scale both inputs together. Coplanar overlaps return `CoplanarOverlap`. Grazing contacts, tiny slivers and folds closer than the tolerance can be ambiguous or fail. These are floating-point predicates.
- On success, the active output is empty or passes `validate_watertight()` (oppositely paired edges). This check does not prove geometric non-intersection. On error both output counts are cleared. Reuse the buffers after either result.

## How it works

The code subdivides one triangle at a time. It inserts intersection segments as constraints, completes a planar triangulation and extracts its bounded faces. Both passes compute the seam in the same operand order. Ray parity against the solid selects the cutter patches to retain. The directed boundary of those patches seeds the adjacent solid faces. A union-find table propagates the signs through uncut edges, then becomes the vertex remap for in-place compaction. No recursion, heap or global intersection graph is needed. Pairwise scans trade speed for memory. A densely intersected face can take cubic time in its local vertex count. Benchmark on the board before choosing task or watchdog timing.

## RAM on riscv32imac-unknown-none-elf

Rust 1.88.0, release profile, linked [footprint probe](examples/footprint.rs).

| Allocation | Bytes |
| --- | ---: |
| Two input meshes | 12,312 |
| CutMesh including intermediate geometry | 16,908 |
| Workspace | 7,712 |
| Section alignment | 4 |
| Static RAM | 36,936 |
| Conservative stack estimate for the probe | 4,304 |
| Estimated total | 41,240 |

This leaves 9,960 bytes out of 50 KiB. The stack estimate sums all negative stack adjustments in the linked nonrecursive probe, including functions that cannot be active simultaneously. It is specific to this build. Firmware, interrupts, RTOS overhead and other data are additional. Verify the final linker map and task stack high-water mark on hardware. The probe is for linking and inspection only. It lacks board startup code.

Each input holds 256 vertices and 512 triangles. The output stages both sides plus cap patches before compaction, up to 640 vertices and 1,536 triangles. One source face can have 256 local vertices including its corners. The number of intersections depends on geometry. Even 200 input vertices can exceed a limit. The cut returns `CapacityExceeded` rather than truncating geometry. A smaller output such as `Mesh` can also be used if the intermediate geometry fits.

## Reproduce

```sh
rustup target add riscv32imac-unknown-none-elf
rustup component add llvm-tools-preview
cargo test --locked
cargo test --locked --release
cargo build --locked --release --target riscv32imac-unknown-none-elf
python3 footprint.py
```

The host suite covers reversed normals, no intersection, 100 tilted planes, a diagonal through solid edges, an enclosed contour within one triangle, folds inside and outside the cube, multiple passes, invalid inputs, and three 200-vertex cases. Those cases use a planar grid, a corrugated grid and a 195-sided bipyramid with a single cutter triangle.
