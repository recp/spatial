#  🔭 spatial - WIP / Experimental

**spatial** is a shared spatial kernel for engines.

It is not a graphics engine, physics engine, animation engine, or audio engine.  
It is the common layer beneath them, defining how "where something is" is represented, updated, and shared.

```
  graphics engine    physics engine    animation engine    audio engine
        |                  |                    |                |
        +------------------+--------------------+----------------+
                                   |
                                spatial   ← shared spatial kernel
                                   |
                                 cglm
```

## What it does

- Scene graph (parent / child / sibling hierarchy)
- Local and world pose (position + rotation + scale), cached world matrix
- Matrix override on individual nodes for non-TRS transforms
  (look-at, skew, CSS-style matrix stacks)
- Dirty propagation and world matrix update traversal
- Common spatial state that multiple systems can read and write

## What it does not do

- Rigid body simulation
- Rendering
- Animation playback, blending, state machines, or IK
- Audio mixing
- Physics constraints or solver

## Why

Every engine eventually re-implements "where is this object and who is its parent."  
When graphics, physics, animation, and audio share one spatial model, integration becomes simpler:

- physics writes world pose → spatial
- animation writes local pose → spatial
- graphics reads world matrix ← spatial  
- audio reads world position ← spatial
- editor authors local transform → spatial

The goal is to reduce duplicate transform code, reduce sync cost, and define one spatial contract.

More specifically, `spatial` exists to standardize:

- a shared pose / transform ABI
- shared pose semantics (`local`, `world`, hierarchy, authority)
- a shared update contract between systems

That matters because the real cost is often not the transform math itself, but repeated conversion, duplicate storage, cache rebuilds, and sync bugs between frameworks.

## Authority

`spatial` does not force one system to own all transforms.  
Different systems can be authoritative at different times:

| content type         | authoritative system     |
|----------------------|--------------------------|
| static world geometry | spatial / editor         |
| animated objects      | animation system         |
| dynamic rigid bodies  | physics engine           |
| render output         | reads from spatial       |
| audio emitter/listener| reads from spatial       |


## Quick Start

```c
#include <spatial/spatial.h>

spatial_space_t *space = spatial_space_create(32);

spatial_pose_t a_local = SPATIAL_POSE_IDENTITY;
spatial_pose_t b_local = SPATIAL_POSE_IDENTITY;
spatial_pose_t b_world;

a_local.position[0] = 1.0f;
b_local.position[0] = 2.0f;

spatial_node_t a = spatial_node_create(space, SPATIAL_NODE_NULL, &a_local);
spatial_node_t b = spatial_node_create(space, a, &b_local);

spatial_update(space);
spatial_node_get_world(space, b, &b_world);

/* b_world.position[0] == 3.0f */

spatial_space_destroy(space);
```

## Zero-overhead hot paths

`spatial` is designed so that render and physics hot loops pay nothing
beyond a single memory load. Inline pointer accessors return directly
into the SoA arrays — no memcpy, no function-call overhead after
inlining.

### Render: Vulkan push-constants with zero copy

```c
/* After spatial_update, read the live world matrix pointer. */
spatial_space_reserve(space, MAX_DRAWABLES);       /* pin pointers once */

for (uint32_t i = 0; i < draw_count; i++) {
    const mat4 *m = spatial_node_world_matrix(space, draws[i].handle);
    vkCmdPushConstants(cmd, layout, VK_SHADER_STAGE_VERTEX_BIT,
                       0, sizeof(mat4), m);  /* pointer passed straight */
    vkCmdDrawIndexed(cmd, draws[i].index_count, 1, 0, 0, 0);
}
```

Measured on an M1 Max: `3.5 ns / node` for the pointer accessor — same
as hand-written `&space->world_matrices[h.index]`. The safe copy variant
(`spatial_node_get_world_matrix`) runs at `12.6 ns` due to the 64-byte
memcpy and handle validation.

### Physics: solver writes straight into SoA

```c
/* Physics hot loop. One cache line touched per body. */
for (uint32_t i = 0; i < body_count; i++) {
    uint32_t idx = bodies[i].handle.index;
    space->world_positions[idx][0] = bodies[i].x;
    space->world_positions[idx][1] = bodies[i].y;
    space->world_positions[idx][2] = bodies[i].z;
    glm_quat_copy(bodies[i].q, space->world_rotations[idx]);
    space->flags[idx] |= SPATIAL_NODE_DIRTY_WORLD | SPATIAL_NODE_PHYSICS_OWNS;
}
```

Measured: `2.9 ns / write` vs `21.3 ns` for the safe setter — 7× faster.
After the solver step, one `spatial_update(space)` propagates to
descendants (render transforms, attached effects).

### Parallel jobs writing disjoint node ranges

```c
spatial_space_reserve_dirty(space, MAX_BODIES);    /* size the ring once */

/* Job N, running on worker thread N: */
for (uint32_t i = start; i < end; i++) {
    uint32_t idx = bodies[i].handle.index;
    space->world_positions[idx][0] = new_x;        /* disjoint → no race */
    space->flags[idx] |= SPATIAL_NODE_PHYSICS_OWNS;
    spatial_node_mark_dirty_mt(space, bodies[i].handle, SPATIAL_NODE_DIRTY_WORLD);
}

/* Main thread after job barrier: */
spatial_update(space);   /* sequential or parallel traversal of dirty subtrees */
```

`spatial_node_mark_dirty_mt` uses atomic fetch-or + fetch-add against
the dirty-roots ring, so any number of writer threads can mark nodes
dirty without a lock. The existing `spatial_update` compaction pass
drops duplicates, so callers never need to check ancestor state in the
MT path.

After a 3D update, readers can borrow the first `published_count` entries
of `dirty_roots` until the next write. These roots cover the subtrees visited
at `update_version`. An idle update publishes zero roots. Finish all reads
before writers start reusing the queue.

Each `spatial_update` sets `published_steps` to one. A fixed-step producer
may set it to the batch length after the last update if its final subtrees
cover every change in that batch. Only use those roots if `destroy_version`
matches the snapshot and the unsigned distance from its update version is
at most `published_steps`. Refresh older snapshots in full.

### Accessor cheat sheet

| use case                     | API                                                   | cost          |
|------------------------------|-------------------------------------------------------|---------------|
| Render read (hot)            | `spatial_node_world_matrix(s, h)` → `const mat4 *`    | 3.5 ns, inline|
| Render read (safe, cold)     | `spatial_node_get_world_matrix(s, h, out)`            | 12.6 ns, copy |
| Physics write (hot)          | `s->world_positions[idx][k] = v;`                     | 2.9 ns        |
| Physics write (safe)         | `spatial_node_set_world_physics(s, h, &pose)`         | 21.3 ns, copy |
| Physics MT dirty (lock-free) | `spatial_node_mark_dirty_mt(s, h, flag)`              | atomic        |
| Pin pointers for a frame     | `spatial_space_reserve(s, N)`                         | one-time      |

### Matrix edits during animation

`spatial_node_set_matrix` updates the local pose immediately. The world pose
becomes available after `spatial_update`. A root or a child of an exact identity
matrix can reuse that local decomposition for the current traversal. A later
local edit, including a direct array write marked `SPATIAL_NODE_DIRTY_LOCAL`,
keeps the fallback pose independent of the active override. Use
`spatial_node_get_flags` to read the public dirty bits. The 3D traversal
distinguishes a pending matrix write inside the existing flags word.

On Apple M6, compare `66da88f` and `d974813` with 1,728 rotating matrices
under an identity parent. Alternate the setter and update together in ABBA
order and reverse the assignment on alternate runs. After 40 warmups per
process, 9,828 timed updates per version gave scene propagation and bounds
p50/p95/p99 of 34.21/77.54/128.42 → 26.58/60.92/106.42 µs. Including inverse
updates, BVH refit, Metal write and a measurement copy gave 70.58/149.54/209.79
→ 62.79/135.58/196.63 µs. Matrix writes precede both intervals.

The translation-only median stayed near 56 µs combined. At four independent
CPU workers the slowest scene's translation p99 rose from 60.63 to 69.58 µs.
Checking the old world basis before the pending pose in a separate
translation trial raised the four-worker p99 from 103.50 to 115.71 µs.
Keep the pose check first. Include rotating ancestors, shear and CPU
scheduling gaps in the next translation trial.

### Translation in matrix batches

At `d974813` the matrix setter still decomposed every override. At `a38d6b5`
it compares the three basis columns bitwise before reusing local scale and
rotation. The entire last column is copied, including its fourth component.
Local or direct SoA edits can change the fallback pose under a live override.
The traversal remembers this in the existing flags word after clearing dirty
bits. Comparing the override alone failed a differential test in frame one.
Using the world pose as the source lost most of the gain with a transformed
parent. Rechecking the basis in traversal alone left the setter cost intact.

Apple M6, release C build, four independent scenes, 1,728 objects each.
Six alternating ABBA runs measured 7,272 steps per version after warmup.
For translation, the slowest worker's matrix writes plus scene update fell
from 86.25/128.46/196.13 to 71.83/105.25/170.33 µs at p50/p95/p99.
The update alone had the same 50.17 µs median. In a separate identical-code
control its p99 ranged from 127.54 to 131.08 µs. Keep thread CPU times beside
wall time. The rotating workload paid for the extra comparison (91.83 →
93.38 µs combined median). Compare a mixed trace before changing the cutoff
or introducing separate translation storage.

### Dirty root traversal

After compaction, the 3D update walks a range of valid roots per dispatch.
Descend directly to the first child and keep the current parent for its
siblings. Only a descent with a pending sibling needs a stack entry. Save
that sibling with the parent's change bit. A dirty root never follows its own
sibling link across worker ranges. Children run in list order, parents first.
Scratch grows with pending branches and stays with the worker or space.

Skipping the root push alone helped flat scenes. Avoiding stores during
compaction added little in combination. Pushing all children at once took
eight allocations for 6,912 siblings. A single cursor took one (768 bytes).
For 65,536 independent roots, four workers retained 0 instead of 6 MiB of
traversal scratch.

At `da31d33` on Apple M6, synchronize four scenes after translating 1,728
objects each. Across 11,264 steps per version the slowest scene update took
39.83/59.75/80.75 → 32.13/46.29/62.58 µs at p50/p95/p99. The same worker's
thread CPU p99 fell from 60.04 to 46.08 µs. Two labels for the baseline gave
66.13 and 69.42 µs wall p99 in separate control runs. A serial 1,728-node
chain with a local pose edit regressed at p99 (31.63 → 37.08 µs). Even a
single child needed a stack entry.

### Deferred siblings

Keeping the child in the loop removed the allocation for chains. Deferring
each sibling immediately still wrote the stack for wide leaf lists. Combine
direct descent with direct sibling advances at leaves. Both a 1,728-node
chain and a 1,728-node star now need zero traversal scratch. Four workers
on 65,536 nodes with 256 roots and four children per parent still retained
3 KiB total.

On the same machine, alternate the two builds after 80 warmups per process.
Eight runs of a single root pose edit in a 1,728-node chain gave 14,240
updates per build. Against `da31d33`, wall p50/p95/p99 fell from
47.25/50.67/93.21 to 39.75/42.17/83.29 µs and thread CPU p99 fell from
55.08 to 46.42 µs. Including bounds in `rend_scene_update` gave
60.92/63.17/88.04 → 53.29/54.92/78.21 µs. For 6,912 independent matrix
roots with four pool workers, median update time rose 287.58 → 296.63 µs.
Process CPU p99 rose from 306 to 311 µs with matching clocks.

### Parallel root ranges

At `6ac1469`, four workers needed 864 claims for 6,912 roots. Reporting a
finished range and taking the next under one lock helped on its own. A fixed
128-root range let one worker take all 128 trees. Target eight ranges per
worker with a minimum of eight roots. This gives 32 claims for 6,912 roots
and keeps 16 for 128 roots. A trial with four ranges per worker put the first
16 heavy trees in one range and raised median time from 47.75 to 87.33 µs.
Shrinking ranges as work drained cost more locks on flat scenes.

On Apple M6, alternate old and new updates in ABBA order after 80 warmups,
reversing the order on alternate runs. Six runs of 6,912 translated matrix
roots on four workers gave 3,234 samples per build. Wall p50/p95/p99 fell
from 185.29/233.00/263.71 to 46.79/78.38/130.54 µs. Mean process CPU fell
from 484.6 to 106.7 µs. Including bounds in `rend_scene_update`, the median
fell from 219.38 to 79.71 µs. With 128 chains instead, scene p99 rose from
218.46 to 250.58 µs and fell from 230.00 to 212.25 µs on repeat. Keep both
clustered and independent roots in future worker comparisons.

### Inherited translations and caller participation

The 3D pool counts the calling thread as a worker. With four slots,
three background threads wake while the caller takes ranges immediately.
The caller uses its own traversal stack and waits for outstanding ranges
before returning. With one slot the caller owns the entire dispatch.

For pose children of a matrix ancestor, an exact identity quaternion and
unit XYZ scale allow `glm_translate_make` to form the local matrix. Multiply
by the full parent matrix to preserve shear and projective terms. Checking
the resulting basis against the parent to share its decomposition added
work on moving descendants with rotations. Keep the existing comparison
against the child's previous world matrix for translation-only edits.

On Apple M6, time 6,912 objects in 128 chains with four slots. Rotate and
translate the 128 root matrices before timing `rend_scene_update`. Six
alternating ABBA runs at default thread priority gave 1,770 samples per
build after warmup. From `c847dd6` to `a90f7d0`, p50/p95/p99 fell from
254.79/1,734.25/3,170.75 to 185.38/370.42/661.00 µs. Mean process CPU fell
from 433.57 to 320.58 µs. The translation shortcut alone reduced mean
process CPU time but left the worker handoff on the critical path. In the
serial rotation-heavy chain control, checking for translation raised the
median from 73.42 to 74.79 µs. Retain that workload and an identical-code
control when changing matrix propagation.

### Rotating descendants

At `ed50f7f`, the 3D traversal selected an override or a temporary local
matrix before a shared multiply. Keep the two inputs separate through
composition so the compiler sees the temporary at the call site. Rejoining
them before the multiply lost the gain. The helper returns its input for
roots and exact identity parents. This also tells the caller whether it can
reuse the decomposition from the override setter.

Skipping the identity-parent check or using an affine multiply for pose
children changed signed zeros in differential tests. Dropping the local
translation check helped little on rotating children and slowed pure
translations. Inlining decomposition helped when the basis changed but
raised the median by 14% in a stable-basis translation trial.

On Apple M6 with local cglm headers and Clang -O3, alternate both versions
in ABBA order after 80 warmups and reverse the assignment on alternate runs.
A serial chain of 1,728 nodes with rotating children and a changing matrix
root gave 3,204 samples per build over six runs. Including scene bounds in
`rend_scene_update`, p50/p95/p99 went from 50.88/66.25/95.04 to
45.33/59.46/92.92 µs. On four workers and 128 chains of 54 nodes with
rotated and scaled children, median scene time fell 106.50 → 98.42 µs.
With translation-only children, p99 rose 125.21 → 131.79 µs in this run
and fell slightly on repeat. Include both distributions when changing
the matrix path.

## Dependencies

- [cglm](https://github.com/recp/cglm)

## Ecosystem

`spatial` is designed to be the shared spatial substrate for this set
of projects. Each one plugs into it through the roles described above:

| project                                              | role                    | how it uses spatial                          |
|------------------------------------------------------|-------------------------|----------------------------------------------|
| [cglm](https://github.com/recp/cglm)                 | math                    | dependency — vectors, quats, matrices        |
| [AssetKit](https://github.com/recp/AssetKit)         | asset I/O (glTF/COLLADA)| imports node trees into `spatial_space_t`    |
| [anim](https://github.com/recp/anim)                 | animation               | writes bone `local` poses                    |
| [phy](https://github.com/recp/phy)                   | physics                 | writes rigid-body `world` poses (`PHYSICS_OWNS`) |
| [gpu](https://github.com/recp/gpu)                   | pure GPU abstraction    | underlying layer for the render engine       |
| [rend](https://github.com/recp/rend)                 | render engine           | reads `world_matrix` for draw submissions    |
| [rays](https://github.com/recp/rays)                 | ray tracing             | reads `world_matrix` for acceleration structures |
| [reality](https://github.com/recp/reality)           | AR                      | reads camera / anchor poses                  |
| [UniversalShading](https://github.com/UniversalShading) | shading language     | consumes world transforms via `rend` shader bindings |

Integrations are in progress; API changes in `spatial` are expected
as real use exposes rough edges.

## Status

Early development. API is not stable.
