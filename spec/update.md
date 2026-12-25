# update

`spatial_update()` is the single function that makes spatial useful. It
resolves dirty state into consistent world poses and cached matrices.

## Signature

```c
void spatial_update(spatial_space_t *space);
```

## Preconditions

- `space` is non-null and initialized.
- All handles referenced by nodes' `parent`, `first_child`,
  `next_sibling` are either `SPATIAL_NODE_NULL` or valid.
- No other thread mutates the space during this call (unless the
  implementation documents otherwise).

## Postconditions

- For every node `n` with `SPATIAL_NODE_ALIVE`:
  - A physics-owned node uses the externally supplied world pose.
  - On a 3D matrix path, `n.world_matrix` preserves the full product of
    the parent matrix and the local matrix. The world pose is its
    decomposition and may lose shear or projective terms.
  - For ordinary pose composition, `n.world` equals `parent.world ∘ n.local`
    and `n.world_matrix` equals `spatial_pose_to_mat4(n.world)`.
  - `SPATIAL_NODE_DIRTY_LOCAL` and `SPATIAL_NODE_DIRTY_WORLD` are clear.
  - `n.version` advances on a world change. Refreshing a matrix or physics
    node also advances its version even if its pose compares equal.
- `space->update_version` has incremented by 1.
- `space->dirty_roots` is empty and `dirty_count == 0`.

## Consuming dirty roots

In 3D, capture the dirty roots before calling `spatial_update` and read world
poses after it returns. A consumer that missed an update must check its own
snapshot. Compare `destroy_version` as well. It advances once per destroyed
node, including descendants, even if the slots are immediately reused.

## Algorithm

The pseudocode below is recursive for readability; conformant
implementations **SHOULD** use an iterative stack-based traversal to
avoid stack overflow on deep hierarchies.

A post-mutation compaction pass **MUST** run before dispatch to remove
any dirty_root whose ancestor chain also has a dirty flag set. Without
this step, parallel workers could process the same subtree twice
(e.g., after an `attach` reparented a dirty node under another dirty
subtree).

```
1. compact_dirty(space)
     for i in dirty_roots:
       if any ancestor of i has DIRTY_LOCAL or DIRTY_WORLD: drop i
2. for each root in space->dirty_roots:
     traverse(root, false)

3. clear space->dirty_roots
4. space->update_version += 1

traverse(node, parent_changed):
  data = space->nodes[node.index]
  parent = NULL if data.parent == NULL else space->nodes[data.parent.index]

  /* HAS_EXPR (optional expression-chain evaluation) is reserved for a
     future spatial-expr upper layer; the reference implementation does
     not evaluate expressions during update. */
  from_matrix = false
  changed = true
  if data.flags & PHYSICS_OWNS:
    pose_to_mat4(data.world, data.world_matrix)
    data.version += 1
  else if data.flags & HAS_MATRIX or (parent != NULL and parent.flags & WORLD_FROM_MATRIX):
    local = matrix_override if data.flags & HAS_MATRIX else pose_to_mat4(data.local)
    if parent == NULL or bitwise_identity(parent.world_matrix):
      data.world_matrix = local
    else:
      data.world_matrix = parent.world_matrix * local
    data.world = mat4_to_pose(data.world_matrix)
    from_matrix = true
    data.version += 1
  else:
    pose = data.local if parent == NULL else compose(parent.world, data.local)
    changed = parent_changed or data.flags & (DIRTY_LOCAL | DIRTY_WORLD) or pose != data.world
    if changed:
      data.world = pose
      pose_to_mat4(data.world, data.world_matrix)
      data.version += 1

  set WORLD_FROM_MATRIX to from_matrix

  clear DIRTY_LOCAL, DIRTY_WORLD

  for child in children(node):
    traverse(child, changed)
```

## Dirty propagation

When a caller modifies `local` on node `n`:

1. Set `n.flags |= DIRTY_LOCAL`.
2. Add the first dirty ancestor (or `n` itself if no ancestor is
   dirty) to `space->dirty_roots`.

When physics writes `world` on node `n` (with `PHYSICS_OWNS`):

1. Set `n.flags |= DIRTY_WORLD`.
2. Add `n` to `space->dirty_roots`.

Implementations **SHOULD** dedupe `dirty_roots` to avoid traversing
the same subtree twice.

## Inherited matrices

A matrix override starts a full-matrix path. Its pose children build their
local matrix from translation, rotation and scale. A child with its own
override uses that matrix directly. Both compose with the complete parent
matrix. The resulting pose is for consumers that need components. Using it
to reconstruct the parent would lose shear. Physics authority starts a new
pose path while the override stays available for handoff.

For roots and bitwise identity parents, use the local matrix unchanged.
Multiplying by identity can change signed zeros. An override whose original
decomposition is still current can reuse it in this case.

## Cached matrix

`world_matrix` is derived. An implementation **MAY** skip updating
it for nodes whose descendants do not need a matrix (e.g. audio
emitters). In that case the implementation **MUST** document which
nodes have live `world_matrix` and which do not.

A conformant default: update `world_matrix` for every visited node.

## Version counter

`node.version` allows cheap change detection:

```c
if (node.version != cached_version) {
    rebuild_render_data(node);
    cached_version = node.version;
}
```

`space->update_version` allows frame-level change detection
(e.g. "did anything change this frame?").

## Traversal order

Implementations **MUST** visit parents before children. Sibling
order is implementation-defined. Consistent order is **RECOMMENDED**
for deterministic builds.

## Performance

- Cost is proportional to the number of dirty nodes and their
  descendants, not the total node count.
- Implementations **SHOULD** avoid recursing into subtrees with no
  dirty flags.
- Implementations **MAY** parallelize traversal across independent
  dirty roots. See [parallel.md](parallel.md) for the dispatch model,
  worker contract, and threshold semantics.
- Push-to-dirty-roots **MUST** dedupe. Single-threaded push
  (`spatial_node_set_local`, …) dedupes eagerly at push time by walking
  the ancestor chain. Multi-threaded push (`spatial_node_mark_dirty_mt`)
  dedupes at push time via atomic flag transition: the thread whose
  fetch-or transitions the node's dirty flag from 0 to set is the sole
  publisher of the ring entry; racing threads skip the append. Either
  way, each node appears at most once per update cycle.

## Non-goals

- `spatial_update()` does not simulate physics.
- `spatial_update()` does not render.
- `spatial_update()` does not evaluate animation curves beyond the
  expression chain (animation systems run before update and write
  `local`).
