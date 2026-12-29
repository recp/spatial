/*
 * Spatial unit tests. Compile & run:
 *   clang -I<cglm>/include -Ispatial/include tests/test_spatial.c \
 *         spatial/src/spatial.c -o test && ./test
 */

#include <spatial/spatial.h>
#include <stdio.h>
#include <math.h>
#include <string.h>

static int g_tests  = 0;
static int g_passed = 0;
static int g_failed = 0;

#define TEST(name) static void test_##name(void)
#define RUN(name)  do {                    \
    g_failed = 0;                          \
    g_tests++;                             \
    printf("[  RUN ] %s\n", #name);        \
    test_##name();                         \
    if (g_failed)                          \
      break;                               \
    g_passed++;                            \
    printf("[  OK  ] %s\n", #name);        \
  } while (0)

#define CHECK(cond) do {                                              \
    if (!(cond)) {                                                    \
      fprintf(stderr, "  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      g_failed = 1;                                                   \
      return;                                                         \
    }                                                                 \
  } while (0)

#define CHECK_FLOAT(a, b) CHECK(fabsf((float)(a) - (float)(b)) < 1e-4f)

/* -------------------------------------------------------------- */

TEST(basic_hierarchy) {
  spatial_space_t *s = spatial_space_create(32);
  spatial_pose_t   p = SPATIAL_POSE_IDENTITY;
  spatial_pose_t   q = SPATIAL_POSE_IDENTITY;
  spatial_pose_t   wb;
  spatial_node_t   a, b;

  p.position[0] = 1.0f;
  q.position[0] = 2.0f;
  a = spatial_node_create(s, SPATIAL_NODE_NULL, &p);
  b = spatial_node_create(s, a, &q);

  spatial_update(s);
  spatial_node_get_world(s, b, &wb);
  CHECK_FLOAT(wb.position[0], 3.0f);

  spatial_space_destroy(s);
}

TEST(physics_authority) {
  spatial_space_t *s = spatial_space_create(8);
  spatial_node_t   a = spatial_node_create(s, SPATIAL_NODE_NULL, NULL);
  spatial_pose_t   w = SPATIAL_POSE_IDENTITY;
  spatial_pose_t   out;

  w.position[0] = 100.0f;
  spatial_node_set_world_physics(s, a, &w);
  spatial_update(s);

  spatial_node_get_world(s, a, &out);
  CHECK_FLOAT(out.position[0], 100.0f);

  spatial_space_destroy(s);
}

TEST(cycle_detection) {
  spatial_space_t *s = spatial_space_create(8);
  spatial_node_t   a = spatial_node_create(s, SPATIAL_NODE_NULL, NULL);
  spatial_node_t   b = spatial_node_create(s, a, NULL);
  spatial_node_t   c = spatial_node_create(s, b, NULL);
  spatial_node_t   d;

  /* Try to attach a under c. This would create a cycle (c -> b -> a -> c). */
  CHECK(!spatial_node_attach(s, a, c));

  /* a should still be under the root. */
  CHECK(spatial_node_eq(spatial_node_get_parent(s, a), s->root));

  /* Legit reparent should work. */
  d = spatial_node_create(s, SPATIAL_NODE_NULL, NULL);
  CHECK(spatial_node_attach(s, c, d));

  spatial_space_destroy(s);
}

TEST(generation_reuse) {
  spatial_space_t *s = spatial_space_create(8);
  spatial_node_t   a, b;
  uint32_t         old_index, old_gen;

  a = spatial_node_create(s, SPATIAL_NODE_NULL, NULL);
  old_index = a.index;
  old_gen   = a.generation;

  CHECK(s->destroy_version == 0);
  spatial_node_destroy(s, a);
  CHECK(!spatial_node_valid(s, a));
  CHECK(s->destroy_version == 1);

  b = spatial_node_create(s, SPATIAL_NODE_NULL, NULL);
  CHECK(b.index == old_index);
  CHECK(b.generation != old_gen);
  CHECK(spatial_node_valid(s, b));
  CHECK(!spatial_node_valid(s, a));

  spatial_node_destroy(s, a);
  spatial_update(s);
  CHECK(s->destroy_version == 1);
  spatial_node_create(s, b, NULL);
  spatial_node_destroy(s, b);
  CHECK(s->destroy_version == 3);

  spatial_space_destroy(s);
}

TEST(deep_hierarchy) {
  spatial_space_t *s;
  spatial_pose_t   step   = SPATIAL_POSE_IDENTITY;
  spatial_pose_t   w;
  spatial_node_t   parent = SPATIAL_NODE_NULL;
  spatial_node_t   leaf   = SPATIAL_NODE_NULL;
  const int        depth  = 200;
  int              i;

  s = spatial_space_create(8);  /* force growth */
  step.position[0] = 1.0f;

  for (i = 0; i < depth; i++) {
    parent = spatial_node_create(s, parent, &step);
    leaf   = parent;
  }

  spatial_update(s);
  CHECK(!s->trav_stack && !s->trav_capacity);
  spatial_node_get_world(s, leaf, &w);
  CHECK_FLOAT(w.position[0], (float)depth);

  spatial_space_destroy(s);
}

TEST(invalid_handle_safe) {
  spatial_space_t *s     = spatial_space_create(8);
  spatial_node_t   bogus = { .index = 99999, .generation = 1 };
  spatial_pose_t   p     = SPATIAL_POSE_IDENTITY;
  spatial_pose_t   out;

  CHECK(!spatial_node_valid(s, bogus));

  /* All of these should be no-ops, not crashes. */
  spatial_node_set_local(s, bogus, &p);
  spatial_node_set_world_physics(s, bogus, &p);
  spatial_node_destroy(s, bogus);

  CHECK(!spatial_node_get_world(s, bogus, &out));
  CHECK(spatial_node_get_flags(s, bogus) == 0);
  CHECK(spatial_node_is_null(spatial_node_get_parent(s, bogus)));

  spatial_space_destroy(s);
}

TEST(matrix_and_physics) {
  mat4             local = GLM_MAT4_IDENTITY_INIT;
  spatial_pose_t   pose  = SPATIAL_POSE_IDENTITY;
  spatial_space_t *space;
  spatial_node_t   body, child;
  uint32_t         version;

  space = spatial_space_create(8u);
  body  = spatial_node_create(space, SPATIAL_NODE_NULL, NULL);
  pose.position[0] = 1.0f;
  child = spatial_node_create(space, body, &pose);

  local[3][0] = 3.0f;
  spatial_node_set_matrix(space, body, local);
  spatial_update(space);
  CHECK_FLOAT((*spatial_node_world_matrix(space, child))[3][0], 4.0f);

  version = spatial_node_get_version(space, body);
  pose.position[0] = 11.0f;
  spatial_node_set_world_physics(space, body, &pose);
  spatial_update(space);
  CHECK(spatial_node_get_version(space, body) != version);
  CHECK_FLOAT((*spatial_node_world_matrix(space, body))[3][0], 11.0f);
  CHECK_FLOAT((*spatial_node_world_matrix(space, child))[3][0], 12.0f);

  spatial_node_set_physics_authority(space, body, false);
  spatial_update(space);
  CHECK_FLOAT((*spatial_node_world_matrix(space, body))[3][0], 3.0f);
  CHECK_FLOAT((*spatial_node_world_matrix(space, child))[3][0], 4.0f);

  spatial_space_destroy(space);
}

TEST(inherited_matrix) {
  mat4             matrix = GLM_MAT4_IDENTITY_INIT;
  spatial_pose_t   pose   = SPATIAL_POSE_IDENTITY;
  spatial_space_t *space;
  spatial_node_t   parent, child, leaf;

  space = spatial_space_create(8u);
  parent = spatial_node_create(space, SPATIAL_NODE_NULL, NULL);
  pose.position[1] = 2.0f;
  child = spatial_node_create(space, parent, &pose);
  leaf  = spatial_node_create(space, child, &pose);

  matrix[1][0] = 0.5f;
  spatial_node_set_matrix(space, parent, matrix);
  spatial_update(space);
  CHECK_FLOAT((*spatial_node_world_matrix(space, leaf))[1][0], 0.5f);
  CHECK_FLOAT((*spatial_node_world_matrix(space, leaf))[3][0], 2.0f);

  /* updating a descendant alone must still inherit the parent's shear */
  pose.position[1] = 4.0f;
  spatial_node_set_local(space, leaf, &pose);
  spatial_update(space);
  CHECK_FLOAT((*spatial_node_world_matrix(space, leaf))[3][0], 3.0f);

  spatial_node_set_world_physics(space, child, &pose);
  spatial_update(space);
  CHECK_FLOAT((*spatial_node_world_matrix(space, leaf))[3][0], 0.0f);

  spatial_node_set_physics_authority(space, child, false);
  spatial_update(space);
  CHECK_FLOAT((*spatial_node_world_matrix(space, leaf))[3][0], 3.0f);

  spatial_node_clear_matrix(space, parent);
  spatial_update(space);
  CHECK(!(spatial_node_get_flags(space, leaf) & SPATIAL_NODE_WORLD_FROM_MATRIX));
  CHECK_FLOAT((*spatial_node_world_matrix(space, leaf))[1][0],
              (*spatial_node_world_matrix(space, parent))[1][0]);
  spatial_space_destroy(space);
}

TEST(translated_matrix_child) {
  mat4             parent = GLM_MAT4_IDENTITY_INIT;
  mat4             local, expected, world;
  spatial_pose_t   pose = SPATIAL_POSE_IDENTITY;
  spatial_space_t *s;
  spatial_node_t   root, child;
  uint32_t         i;

  s = spatial_space_create(8u);
  root  = spatial_node_create(s, SPATIAL_NODE_NULL, NULL);
  child = spatial_node_create(s, root, NULL);

  /* multiplying by identity can turn a negative zero into positive zero. */
  glm_mat4_identity(parent);
  spatial_node_set_matrix(s, root, parent);
  pose.position[0] = -0.0f;
  spatial_node_set_local(s, child, &pose);
  spatial_update(s);

  CHECK(spatial_node_get_world_matrix(s, child, world));
  CHECK(memcmp(world[3], pose.position, sizeof(vec3)) == 0);

  /* preserve shear, reflection and the fourth row of a matrix parent. */
  parent[1][0] = 0.5f;
  parent[2][2] = -2.0f;
  parent[2][3] = 0.25f;
  spatial_node_set_matrix(s, root, parent);

  pose.position[1] = 3.0f;
  pose.position[2] = 2.0f;
  for (i = 0u; i < 4u; i++) {
    if (i == 1u)
      pose.scale[2] = 1.000001f;
    if (i == 2u) {
      pose.scale[2] = 1.0f;
      glm_quatv(pose.rotation, 0.125f, (vec3){0.0f, 1.0f, 0.0f});
    }
    if (i == 3u)
      glm_quat_identity(pose.rotation);

    spatial_node_set_local(s, child, &pose);
    spatial_update(s);

    spatial_pose_to_mat4(&pose, local);
    glm_mat4_mul(parent, local, expected);
    CHECK(spatial_node_get_world_matrix(s, child, world));
    CHECK(memcmp(world, expected, sizeof(mat4)) == 0);
  }

  spatial_space_destroy(s);
}

TEST(matrix_override) {
  spatial_space_t *s      = spatial_space_create(8);
  mat4             skew, world, inherited;
  spatial_pose_t   base = SPATIAL_POSE_IDENTITY;
  spatial_pose_t   actual, expected;
  spatial_node_t   parent, child;
  uint32_t         flags;

  base.position[1] = 10.0f;
  parent = spatial_node_create(s, SPATIAL_NODE_NULL, &base);

  glm_mat4_identity(skew);
  skew[3][0] = 5.0f;  /* translate X by 5 */
  skew[1][0] = 0.5f;  /* xy shear */

  child = spatial_node_create(s, parent, NULL);
  spatial_node_set_matrix(s, child, skew);

  spatial_update(s);

  flags = spatial_node_get_flags(s, child);
  CHECK(flags & SPATIAL_NODE_HAS_MATRIX);
  CHECK(s->matrix_overrides[child.index] != NULL);

  spatial_node_get_world_matrix(s, child, world);
  CHECK_FLOAT(world[3][0], 5.0f);
  CHECK_FLOAT(world[3][1], 10.0f);
  CHECK_FLOAT(world[1][0], 0.5f);

  /* translate a sheared child through its parent. */
  base.position[1] = -3.0f;
  spatial_node_set_local(s, parent, &base);
  spatial_update(s);
  CHECK(spatial_node_get_world(s, child, &actual));
  CHECK_FLOAT(actual.position[1], -3.0f);
  CHECK_FLOAT(actual.scale[1], sqrtf(1.25f));

  /* physics can release a pose in the same step it writes it. */
  base.scale[1] = 6.0f;
  spatial_node_set_world_physics(s, child, &base);
  spatial_node_set_physics_authority(s, child, false);
  spatial_update(s);
  CHECK(spatial_node_get_world(s, child, &actual));
  CHECK_FLOAT(actual.scale[1], sqrtf(1.25f));

  skew[0][0] = 2.0f;
  skew[1][0] = -0.5f;
  spatial_node_set_matrix(s, child, skew);
  spatial_update(s);
  CHECK(spatial_node_get_world_matrix(s, child, world));
  spatial_mat4_to_pose(world, &expected);
  CHECK(spatial_node_get_world(s, child, &actual));
  CHECK_FLOAT(actual.scale[0], expected.scale[0]);
  CHECK_FLOAT(actual.rotation[2], expected.rotation[2]);

  /* return to identity, then change only a late entry in the parent.
   * both routes must preserve every component of the child's shear. */
  base = (spatial_pose_t)SPATIAL_POSE_IDENTITY;
  spatial_node_set_local(s, parent, &base);
  spatial_update(s);
  CHECK(spatial_node_get_world_matrix(s, child, world));
  CHECK(memcmp(world, skew, sizeof(mat4)) == 0);

  base.scale[2] = 3.0f;
  spatial_node_set_local(s, parent, &base);
  spatial_update(s);
  CHECK(spatial_node_get_world_matrix(s, parent, inherited));
  glm_mat4_mul(inherited, skew, inherited);
  CHECK(spatial_node_get_world_matrix(s, child, world));
  CHECK(memcmp(world, inherited, sizeof(mat4)) == 0);
  CHECK(spatial_node_get_world(s, child, &actual));
  CHECK_FLOAT(actual.scale[2], 3.0f);

  /* Clear override -> falls back to pose path. */
  spatial_node_clear_matrix(s, child);
  spatial_update(s);
  CHECK(!(spatial_node_get_flags(s, child) & SPATIAL_NODE_HAS_MATRIX));
  CHECK(s->matrix_overrides[child.index] == NULL);

  spatial_space_destroy(s);
}

TEST(matrix_pose_writes) {
  spatial_pose_t   pose = SPATIAL_POSE_IDENTITY;
  spatial_pose_t   local, world;
  mat4             matrix = GLM_MAT4_IDENTITY_INIT;
  mat4             identity = GLM_MAT4_IDENTITY_INIT;
  spatial_space_t *s;
  spatial_node_t   parent, child;
  uint32_t         flags;

  CHECK((s = spatial_space_create(8u)));
  parent = spatial_node_create(s, SPATIAL_NODE_NULL, NULL);
  child  = spatial_node_create(s, parent, NULL);
  spatial_update(s);

  matrix[1][0] = -0.75f;
  matrix[3][2] =  5.0f;
  spatial_node_set_matrix(s, child, matrix);
  flags = spatial_node_get_flags(s, child);
  CHECK(flags & SPATIAL_NODE_DIRTY_LOCAL);
  CHECK(spatial_node_get_local(s, child, &local));
  CHECK(spatial_node_get_world(s, child, &world));
  CHECK_FLOAT(world.position[2], 0.0f);

  /* a matrix edit can precede a second dirty mark and a dirty ancestor. */
  spatial_node_mark_dirty_mt(s, child, SPATIAL_NODE_DIRTY_WORLD);
  CHECK(s->dirty_count == 1u);
  spatial_node_set_matrix(s, parent, identity);
  spatial_update(s);
  CHECK(spatial_node_get_world(s, child, &world));
  CHECK_FLOAT(world.position[2], 5.0f);
  CHECK_FLOAT(world.scale[1], 1.25f);
  CHECK_FLOAT(world.rotation[2], local.rotation[2]);
  CHECK(!(spatial_node_get_flags(s, child) & SPATIAL_NODE_DIRTY_LOCAL));

  /* editing the fallback pose must not replace an active override. */
  pose.scale[1] = 8.0f;
  matrix[1][0] = 0.0f;
  matrix[1][1] = 3.0f;
  spatial_node_set_matrix(s, child, matrix);
  spatial_node_set_local(s, child, &pose);
  spatial_update(s);
  CHECK(spatial_node_get_world(s, child, &world));
  CHECK_FLOAT(world.scale[1], 3.0f);

  matrix[1][1] = 4.0f;
  spatial_node_set_matrix(s, child, matrix);
  s->local_scales[child.index][1] = 7.0f;
  spatial_node_mark_dirty_mt(s, child, SPATIAL_NODE_DIRTY_LOCAL);
  CHECK(s->dirty_count == 1u);
  spatial_update(s);
  CHECK(spatial_node_get_world(s, child, &world));
  CHECK_FLOAT(world.scale[1], 4.0f);

  spatial_node_clear_matrix(s, child);
  spatial_update(s);
  CHECK(spatial_node_get_world(s, child, &world));
  CHECK_FLOAT(world.scale[1], 7.0f);
  spatial_space_destroy(s);
}

TEST(matrix_translation_writes) {
  spatial_pose_t   local, fallback = SPATIAL_POSE_IDENTITY;
  mat4             m = GLM_MAT4_IDENTITY_INIT;
  spatial_space_t *s;
  spatial_node_t   node;

  CHECK((s = spatial_space_create(8u)));

  node = spatial_node_create(s, SPATIAL_NODE_NULL, NULL);
  m[1][0] = 0.75f;
  m[2][2] = -2.0f;
  spatial_node_set_matrix(s, node, m);
  spatial_update(s);

  m[3][0] = 7.0f;
  m[3][3] = 2.0f;
  spatial_node_set_matrix(s, node, m);
  CHECK(spatial_node_get_local(s, node, &local));
  CHECK_FLOAT(local.position[0], 7.0f);
  CHECK_FLOAT(local.scale[1], 1.25f);
  spatial_update(s);
  CHECK(!memcmp(*spatial_node_world_matrix(s, node), m, sizeof(mat4)));

  /* a local edit can outlive its dirty bit under an active override. */
  fallback.scale[2] = 9.0f;
  spatial_node_set_local(s, node, &fallback);
  spatial_update(s);
  m[3][0] = -3.0f;
  spatial_node_set_matrix(s, node, m);
  CHECK(spatial_node_get_local(s, node, &local));
  CHECK_FLOAT(local.scale[2], 2.0f);
  spatial_update(s);
  CHECK_FLOAT((*spatial_node_world_scale(s, node))[2], 2.0f);

  /* a pending SoA edit also invalidates the basis before traversal. */
  s->local_scales[node.index][1] = 5.0f;
  spatial_node_mark_dirty_mt(s, node, SPATIAL_NODE_DIRTY_LOCAL);
  spatial_node_set_matrix(s, node, m);
  CHECK(spatial_node_get_local(s, node, &local));
  CHECK_FLOAT(local.scale[1], 1.25f);
  spatial_update(s);

  m[2][2] = -4.0f;
  spatial_node_set_matrix(s, node, m);
  CHECK(spatial_node_get_local(s, node, &local));
  CHECK_FLOAT(local.scale[2], 4.0f);
  spatial_node_clear_matrix(s, node);
  spatial_update(s);
  CHECK_FLOAT((*spatial_node_world_scale(s, node))[2], 4.0f);
  spatial_space_destroy(s);
}

TEST(update_version_bumps) {
  spatial_space_t *s  = spatial_space_create(8);
  uint64_t         v0 = s->update_version;

  spatial_update(s);
  CHECK(s->update_version == v0 + 1);

  spatial_update(s);
  CHECK(s->update_version == v0 + 2);

  spatial_space_destroy(s);
}

TEST(published_roots) {
  spatial_space_t *space;
  spatial_node_t   parent, child, other;
  spatial_pose_t   pose = SPATIAL_POSE_IDENTITY;
  spatial_node_t  *roots;

  space  = spatial_space_create(8);
  parent = spatial_node_create(space, SPATIAL_NODE_NULL, NULL);
  child  = spatial_node_create(space, parent, NULL);
  other  = spatial_node_create(space, SPATIAL_NODE_NULL, NULL);
  spatial_update(space);

  /* a later parent edit covers the child even if the child was queued first. */
  roots = space->dirty_roots;
  spatial_node_set_local(space, child, &pose);
  spatial_node_set_local(space, parent, &pose);
  spatial_update(space);
  CHECK(space->dirty_count == 0 && space->published_count == 1);
  CHECK(space->published_steps == 1);
  CHECK(roots == space->dirty_roots && spatial_node_eq(roots[0], parent));

  space->published_steps = 3;
  spatial_space_enable_parallel(space, 2);
  spatial_space_set_parallel_threshold(space, 2);
  spatial_node_set_world_physics(space, other, &pose);
  spatial_node_set_world_physics(space, child, &pose);
  spatial_update(space);
  CHECK(space->dirty_count == 0 && space->published_count == 2);
  CHECK(space->published_steps == 1);
  CHECK(spatial_node_eq(roots[0], other) && spatial_node_eq(roots[1], child));

  spatial_update(space);
  CHECK(space->published_count == 0);
  spatial_space_destroy(space);
}

TEST(node_version_bumps_on_change) {
  spatial_space_t *s = spatial_space_create(8);
  spatial_node_t   a = spatial_node_create(s, SPATIAL_NODE_NULL, NULL);
  spatial_pose_t   p = SPATIAL_POSE_IDENTITY;
  uint32_t         v0;

  spatial_update(s);
  v0 = spatial_node_get_version(s, a);

  p.position[0] = 42.0f;
  spatial_node_set_local(s, a, &p);
  spatial_update(s);

  CHECK(spatial_node_get_version(s, a) > v0);

  spatial_space_destroy(s);
}

TEST(dirty_dedupe) {
  spatial_space_t *s = spatial_space_create(8);
  spatial_node_t   a = spatial_node_create(s, SPATIAL_NODE_NULL, NULL);
  spatial_node_t   b = spatial_node_create(s, a, NULL);
  spatial_pose_t   p = SPATIAL_POSE_IDENTITY;

  spatial_update(s);  /* clears initial dirties */

  /* Set parent dirty first. */
  p.position[0] = 1.0f;
  spatial_node_set_local(s, a, &p);
  /* Then set child dirty — should be deduped, ancestor covers it. */
  spatial_node_set_local(s, b, &p);

  /* Only one dirty root should be queued (a). b is deduped. */
  CHECK(s->dirty_count == 1);
  CHECK(spatial_node_eq(s->dirty_roots[0], a));

  spatial_space_destroy(s);
}

TEST(reserve_keeps_pointers_stable) {
  spatial_space_t *s = spatial_space_create(8);
  spatial_node_t   a;
  vec4            *p_before;
  int              i;

  spatial_space_reserve(s, 10000);

  a = spatial_node_create(s, SPATIAL_NODE_NULL, NULL);
  p_before = &s->world_positions[a.index];

  /* Create many more nodes. With reserve(10000), no realloc happens. */
  for (i = 0; i < 500; i++) {
    spatial_node_create(s, SPATIAL_NODE_NULL, NULL);
  }

  /* Pointer still valid. */
  CHECK(p_before == &s->world_positions[a.index]);

  spatial_space_destroy(s);
}

/* Multi-threaded writer test uses pthread directly. Skipped on
 * platforms without pthread (Windows). The same pattern is available
 * via the internal spatial_thread_* abstraction; the test deliberately
 * avoids that so it stays runnable without exposing internal headers. */
#ifndef _WIN32
#include <pthread.h>
#define SPATIAL_TEST_HAS_PTHREAD 1
#else
#define SPATIAL_TEST_HAS_PTHREAD 0
#endif

#if SPATIAL_TEST_HAS_PTHREAD
typedef struct mt_writer_arg_t {
  spatial_space_t *s;
  spatial_node_t  *handles;
  uint32_t         start;
  uint32_t         end;
  uint32_t         k;
} mt_writer_arg_t;

static void *mt_writer_main(void *arg) {
  mt_writer_arg_t *a = (mt_writer_arg_t *)arg;
  uint32_t         i;
  for (i = a->start; i < a->end; i++) {
    uint32_t idx = a->handles[i].index;
    a->s->world_positions[idx][0] = (float)(i + a->k);
    a->s->flags[idx] |= SPATIAL_NODE_PHYSICS_OWNS;
    spatial_node_mark_dirty_mt(a->s, a->handles[i], SPATIAL_NODE_DIRTY_WORLD);
  }
  return NULL;
}

TEST(mt_writer_disjoint) {
  /* Simulate physics jobs: N threads write disjoint body ranges in
   * parallel via spatial_node_mark_dirty_mt, then spatial_update. */
  spatial_space_t *s = spatial_space_create(16);
  const uint32_t   n = 400;
  spatial_node_t   handles[400];
  pthread_t        threads[4];
  mt_writer_arg_t  args[4];
  uint32_t         i;
  int              t;

  spatial_space_reserve(s, n + 16);
  spatial_space_reserve_dirty(s, n + 16);

  for (i = 0; i < n; i++) {
    handles[i] = spatial_node_create(s, SPATIAL_NODE_NULL, NULL);
  }
  spatial_update(s);

  for (t = 0; t < 4; t++) {
    args[t].s       = s;
    args[t].handles = handles;
    args[t].start   = t * (n / 4);
    args[t].end     = (t + 1) * (n / 4);
    args[t].k       = 100u;
    pthread_create(&threads[t], NULL, mt_writer_main, &args[t]);
  }
  for (t = 0; t < 4; t++) pthread_join(threads[t], NULL);

  spatial_update(s);

  for (i = 0; i < n; i++) {
    spatial_pose_t w;
    spatial_node_get_world(s, handles[i], &w);
    CHECK_FLOAT(w.position[0], (float)(i + 100));
  }

  spatial_space_destroy(s);
}
#endif /* SPATIAL_TEST_HAS_PTHREAD */

TEST(pending_children) {
  mat4             matrix = GLM_MAT4_IDENTITY_INIT;
  spatial_pose_t   pose = SPATIAL_POSE_IDENTITY;
  spatial_space_t *s;
  spatial_node_t   roots[32], children[256], parent, removed;
  uint32_t         i, version;

  s = spatial_space_create(4096u);
  CHECK(s);

  pose.position[0] = 1.0f;
  for (i = 0u; i < 32u; i++) {
    roots[i] = spatial_node_create(s, SPATIAL_NODE_NULL, &pose);
  }

  removed = spatial_node_create(s, SPATIAL_NODE_NULL, NULL);
  spatial_node_destroy(s, removed);
  spatial_update(s);
  CHECK(!s->trav_stack && !s->trav_capacity);
  CHECK_FLOAT((*spatial_node_world_position(s, roots[31]))[0], 1.0f);

  /* walk a wide leaf list without scratch, then start a new root. */
  pose.position[0] = 3.0f;
  for (i = 0u; i < 256u; i++) {
    children[i] = spatial_node_create(s, roots[0], &pose);
  }

  version = spatial_node_get_version(s, children[0]);
  pose.position[0] = 5.0f;
  spatial_node_set_local(s, roots[0], &pose);
  pose.position[0] = 9.0f;
  spatial_node_set_local(s, roots[1], &pose);
  spatial_update(s);

  CHECK(!s->trav_stack && !s->trav_capacity);
  CHECK(spatial_node_get_version(s, children[0]) == version + 1u);
  CHECK_FLOAT((*spatial_node_world_position(s, roots[1]))[0], 9.0f);
  for (i = 0u; i < 256u; i++) {
    CHECK_FLOAT((*spatial_node_world_position(s, children[i]))[0], 8.0f);
  }

  /* a matrix override advances its version on every visit. updating a
   * different subtree must skip this sibling even with a clean parent. */
  spatial_node_set_matrix(s, children[0], matrix);
  spatial_update(s);
  version = spatial_node_get_version(s, children[0]);
  pose.position[0] = 4.0f;
  spatial_node_set_local(s, children[255], &pose);
  spatial_update(s);
  CHECK_FLOAT((*spatial_node_world_position(s, children[255]))[0], 9.0f);
  CHECK(spatial_node_get_version(s, children[0]) == version);

  /* each branch leaves a sibling pending while the first child descends. */
  parent = roots[2];
  pose.position[0] = 1.0f;
  for (i = 0u; i < 160u; i++) {
    children[i] = spatial_node_create(s, parent, &pose);
    parent      = spatial_node_create(s, parent, &pose);
  }

  spatial_update(s);
  pose.position[0] = 2.0f;
  spatial_node_set_local(s, roots[2], &pose);
  spatial_update(s);

  CHECK(s->trav_capacity >= 160u && s->trav_capacity < s->capacity);
  CHECK_FLOAT((*spatial_node_world_position(s, parent))[0], 162.0f);
  for (i = 0u; i < 160u; i++) {
    CHECK_FLOAT((*spatial_node_world_position(s, children[i]))[0], 3.0f + i);
  }
  spatial_space_destroy(s);
}

TEST(parallel_update) {
  /* Build many disjoint dirty-root subtrees and verify parallel dispatch
   * produces the same world poses as sequential. */
  enum { n = 331 };
  spatial_pose_t   step = SPATIAL_POSE_IDENTITY;
  spatial_node_t   roots[n], children[n];
  spatial_pose_t   w;
  spatial_space_t *s;
  uint32_t         version;
  int              i;

  /* the last range has one root. its descendants must finish too. */
  s = spatial_space_create(2u * n + 1u);
  spatial_space_enable_parallel(s, 4);
  spatial_space_set_parallel_threshold(s, 2u);

  step.position[0] = 1.0f;
  for (i = 0; i < n; i++) {
    spatial_pose_t rp = SPATIAL_POSE_IDENTITY;
    rp.position[1] = (float)i;
    roots[i]    = spatial_node_create(s, SPATIAL_NODE_NULL, &rp);
    children[i] = spatial_node_create(s, roots[i], &step);
  }

  spatial_update(s);

  /* every child should have world = (1, i, 0) */
  for (i = 0; i < n; i++) {
    spatial_node_get_world(s, children[i], &w);
    CHECK_FLOAT(w.position[0], 1.0f);
    CHECK_FLOAT(w.position[1], (float)i);
  }

  /* mutate all roots, expect children to follow */
  for (i = 0; i < n; i++) {
    spatial_pose_t rp = SPATIAL_POSE_IDENTITY;
    rp.position[0] = 10.0f;
    rp.position[1] = (float)i * 2.0f;
    spatial_node_set_local(s, roots[i], &rp);
  }
  spatial_update(s);
  for (i = 0; i < n; i++) {
    spatial_node_get_world(s, children[i], &w);
    CHECK_FLOAT(w.position[0], 11.0f);
    CHECK_FLOAT(w.position[1], (float)i * 2.0f);
  }

  /* reuse the pool with fewer roots than workers and a smaller chunk. */
  version = spatial_node_get_version(s, children[1]);
  step.position[0] = 20.0f;
  spatial_node_set_local(s, roots[n - 1], &step);
  spatial_node_set_local(s, roots[0], &step);
  spatial_update(s);

  CHECK_FLOAT((*spatial_node_world_position(s, children[n - 1]))[0], 21.0f);
  CHECK_FLOAT((*spatial_node_world_position(s, children[0]))[0], 21.0f);
  CHECK(spatial_node_get_version(s, children[1]) == version);

  spatial_space_destroy(s);
}

TEST(single_worker_pool) {
  spatial_pose_t   pose = SPATIAL_POSE_IDENTITY;
  spatial_space_t *s;
  spatial_node_t   root, branch, leaf, sibling, other;
  uint32_t         i, version;

  s = spatial_space_create(16u);
  spatial_space_enable_parallel(s, 1u);
  spatial_space_set_parallel_threshold(s, 2u);

  /* the caller owns the only slot, including its deferred sibling. */
  pose.position[1] = 1.0f;
  root    = spatial_node_create(s, SPATIAL_NODE_NULL, &pose);
  sibling = spatial_node_create(s, root, &pose);
  branch  = spatial_node_create(s, root, &pose);
  leaf    = spatial_node_create(s, branch, &pose);
  other   = spatial_node_create(s, SPATIAL_NODE_NULL, &pose);
  spatial_update(s);

  version = spatial_node_get_version(s, other);
  for (i = 0u; i < 32u; i++) {
    pose.position[1] = (float)i;
    spatial_node_set_local(s, root, &pose);
    if (i & 1u)
      spatial_node_set_local(s, other, &pose);

    spatial_update(s);
    CHECK_FLOAT((*spatial_node_world_position(s, leaf))[1], (float)i + 2.0f);
    CHECK_FLOAT((*spatial_node_world_position(s, sibling))[1], (float)i + 1.0f);
    CHECK(spatial_node_get_version(s, other) == version + (i + 1u) / 2u);
  }

  spatial_space_destroy(s);
}

TEST(authority_transfer) {
  spatial_space_t *s = spatial_space_create(8);
  spatial_pose_t   p = SPATIAL_POSE_IDENTITY;
  spatial_pose_t   w = SPATIAL_POSE_IDENTITY;
  spatial_pose_t   out;
  spatial_node_t   a;

  /* Phase 1: local-authored. */
  p.position[0] = 1.0f;
  a = spatial_node_create(s, SPATIAL_NODE_NULL, &p);
  spatial_update(s);
  spatial_node_get_world(s, a, &out);
  CHECK_FLOAT(out.position[0], 1.0f);

  /* Phase 2: physics takes ownership, writes world. */
  spatial_node_set_physics_authority(s, a, true);
  CHECK(spatial_node_get_flags(s, a) & SPATIAL_NODE_PHYSICS_OWNS);
  w.position[0] = 99.0f;
  spatial_node_set_world_physics(s, a, &w);
  spatial_update(s);
  spatial_node_get_world(s, a, &out);
  CHECK_FLOAT(out.position[0], 99.0f);

  /* Phase 3: hand authority back to local. Local should drive world. */
  spatial_node_set_physics_authority(s, a, false);
  CHECK(!(spatial_node_get_flags(s, a) & SPATIAL_NODE_PHYSICS_OWNS));
  p.position[0] = 7.0f;
  spatial_node_set_local(s, a, &p);
  spatial_update(s);
  spatial_node_get_world(s, a, &out);
  CHECK_FLOAT(out.position[0], 7.0f);

  spatial_space_destroy(s);
}

TEST(mt_dedupe_same_node) {
  /* Calling mark_dirty_mt on the same node multiple times MUST land
   * exactly one entry in dirty_roots. */
  spatial_space_t *s = spatial_space_create(8);
  spatial_node_t   a;

  spatial_space_reserve_dirty(s, 32);
  a = spatial_node_create(s, SPATIAL_NODE_NULL, NULL);
  spatial_update(s);  /* clear initial dirty */

  spatial_node_mark_dirty_mt(s, a, SPATIAL_NODE_DIRTY_WORLD);
  spatial_node_mark_dirty_mt(s, a, SPATIAL_NODE_DIRTY_WORLD);
  spatial_node_mark_dirty_mt(s, a, SPATIAL_NODE_DIRTY_WORLD);

  CHECK(s->dirty_count == 1);
  CHECK(spatial_node_eq(s->dirty_roots[0], a));

  spatial_space_destroy(s);
}

TEST(mat4_to_transform_conversion) {
  mat4                 m;
  spatial_transform_t  t;

  glm_mat4_identity(m);
  m[3][0] = 10.0f; m[3][1] = 20.0f; m[3][2] = 30.0f;

  spatial_mat4_to_transform(m, &t);
  CHECK_FLOAT(t.position[0], 10.0f);
  CHECK_FLOAT(t.position[1], 20.0f);
  CHECK_FLOAT(t.position[2], 30.0f);
  CHECK_FLOAT(t.rotation[3], 1.0f);  /* identity quat w */
}

TEST(zero_copy_accessors) {
  spatial_space_t *s = spatial_space_create(8);
  spatial_pose_t   p = SPATIAL_POSE_IDENTITY;
  spatial_node_t   a;
  const mat4      *mp;
  const vec4      *pp;
  const versor    *qp;

  p.position[0] = 7.0f;
  p.position[1] = 8.0f;
  p.position[2] = 9.0f;
  a = spatial_node_create(s, SPATIAL_NODE_NULL, &p);
  spatial_update(s);

  mp = spatial_node_world_matrix(s, a);
  pp = spatial_node_world_position(s, a);
  qp = spatial_node_world_rotation(s, a);

  /* Pointers must alias the SoA arrays (no copy). */
  CHECK(mp == (const mat4 *)&s->world_matrices[a.index]);
  CHECK(pp == (const vec4 *)&s->world_positions[a.index]);
  CHECK(qp == (const versor *)&s->world_rotations[a.index]);

  /* Values readable via pointer. */
  CHECK_FLOAT((*pp)[0], 7.0f);
  CHECK_FLOAT((*pp)[1], 8.0f);
  CHECK_FLOAT((*pp)[2], 9.0f);
  CHECK_FLOAT((*mp)[3][0], 7.0f);

  spatial_space_destroy(s);
}

TEST(soa_direct_access) {
  /* Data-oriented hot path: physics writes directly to SoA arrays. */
  spatial_space_t *s = spatial_space_create(8);
  spatial_node_t   a = spatial_node_create(s, SPATIAL_NODE_NULL, NULL);
  uint32_t         i = a.index;

  s->world_positions[i][0] = 42.0f;
  s->world_positions[i][1] =  7.0f;
  s->flags[i] |= SPATIAL_NODE_DIRTY_WORLD | SPATIAL_NODE_PHYSICS_OWNS;
  /* Skip push_dirty, manually add */
  s->dirty_roots[s->dirty_count++] = a;

  spatial_update(s);

  CHECK_FLOAT(s->world_positions[i][0], 42.0f);
  CHECK_FLOAT(s->world_positions[i][1],  7.0f);
  CHECK_FLOAT(s->world_matrices[i][3][0], 42.0f);

  spatial_space_destroy(s);
}

/* -------------------------------------------------------------- */
/* 2D tests                                                       */
/* -------------------------------------------------------------- */

TEST(basic_hierarchy_2d) {
  spatial_space2_t *s = spatial_space2_create(16);
  spatial_pose2_t   p = SPATIAL_POSE2_IDENTITY;
  spatial_pose2_t   q = SPATIAL_POSE2_IDENTITY;
  spatial_pose2_t   wb;
  spatial_node_t    a, b;

  p.position[0] = 1.0f; p.position[1] = 2.0f;
  q.position[0] = 3.0f; q.position[1] = 4.0f;
  a = spatial_node2_create(s, SPATIAL_NODE_NULL, &p);
  b = spatial_node2_create(s, a, &q);

  spatial_update2(s);
  spatial_node2_get_world(s, b, &wb);
  CHECK_FLOAT(wb.position[0], 4.0f);
  CHECK_FLOAT(wb.position[1], 6.0f);

  spatial_space2_destroy(s);
}

TEST(rotation_2d) {
  spatial_space2_t *s = spatial_space2_create(8);
  spatial_pose2_t   parent_pose = SPATIAL_POSE2_IDENTITY;
  spatial_pose2_t   child_pose  = SPATIAL_POSE2_IDENTITY;
  spatial_pose2_t   wb;
  spatial_node_t    a, b;

  parent_pose.rotation.c = 0.0f;
  parent_pose.rotation.s = 1.0f;
  child_pose.position[0] = 1.0f;
  a = spatial_node2_create(s, SPATIAL_NODE_NULL, &parent_pose);
  b = spatial_node2_create(s, a, &child_pose);

  spatial_update2(s);
  spatial_node2_get_world(s, b, &wb);
  CHECK_FLOAT(wb.position[0], 0.0f);
  CHECK_FLOAT(wb.position[1], 1.0f);

  spatial_space2_destroy(s);
}

TEST(rot2_mul_composition) {
  spatial_rot2_t a   = { .c = cosf(M_PI/6), .s = sinf(M_PI/6) };
  spatial_rot2_t b   = { .c = cosf(M_PI/3), .s = sinf(M_PI/3) };
  spatial_rot2_t out;
  spatial_rot2_mul(a, b, &out);

  CHECK_FLOAT(out.c, 0.0f);
  CHECK_FLOAT(out.s, 1.0f);
}

/* -------------------------------------------------------------- */

int main(void) {
  RUN(basic_hierarchy);
  RUN(physics_authority);
  RUN(cycle_detection);
  RUN(generation_reuse);
  RUN(deep_hierarchy);
  RUN(invalid_handle_safe);
  RUN(matrix_override);
  RUN(matrix_pose_writes);
  RUN(matrix_translation_writes);
  RUN(inherited_matrix);
  RUN(translated_matrix_child);
  RUN(matrix_and_physics);
  RUN(update_version_bumps);
  RUN(published_roots);
  RUN(node_version_bumps_on_change);
  RUN(dirty_dedupe);
  RUN(authority_transfer);
  RUN(mt_dedupe_same_node);
  RUN(mat4_to_transform_conversion);
  RUN(zero_copy_accessors);
  RUN(soa_direct_access);
  RUN(reserve_keeps_pointers_stable);
#if SPATIAL_TEST_HAS_PTHREAD
  RUN(mt_writer_disjoint);
#endif
  RUN(pending_children);
  RUN(parallel_update);
  RUN(single_worker_pool);
  RUN(basic_hierarchy_2d);
  RUN(rotation_2d);
  RUN(rot2_mul_composition);

  printf("\n%d/%d tests passed\n", g_passed, g_tests);
  return (g_passed == g_tests) ? 0 : 1;
}
