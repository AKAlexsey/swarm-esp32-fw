/* F3c 1: the id mailbox between the link task (set_id) and the mesh task. The engine always ends up with the id that was stored last,
 * whenever the set_id arrives relative to the radio bring-up. */
#include <string.h>

#include "mesh_sim.h"
#include "sw_idslot.h"
#include "t.h"

static void slot_basics(void)
{
    sw_idslot_t s;
    char out[SW_ID_MAX + 1];
    sw_idslot_init(&s);
    CHECK(!sw_idslot_take(&s, out));                       /* empty */
    CHECK(sw_idslot_put(&s, "DRONE_1"));
    CHECK(sw_idslot_take(&s, out));
    CHECK_STR(out, "DRONE_1");
    CHECK(!sw_idslot_take(&s, out));                       /* taken: the flag is clear */
    CHECK(sw_idslot_put(&s, "FIRST"));
    CHECK(sw_idslot_put(&s, "SECOND"));                    /* the newest one wins, as in NVS */
    CHECK(sw_idslot_take(&s, out));
    CHECK_STR(out, "SECOND");
    CHECK(!sw_idslot_take(&s, out));
    CHECK(sw_idslot_put(&s, "ABCDEFGHIJKLMNOP"));          /* the 16-character limit is accepted */
    CHECK(sw_idslot_take(&s, out));
    CHECK_STR(out, "ABCDEFGHIJKLMNOP");
    CHECK(sw_idslot_put(&s, ""));                          /* an empty id is a valid value: it clears the id */
    CHECK(sw_idslot_take(&s, out));
    CHECK_STR(out, "");
    /* an invalid id is refused and leaves an id that is waiting alone */
    CHECK(sw_idslot_put(&s, "KEEP_1"));
    CHECK(!sw_idslot_put(&s, "bad"));
    CHECK(!sw_idslot_put(&s, "ABCDEFGHIJKLMNOPQ"));
    CHECK(!sw_idslot_put(&s, NULL));
    CHECK(sw_idslot_take(&s, out));
    CHECK_STR(out, "KEEP_1");
}

/* the mesh task: once per loop it takes a waiting id before the tick (src mesh_esp.c mesh_task) */
static void mesh_loop(sim_air_t *a, int i, sw_idslot_t *s, uint32_t ms)
{
    for (uint32_t done = 0; done < ms; done += 10) {
        char id[SW_ID_MAX + 1];
        if (!a->node[i].down && sw_idslot_take(s, id)) {
            sw_mesh_set_id(&a->node[i].m, id);
        }
        sim_run(a, 10, 10);
    }
}

static bool node_knows(const sim_air_t *a, int observer, const char *id)
{
    for (int e = 0; e < a->node[observer].nev; e++) {
        if (a->node[observer].ev[e].kind == EV_JOIN && strcmp(a->node[observer].ev[e].id, id) == 0) {
            return true;
        }
    }
    return false;
}

/* the firmware default: no id, no mesh traffic (the F1 test config of mesh_sim sends with an empty id) */
static void boot_silent(sim_air_t *a, int n, uint32_t seed)
{
    sim_init(a, n, seed);
    a->cfg.tx_requires_id = true;
    sim_boot_all(a);
}

static void late_id(void)
{
    sim_air_t a;
    sim_air_t ctl;
    sw_idslot_t slot;

    /* the board starts with an empty NVS id; the id is set while the radio is still coming up, i.e. before the engine's first loop */
    boot_silent(&a, 2, 31);
    sw_mesh_set_id(&a.node[1].m, "DRONE_2");
    sw_idslot_init(&slot);
    CHECK(sw_idslot_put(&slot, "LATE_1"));                  /* set_id: NVS written, the mesh is not running */
    mesh_loop(&a, 0, &slot, 2 * a.cfg.announce_ms);
    CHECK_STR(sw_mesh_get_id(&a.node[0].m), "LATE_1");
    CHECK(node_knows(&a, 1, "LATE_1"));                    /* the announce carries the new id: within 2 x announce_ms */
    CHECK(node_knows(&a, 0, "DRONE_2"));
    CHECK_INT(sw_mesh_peer_active_count(&a.node[1].m), 1);

    /* control, the old behaviour: the id never reaches the engine and the board stays silent for ever */
    boot_silent(&ctl, 2, 31);
    sw_mesh_set_id(&ctl.node[1].m, "DRONE_2");
    sim_run(&ctl, 20000, 10);
    CHECK(!node_knows(&ctl, 1, "LATE_1"));
    CHECK_INT(sw_mesh_peer_active_count(&ctl.node[1].m), 0);
    CHECK(sw_mesh_counters(&ctl.node[0].m)->tx_blocked_no_id > 0);

    /* an id changed twice before the loop runs: the last one is announced */
    boot_silent(&a, 2, 32);
    sw_mesh_set_id(&a.node[1].m, "DRONE_2");
    sw_idslot_init(&slot);
    sw_mesh_set_id(&a.node[0].m, "STALE_NVS");              /* what start_mesh read before the bring-up */
    CHECK(sw_idslot_put(&slot, "ONE"));
    CHECK(sw_idslot_put(&slot, "TWO"));
    mesh_loop(&a, 0, &slot, 2 * a.cfg.announce_ms);
    CHECK_STR(sw_mesh_get_id(&a.node[0].m), "TWO");
    CHECK(!node_knows(&a, 1, "ONE"));
    CHECK(node_knows(&a, 1, "TWO"));

    /* an id set later, while the mesh is already talking: a rename, announced as the same peer */
    CHECK(sw_idslot_put(&slot, "THREE"));
    mesh_loop(&a, 0, &slot, 2 * a.cfg.announce_ms);
    CHECK_STR(sw_mesh_get_id(&a.node[0].m), "THREE");
    CHECK_INT(a.node[1].id_changes >= 1, 1);
}

void test_idslot(void)
{
    slot_basics();
    late_id();
}
