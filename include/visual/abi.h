#ifndef VISUAL_ABI_H
#define VISUAL_ABI_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define VISUAL_ABI_VERSION 1u
typedef enum { VG_OK=0, VG_INVALID=1, VG_EXPIRED=2, VG_OWNER=3, VG_LATCHED=4 } vg_status;
/* Caller-owned, SI radians/Nm, monotonic simulation seconds. Single control thread.
   Epoch is issued by an explicit arm operation; a failed command latches stop. */
typedef struct {
    uint32_t version, owner;
    uint64_t epoch, sequence;
    double timestamp, expires;
    const double *values;
    size_t count;
} vg_command;
typedef struct {
    uint32_t owner, armed;
    uint64_t epoch, sequence;
    double now, expires;
} vg_gate;
void vg_init(vg_gate *gate);
uint64_t vg_arm(vg_gate *gate, uint32_t owner, double now);
vg_status vg_check(vg_gate *gate, const vg_command *cmd, double now,
                   const double *lower, const double *upper, size_t count);
vg_status vg_watchdog(vg_gate *gate, double now);
#ifdef __cplusplus
}
#endif
#endif
