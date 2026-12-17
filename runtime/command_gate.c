#include "visual/abi.h"
#include <math.h>
#include <string.h>
void vg_init(vg_gate *g) { if(g) memset(g,0,sizeof(*g)); }
uint64_t vg_arm(vg_gate *g,uint32_t owner,double now) {
    if(!g||!owner||!isfinite(now)||now<0||g->epoch==UINT64_MAX) return 0;
    g->owner=owner;g->armed=1;g->sequence=0;g->now=now;g->expires=now;
    return ++g->epoch;
}
static vg_status fault(vg_gate *g,vg_status status) {if(g)g->armed=0;return status;}
vg_status vg_watchdog(vg_gate *g,double now) {
    if(!g||!g->armed)return VG_LATCHED;
    if(!isfinite(now)||now<g->now)return fault(g,VG_INVALID);
    g->now=now;
    if(now>g->expires)return fault(g,VG_EXPIRED);
    return VG_OK;
}
vg_status vg_check(vg_gate *g,const vg_command *c,double now,const double *lo,const double *hi,size_t n) {
    if(!g||!g->armed)return VG_LATCHED;
    if(g->sequence&&isfinite(now)&&now>g->expires)return fault(g,VG_EXPIRED);
    if(!c||!lo||!hi||!c->values||!n||c->count!=n||c->version!=VISUAL_ABI_VERSION
       ||!isfinite(now)||now<g->now||!isfinite(c->timestamp)||!isfinite(c->expires)
       ||c->timestamp<0||c->timestamp>now||c->expires<=c->timestamp||!c->sequence
       ||c->sequence<=g->sequence)return fault(g,VG_INVALID);
    if(c->owner!=g->owner||c->epoch!=g->epoch)return fault(g,VG_OWNER);
    if(now>c->expires)return fault(g,VG_EXPIRED);
    for(size_t i=0;i<n;++i)
        if(!isfinite(c->values[i])||!isfinite(lo[i])||!isfinite(hi[i])||lo[i]>hi[i]
           ||c->values[i]<lo[i]||c->values[i]>hi[i])return fault(g,VG_INVALID);
    g->sequence=c->sequence;g->now=now;g->expires=c->expires;
    return VG_OK;
}
