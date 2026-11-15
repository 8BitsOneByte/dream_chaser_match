#include "link_watchdog.h"
void Link_Enter(LinkWatchdog *s, uint32_t now) {
    s->maze=1; s->seen=0; s->fault=0; s->last_ms=now;
}
void Link_Exit(LinkWatchdog *s) {
    s->maze=0; s->seen=0; s->fault=0;
}
int Link_Heartbeat(LinkWatchdog *s, uint32_t now, uint32_t seq) {
    if (s->seq_valid && s->last_seq==seq) return 0;
    s->seq_valid=1; s->last_seq=seq; s->last_ms=now; s->seen=1;
    /* A heartbeat NEVER clears a latched fault. */
    return 1;
}
int Link_Check(LinkWatchdog *s, uint32_t now) {
    if (s->maze && !s->fault && (uint32_t)(now-s->last_ms)>=LINK_TIMEOUT_MS) {
        s->fault=1; return 1;
    }
    return 0;
}
int Link_CanMove(const LinkWatchdog *s, uint32_t now) {
    return s->maze && s->seen && !s->fault && (uint32_t)(now-s->last_ms)<LINK_TIMEOUT_MS;
}
