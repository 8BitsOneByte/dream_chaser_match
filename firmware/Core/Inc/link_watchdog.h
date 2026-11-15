#ifndef LINK_WATCHDOG_H
#define LINK_WATCHDOG_H
#include <stdint.h>
#define LINK_TIMEOUT_MS 3000U
typedef struct {
    uint32_t last_ms;
    uint32_t last_seq;
    uint8_t maze, seen, fault, seq_valid;
} LinkWatchdog;
void Link_Enter(LinkWatchdog *s, uint32_t now);
void Link_Exit(LinkWatchdog *s);
int Link_Heartbeat(LinkWatchdog *s, uint32_t now, uint32_t seq);
int Link_Check(LinkWatchdog *s, uint32_t now);
int Link_CanMove(const LinkWatchdog *s, uint32_t now);
#endif
