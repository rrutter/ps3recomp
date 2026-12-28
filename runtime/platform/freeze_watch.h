/* freeze_watch.h -- a freeze report that needs nothing a frozen game may be holding (freeze_watch.c) */
#ifndef PS3_FREEZE_WATCH_H
#define PS3_FREEZE_WATCH_H
#ifdef __cplusplus
extern "C" {
#endif
/* The report functions print through this: on the watch's own thread the text goes to the watch's own file with plain write(2) calls,
 * anywhere else to stderr as ever. No floating-point formats (they may allocate). */
void ps3_rep(const char* fmt, ...)
#if defined(__GNUC__) || defined(__clang__)
    __attribute__((format(printf, 1, 2)))
#endif
    ;
void ps3_rep_flush(void);
/* every named thread signs in here (ps3_thread_place) */
void ps3_freeze_register(const char* name);
/* Start the watch: no guest flip for `secs` seconds -> a report in `path`, again 5 and 60 seconds later. `prio` > 0: this SCHED_FIFO
 * priority for the watch (it sleeps a second at a time). `extra` (may be 0) runs at the end of the first report. 0 = started. */
int ps3_freeze_watch_start(const char* path, int secs, int prio, unsigned (*flips)(void), void (*extra)(void));
#ifdef __cplusplus
}
#endif
#endif
