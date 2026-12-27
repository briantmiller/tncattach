#include "LoRaKISS.h"

#include <math.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <syslog.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "KISS.h"
#include "SFPolicy.h"

extern bool verbose;
extern bool daemonize;
extern void kiss_serial_read(uint8_t sbyte);

bool lk_enabled = false;
int lk_window = 2;
int lk_codel_target_ms = 0;
int lk_queue_bytes = 65536;
bool lk_adapt = false;
int lk_adapt_period = 30;
int lk_adapt_period_max = 0;
float lk_sf_hysteresis = 2;
int lk_sf_hold = 4;
const char* lk_adapt_log = NULL;
static FILE* adapt_log_f;
float lk_sf_margin = 8;
int lk_sf_min = 5;

#define HW_FLOW 0x81
#define HW_ADAPT_STATUS 0x82
#define HW_ADAPT 0x83
#define HW_ADAPT_TARGET 0x84
#define ADAPT_KEEPALIVE_S 5
#define PRIO_MAX_LEN 128      // frames this small (ACKs, hellos) go first
#define REPORT_STALE_MS 1000  // re-request reports after this much silence
#define LOST_AFTER_MS 1500    // unseen frames this old were lost on serial
#define STATS_EVERY_MS 10000

// ---------------------------------------------------------------------------
// Time and logging
// ---------------------------------------------------------------------------
static uint64_t now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void lk_log(const char* msg) {
    if (daemonize) {
        syslog(LOG_NOTICE, "%s", msg);
    } else if (verbose) {
        printf("%s\r\n", msg);
    }
}

// ---------------------------------------------------------------------------
// Queue: two FIFOs, strict priority for small frames, CoDel on the bulk one
// ---------------------------------------------------------------------------
typedef struct pkt {
    struct pkt* next;
    uint64_t enq_ms;
    int len;
    uint8_t data[];
} pkt_t;

typedef struct {
    pkt_t* head;
    pkt_t* tail;
    int bytes;
    int count;
} fifo_t;

static fifo_t prio_q, bulk_q;

static void fifo_push(fifo_t* q, pkt_t* p) {
    p->next = NULL;
    if (q->tail) q->tail->next = p; else q->head = p;
    q->tail = p;
    q->bytes += p->len;
    q->count++;
}

static pkt_t* fifo_pop(fifo_t* q) {
    pkt_t* p = q->head;
    if (!p) return NULL;
    q->head = p->next;
    if (!q->head) q->tail = NULL;
    q->bytes -= p->len;
    q->count--;
    return p;
}

// Statistics
static uint64_t st_enq, st_sent, st_tail_drop, st_codel_drop, st_lost, st_resync;

// CoDel state (RFC 8289) for the bulk queue.
static uint64_t cd_first_above, cd_drop_next;
static uint32_t cd_count, cd_lastcount;
static bool cd_dropping;
static double svc_ewma_ms = 0;  // how long the radio takes per packet

static uint64_t codel_target(void) {
    if (lk_codel_target_ms > 0) return (uint64_t)lk_codel_target_ms;
    // A few packets' worth of airtime is normal queueing on this link; tested
    // in simulation, 2x cost TCP 10% to needless drops and 4x matched stock.
    double t = 4 * svc_ewma_ms;
    return t < 400 ? 400 : (uint64_t)t;
}
static uint64_t codel_interval(void) {
    uint64_t i = 8 * codel_target();
    return i < 2000 ? 2000 : i;
}

static uint64_t control_law(uint64_t t, uint32_t count) {
    return t + (uint64_t)(codel_interval() / sqrt((double)count));
}

// Pops the bulk head and reports whether CoDel would allow dropping it.
static pkt_t* codel_pop(uint64_t now, bool* ok_to_drop) {
    *ok_to_drop = false;
    pkt_t* p = fifo_pop(&bulk_q);
    if (!p) {
        cd_first_above = 0;
        return NULL;
    }
    uint64_t sojourn = now - p->enq_ms;
    if (sojourn < codel_target() || bulk_q.bytes + p->len <= 1600) {
        cd_first_above = 0;  // below target, or less than one packet queued
    } else if (cd_first_above == 0) {
        cd_first_above = now + codel_interval();
    } else if (now >= cd_first_above) {
        *ok_to_drop = true;
    }
    return p;
}

static void drop(pkt_t* p) {
    st_codel_drop++;
    free(p);
}

static pkt_t* codel_dequeue(uint64_t now) {
    bool ok;
    pkt_t* p = codel_pop(now, &ok);
    if (!p) {
        cd_dropping = false;
        return NULL;
    }
    if (cd_dropping) {
        if (!ok) {
            cd_dropping = false;
        } else {
            while (now >= cd_drop_next && cd_dropping) {
                drop(p);
                cd_count++;
                p = codel_pop(now, &ok);
                if (!p || !ok) {
                    cd_dropping = false;
                } else {
                    cd_drop_next = control_law(cd_drop_next, cd_count);
                }
            }
        }
    } else if (ok) {
        drop(p);
        p = codel_pop(now, &ok);
        cd_dropping = true;
        uint32_t delta = cd_count - cd_lastcount;
        cd_count = (delta > 1 && now - cd_drop_next < 16 * codel_interval()) ? delta : 1;
        cd_drop_next = control_law(now, cd_count);
        cd_lastcount = cd_count;
    }
    return p;
}

void lk_enqueue(const uint8_t* frame, int len) {
    st_enq++;
    fifo_t* q = len <= PRIO_MAX_LEN ? &prio_q : &bulk_q;
    if (prio_q.bytes + bulk_q.bytes + len > lk_queue_bytes) {
        st_tail_drop++;
        return;
    }
    pkt_t* p = malloc(sizeof *p + len);
    if (!p) {
        st_tail_drop++;
        return;
    }
    p->enq_ms = now_ms();
    p->len = len;
    memcpy(p->data, frame, len);
    fifo_push(q, p);
}

// ---------------------------------------------------------------------------
// Flow state from the radio's reports
// ---------------------------------------------------------------------------
static int tnc;
static bool have_report;
static uint16_t fw_boot;
static uint32_t fw_seen;      // data frames the radio decoded (accepted + rejected)
static uint32_t fw_rejected;  // of those, dropped by the radio
static uint32_t fw_queued;    // packets waiting in the radio, including the one on air
static uint32_t sent;         // data frames tncattach wrote
static uint64_t last_send_ms, last_report_ms, last_request_ms, last_stats_ms;

static uint32_t get_u32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static void request_reports(void) {
    uint8_t f[] = {FEND, CMD_SETHARDWARE, HW_FLOW, 0x01, FEND};
    if (write(tnc, f, sizeof f) < 0) { /* the next request retries */ }
    last_request_ms = now_ms();
}

// Writes a SetHardware frame with KISS escaping.
#define SETHW_MAX 64
void lk_send_sethw(const uint8_t* body, int len) {
    uint8_t f[2 * SETHW_MAX + 3];
    int n = 0;
    f[n++] = FEND;
    f[n++] = CMD_SETHARDWARE;
    for (int i = 0; i < len && i < SETHW_MAX; i++) {
        if (body[i] == FEND) { f[n++] = FESC; f[n++] = TFEND; }
        else if (body[i] == FESC) { f[n++] = FESC; f[n++] = TFESC; }
        else f[n++] = body[i];
    }
    f[n++] = FEND;
    if (write(tnc, f, n) < 0) { /* retried by the watchdog */ }
}

// ---------------------------------------------------------------------------
// Adaptive spreading factor
// ---------------------------------------------------------------------------
static sfp_t sfp;
static sfp_status_t last_adapt;   // the radio's last status report
static bool have_adapt;
static bool adapt_requested;
static bool adapt_off_sent;
static uint64_t last_adapt_req_ms, last_status_ms;

static void request_adapt(void) {
    // The radio needs keepalive <= period / 4: 5 s, or less for periods
    // under 20 s (otherwise it refuses, and adaptive SF never comes on).
    const int keep = lk_adapt_period / 4 < ADAPT_KEEPALIVE_S ? lk_adapt_period / 4 : ADAPT_KEEPALIVE_S;
    uint8_t b[] = {HW_ADAPT, 1, (uint8_t)lk_adapt_period, (uint8_t)keep,
                   (uint8_t)lk_adapt_period_max};
    lk_send_sethw(b, sizeof b);
    adapt_requested = true;
    last_adapt_req_ms = now_ms();
}

static void adapt_status(const uint8_t* p, int len) {
    sfp_status_t s;
    if (!sfp_parse_status(p, (size_t)len, &s)) return;
    last_status_ms = now_ms();
    last_adapt = s;
    have_adapt = true;
    uint8_t target = sfp_decide(&sfp, &s, last_status_ms);
    if (adapt_log_f) {
        // One line per report: what the radio measured and what the policy
        // made of it (the bench and the campaign report read this).
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        fprintf(adapt_log_f, "%lld %s %u %u %u %u %s%s%s%s%s %u %d",
                (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000, s.leader ? "L" : "F",
                s.data_sf, s.next_sf, s.min_sf, s.period_s, s.fallback ? "f" : "",
                s.mismatch ? "m" : "", s.foreign ? "o" : "", s.in_window ? "w" : "",
                (s.fallback || s.mismatch || s.foreign || s.in_window) ? "" : "-", s.epoch,
                s.n_peers);
        for (int i = 0; i < s.n_peers; i++) {
            const sfp_peer_t* q = &s.peers[i];
            if (q->have_tx)
                fprintf(adapt_log_f, " [%04x %.2f %.2f %d %d %u]", q->id, q->snr_rx, q->snr_tx,
                        q->age_s, q->data_ok, q->min_sf);
            else
                fprintf(adapt_log_f, " [%04x %.2f ? %d %d %u]", q->id, q->snr_rx, q->age_s,
                        q->data_ok, q->min_sf);
        }
        if (s.load.have)
            fprintf(adapt_log_f, " load %u %u %u %u %u %d %d", s.load.tx_pct, s.load.rx_pct,
                    s.load.busy, s.load.giveups, s.load.garbled, s.load.starved, s.load.deferred);
        else
            fprintf(adapt_log_f, " load - - - - - - -");
        fprintf(adapt_log_f, " | %u %s\n", target, sfp.reason);
    }
    char msg[256];
    if (verbose && !daemonize) {
        int o = snprintf(msg, sizeof msg, "lorakiss: SF%u%s%s%s%s, epoch %u, %d peer(s)",
                         s.data_sf, s.leader ? " leader" : " follower",
                         s.fallback ? ", fell back" : "", s.mismatch ? ", mismatch" : "",
                         s.foreign ? ", other network nearby" : "", s.epoch, s.n_peers);
        if (s.load.have)
            o += snprintf(msg + o, sizeof msg - o, ", channel %s (tx %u%% rx %u%% busy %u "
                          "give-ups %u crc %u%s%s)", sfp_channel_name(sfp_classify(&s.load)),
                          s.load.tx_pct, s.load.rx_pct, s.load.busy, s.load.giveups,
                          s.load.garbled, s.load.starved ? " starved" : "",
                          s.load.deferred ? " fallback held" : "");
        for (int i = 0; i < s.n_peers && o < (int)sizeof msg - 48; i++) {
            const sfp_peer_t* q = &s.peers[i];
            o += snprintf(msg + o, sizeof msg - o, " | %04x rx %.1f tx %s%.1f dB %ds%s", q->id,
                          q->snr_rx, q->have_tx ? "" : "?", q->snr_tx, q->age_s,
                          q->data_ok ? "" : " no data");
        }
        printf("%s\r\n", msg);
    }
    if (target) {
        uint8_t b[] = {HW_ADAPT_TARGET, target};
        lk_send_sethw(b, sizeof b);
        snprintf(msg, sizeof msg, "lorakiss: asking for SF%u: %s", target, sfp.reason);
        if (daemonize) syslog(LOG_NOTICE, "%s", msg);
        else printf("%s\r\n", msg);
    }
}

// A synchronous request in progress (lk_request), before the main loop.
static int sync_sub = -1;
static uint8_t sync_buf[SETHW_MAX];
static int sync_len = -1;

void lk_hw_frame(const uint8_t* p, int len) {
    if (len < 1) return;
    if (sync_sub >= 0 && p[0] == sync_sub && sync_len < 0) {
        sync_len = len < SETHW_MAX ? len : SETHW_MAX;
        memcpy(sync_buf, p, sync_len);
    }
    lk_ctl_radio_frame(p, len);  // replies that control-socket clients wait for
    if (p[0] == HW_ADAPT_STATUS) {
        if (lk_adapt) adapt_status(p, len);
        return;
    }
    if (len < 19 || p[0] != HW_FLOW) return;  // RX reports etc. are ignored
    uint16_t boot = (uint16_t)((p[1] << 8) | p[2]);
    uint32_t accepted = get_u32(p + 3);
    uint32_t rejected = get_u32(p + 7);
    // p + 11: packets the radio has taken off its queue (unused here)
    uint32_t queued = p[15];
    uint16_t service_ms = (uint16_t)((p[17] << 8) | p[18]);

    uint32_t seen = accepted + rejected;
    if (!have_report || boot != fw_boot) {
        if (have_report) {
            st_resync++;
            lk_log("lorakiss: radio restarted, resynchronising");
            lk_resend_settings();     // unsaved command-line settings were lost
            adapt_requested = false;  // a restarted radio has adaptive SF off
        }
        sent = seen;  // whatever was in flight is gone
    }
    if (have_report && boot == fw_boot && rejected > fw_rejected) {
        // The radio dropped frames (queue full or too big): a window larger
        // than the radio's queue, or a host other than us writing to it.
        st_tail_drop += rejected - fw_rejected;
    }
    if ((int32_t)(sent - seen) < 0) sent = seen;  // frames we did not count

    have_report = true;
    fw_boot = boot;
    fw_seen = seen;
    fw_rejected = rejected;
    fw_queued = queued;
    last_report_ms = now_ms();
    if (service_ms > 0) {
        svc_ewma_ms = svc_ewma_ms == 0 ? service_ms : 0.8 * svc_ewma_ms + 0.2 * service_ms;
    }

    // Frames written long ago that an idle radio still has not seen were
    // lost on the serial link; stop counting them as in flight.
    if (sent != seen && queued == 0 && last_report_ms - last_send_ms > LOST_AFTER_MS) {
        st_lost += sent - seen;
        sent = seen;
    }
}

static uint32_t in_flight(void) {
    return fw_queued + (sent - fw_seen);
}

void lk_pump(void) {
    uint64_t now = now_ms();
    if (now - last_report_ms > REPORT_STALE_MS && now - last_request_ms > REPORT_STALE_MS) {
        request_reports();  // reports stop if the radio restarts
    }
    if (!lk_adapt && have_report && !adapt_off_sent) {
        // Adaptive SF stays on in the radio until it restarts: turn it off
        // when this tncattach runs without --adapt-sf, so the SF is the fixed
        // one asked for.
        uint8_t b[] = {HW_ADAPT, 0};
        lk_send_sethw(b, sizeof b);
        adapt_off_sent = true;
    }
    if (lk_adapt && have_report) {
        // Turn adaptive SF on at start and after a radio restart. A radio
        // with it on reports every window; three periods of silence mean
        // it lost the setting some other way.
        const int longest = lk_adapt_period_max > lk_adapt_period ? lk_adapt_period_max
                                                                  : lk_adapt_period;
        const uint64_t period_ms = (uint64_t)longest * 1000;
        if (!adapt_requested ||
            (now - last_status_ms > 3 * period_ms && now - last_adapt_req_ms > 3 * period_ms)) {
            request_adapt();
        }
    }
    while (have_report && in_flight() < (uint32_t)lk_window) {
        pkt_t* p = fifo_pop(&prio_q);
        if (!p) p = codel_dequeue(now);
        if (!p) break;
        kiss_write_frame(tnc, p->data, p->len);
        free(p);
        sent++;
        st_sent++;
        last_send_ms = now;
    }
    if (verbose && !daemonize && now - last_stats_ms >= STATS_EVERY_MS) {
        last_stats_ms = now;
        printf("lorakiss: queued %d+%d pkts (%d B), in radio %u, service %.0f ms, "
               "target %llu ms | sent %llu, codel drops %llu, full drops %llu, "
               "lost on serial %llu\r\n",
               prio_q.count, bulk_q.count, prio_q.bytes + bulk_q.bytes, in_flight(),
               svc_ewma_ms, (unsigned long long)codel_target(),
               (unsigned long long)st_sent, (unsigned long long)st_codel_drop,
               (unsigned long long)st_tail_drop, (unsigned long long)st_lost);
    }
}

int lk_poll_timeout(void) {
    return 100;
}

int lk_request(const uint8_t* body, int len, uint8_t reply_sub, uint8_t* out, int out_max,
               int timeout_ms) {
    sync_sub = reply_sub;
    sync_len = -1;
    lk_send_sethw(body, len);
    const uint64_t deadline = now_ms() + timeout_ms;
    uint8_t buf[512];
    while (sync_len < 0 && now_ms() < deadline) {
        struct pollfd pfd = {.fd = tnc, .events = POLLIN};
        if (poll(&pfd, 1, 50) > 0 && (pfd.revents & POLLIN)) {
            int n = read(tnc, buf, sizeof buf);
            for (int i = 0; i < n; i++) kiss_serial_read(buf[i]);
        }
    }
    sync_sub = -1;
    if (sync_len < 0) return -1;
    const int n = sync_len < out_max ? sync_len : out_max;
    memcpy(out, sync_buf, n);
    return n;
}

static uint64_t start_ms;

size_t lk_status_text(char* o, size_t max) {
    const uint64_t now = now_ms();
    size_t n = 0;
#define ADD(...) do { if (n < max) n += (size_t)snprintf(o + n, max - n, __VA_ARGS__); } while (0)
    ADD("uptime_s=%llu\n", (unsigned long long)((now - start_ms) / 1000));
    ADD("radio_answering=%s\n", have_report && now - last_report_ms < 3000 ? "yes" : "no");
    ADD("radio_boot_id=%04x\n", fw_boot);
    uint8_t cid[6];
    if (lk_chip_id(cid)) {
        ADD("radio_chip_id=%02x:%02x:%02x:%02x:%02x:%02x\n", cid[0], cid[1], cid[2], cid[3],
            cid[4], cid[5]);
    }
    ADD("last_flow_report_ms=%llu\n", (unsigned long long)(now - last_report_ms));
    ADD("window=%d\n", lk_window);
    ADD("in_radio=%u\n", in_flight());
    ADD("queue_small_pkts=%d\n", prio_q.count);
    ADD("queue_bulk_pkts=%d\n", bulk_q.count);
    ADD("queue_bytes=%d\n", prio_q.bytes + bulk_q.bytes);
    ADD("queue_limit_bytes=%d\n", lk_queue_bytes);
    ADD("service_ms=%.0f\n", svc_ewma_ms);
    ADD("codel_target_ms=%llu\n", (unsigned long long)codel_target());
    ADD("pkts_in=%llu\n", (unsigned long long)st_enq);
    ADD("pkts_sent=%llu\n", (unsigned long long)st_sent);
    ADD("codel_drops=%llu\n", (unsigned long long)st_codel_drop);
    ADD("full_drops=%llu\n", (unsigned long long)st_tail_drop);
    ADD("lost_on_serial=%llu\n", (unsigned long long)st_lost);
    ADD("radio_restarts=%llu\n", (unsigned long long)st_resync);
    ADD("adapt=%s\n", lk_adapt ? "on" : "off");
    if (lk_adapt) {
        ADD("adapt_period_s=%d\n", lk_adapt_period);
        if (lk_adapt_period_max > lk_adapt_period)
            ADD("adapt_period_max_s=%d\n", lk_adapt_period_max);
        ADD("adapt_margin_db=%.1f\n", lk_sf_margin);
        ADD("adapt_last_status_ms=%llu\n",
            have_adapt ? (unsigned long long)(now - last_status_ms) : 0ULL);
        if (have_adapt) {
            ADD("adapt_role=%s\n", last_adapt.leader ? "leader" : "follower");
            ADD("adapt_data_sf=%u\n", last_adapt.data_sf);
            ADD("adapt_next_sf=%u\n", last_adapt.next_sf);
            ADD("adapt_peers=%d\n", last_adapt.n_peers);
            ADD("adapt_period_now_s=%u\n", last_adapt.period_s);
            if (last_adapt.load.have) {
                const sfp_load_t* l = &last_adapt.load;
                ADD("channel=%s\n", sfp_channel_name(sfp_classify(l)));
                ADD("channel_tx_pct=%u\n", l->tx_pct);
                ADD("channel_rx_pct=%u\n", l->rx_pct);
                ADD("channel_busy_checks=%u\n", l->busy);
                ADD("channel_giveups=%u\n", l->giveups);
                ADD("channel_crc_errors=%u\n", l->garbled);
                ADD("channel_starved=%d\n", l->starved);
                ADD("channel_fallback_held=%d\n", l->deferred);
            }
        }
        ADD("adapt_decision=%s\n", sfp.reason[0] ? sfp.reason : "-");
    }
#undef ADD
    return n < max ? n : max;
}

bool lk_start(int tnc_fd, int timeout_ms) {
    tnc = tnc_fd;
    start_ms = now_ms();
    sfp_init(&sfp);
    sfp.margin_db = lk_sf_margin;
    sfp.hysteresis_db = lk_sf_hysteresis;
    sfp.hold_periods = lk_sf_hold;
    if (lk_adapt_log && !adapt_log_f) {
        adapt_log_f = fopen(lk_adapt_log, "a");
        if (adapt_log_f) {
            setvbuf(adapt_log_f, NULL, _IOLBF, 0);
            fprintf(adapt_log_f, "# t_ms role data_sf next_sf min_sf period_s flags epoch n_peers "
                    "[peer snr_rx snr_tx age data_ok min_sf]... load tx%% rx%% busy giveups crc "
                    "starved held | target reason\n");
        } else {
            perror("Could not open the --adapt-log file");
        }
    }
    sfp.min_sf = (uint8_t)lk_sf_min;
    // Keep DTR/RTS released so boards with an auto-reset circuit (T3 V1.x,
    // Heltec V3) keep running. Opening the port may already have reset the
    // board; the retries below wait for it to boot.
    int lines = TIOCM_DTR | TIOCM_RTS;
    ioctl(tnc, TIOCMBIC, &lines);
    tcflush(tnc, TCIOFLUSH);

    uint64_t deadline = now_ms() + timeout_ms;
    uint8_t buf[512];
    while (!have_report && now_ms() < deadline) {
        if (now_ms() - last_request_ms >= 400) request_reports();
        struct pollfd pfd = {.fd = tnc, .events = POLLIN};
        if (poll(&pfd, 1, 100) > 0 && (pfd.revents & POLLIN)) {
            int n = read(tnc, buf, sizeof buf);
            for (int i = 0; i < n; i++) kiss_serial_read(buf[i]);
        }
    }
    return have_report;
}
