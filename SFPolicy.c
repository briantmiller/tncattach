#include "SFPolicy.h"

#include <stdio.h>
#include <string.h>

void sfp_init(sfp_t* p) {
    memset(p, 0, sizeof *p);
    p->margin_db = 8;
    p->hysteresis_db = 2;
    p->min_sf = 5;
    p->hold_periods = 4;
}

float sfp_snr_limit(uint8_t sf) {
    return -2.5f * (float)(sf - 4);
}

bool sfp_parse_status(const uint8_t* b, size_t len, sfp_status_t* s) {
    if (len < 8 || b[0] != 0x82) return false;
    memset(s, 0, sizeof *s);
    s->on = b[1] & 1;
    s->leader = b[1] & 2;
    s->synced = b[1] & 4;
    s->in_window = b[1] & 8;
    s->fallback = b[1] & 16;
    s->mismatch = b[1] & 32;
    s->foreign = b[1] & 64;
    s->epoch = b[2];
    s->data_sf = b[3];
    s->next_sf = b[4];
    s->min_sf = b[5];
    s->period_s = b[6];
    s->n_peers = b[7];
    if (s->n_peers > SFP_MAX_PEERS || len < 8 + 7 * (size_t)s->n_peers) return false;
    const size_t lo = 8 + 7 * (size_t)s->n_peers;
    if (len >= lo + 6) {
        sfp_load_t* l = &s->load;
        l->have = true;
        l->tx_pct = b[lo];
        l->rx_pct = b[lo + 1];
        l->busy = b[lo + 2];
        l->giveups = b[lo + 3];
        l->garbled = b[lo + 4];
        l->starved = b[lo + 5] & 1;
        l->deferred = b[lo + 5] & 2;
    }
    for (int i = 0; i < s->n_peers; i++) {
        const uint8_t* q = b + 8 + 7 * i;
        sfp_peer_t* p = &s->peers[i];
        p->id = (uint16_t)((q[0] << 8) | q[1]);
        p->snr_rx = (int8_t)q[2] / 4.0f;
        p->have_tx = (int8_t)q[3] != -128;
        p->snr_tx = p->have_tx ? (int8_t)q[3] / 4.0f : 0;
        p->age_s = q[4];
        p->data_ok = q[5] != 0;
        p->min_sf = q[6];
    }
    return true;
}

sfp_channel_t sfp_classify(const sfp_load_t* l) {
    if (!l->have) return SFP_CH_UNKNOWN;
    if (l->giveups || l->starved || l->deferred || l->garbled >= 3) return SFP_CH_CONGESTED;
    if (l->tx_pct + l->rx_pct >= 50 || l->busy >= 20) return SFP_CH_LOADED;
    return SFP_CH_QUIET;
}

const char* sfp_channel_name(sfp_channel_t c) {
    switch (c) {
    case SFP_CH_QUIET: return "quiet";
    case SFP_CH_LOADED: return "loaded";
    case SFP_CH_CONGESTED: return "congested";
    default: return "unknown";
    }
}

// Fastest SF in [floor, 12] whose limit plus `need` stays at or below `snr`.
static uint8_t fastest_for(float snr, float need, uint8_t floor_sf) {
    for (uint8_t sf = floor_sf; sf < 12; sf++) {
        if (snr >= sfp_snr_limit(sf) + need) return sf;
    }
    return 12;
}

uint8_t sfp_decide(sfp_t* p, const sfp_status_t* s, uint64_t now_ms) {
    p->channel = sfp_classify(&s->load);
    if (!s->on || !s->leader) {
        snprintf(p->reason, sizeof p->reason, "not the leader");
        return 0;
    }
    const uint64_t period_ms = (uint64_t)(s->period_s ? s->period_s : 30) * 1000;
    uint8_t floor_sf = s->min_sf > p->min_sf ? s->min_sf : p->min_sf;
    if (floor_sf > 12) floor_sf = 12;

    // The weakest direction of the weakest link decides.
    int active = 0;
    bool unknown = false, data_failed = false;
    float worst = 1e9f;
    for (int i = 0; i < s->n_peers; i++) {
        const sfp_peer_t* q = &s->peers[i];
        if ((uint64_t)q->age_s * 1000 >= 3 * period_ms) continue;
        active++;
        if (!q->have_tx) unknown = true;
        if (!q->data_ok) data_failed = true;
        float w = q->snr_rx;
        if (q->have_tx && q->snr_tx < w) w = q->snr_tx;
        if (w < worst) worst = w;
    }

    uint8_t target;
    if (active == 0) {
        target = 12;
        snprintf(p->reason, sizeof p->reason, "no peers: base SF");
    } else if (unknown) {
        target = 12;
        snprintf(p->reason, sizeof p->reason, "waiting to hear how the peer hears us");
    } else if (s->mismatch) {
        // The nodes ran different SFs because a change was not agreed (a lost
        // hello), not because the SF failed. That also explains any fallback
        // reported since: lift the hold and propose again.
        p->hold_until_ms = 0;
        target = fastest_for(worst, p->margin_db + p->hysteresis_db, floor_sf);
        snprintf(p->reason, sizeof p->reason, "SF change was not agreed: proposing SF%u again",
                 target);
    } else if (!s->fallback && s->data_sf != 12 && data_failed &&
               (p->channel == SFP_CH_CONGESTED || p->channel == SFP_CH_LOADED)) {
        // Nothing got through, but the channel was busy and the SNR says the
        // SF works: contention, not range. A slower SF would make every frame
        // longer and the contention worse, so only slow down if the SNR says
        // so.
        const uint8_t keep = fastest_for(worst, p->margin_db, floor_sf);
        target = keep > s->data_sf ? keep : s->data_sf;
        snprintf(p->reason, sizeof p->reason,
                 "no data heard at SF%u but channel %s (tx %u%% rx %u%% busy %u give-ups %u "
                 "crc %u), SNR %.1f dB: SF%u", s->data_sf, sfp_channel_name(p->channel),
                 s->load.tx_pct, s->load.rx_pct, s->load.busy, s->load.giveups,
                 s->load.garbled, worst, target);
    } else if (s->fallback || (s->data_sf != 12 && data_failed)) {
        // The current SF did not carry traffic on a quiet channel (or the
        // radio fell back: it found the channel quiet and the peer silent):
        // the link, not the load. One step slower than the SNR allows, and
        // hold. Older firmware (no load data) falls back on any silence, so
        // there the step is to SF12 as before.
        p->hold_until_ms = now_ms + (uint64_t)p->hold_periods * period_ms;
        uint8_t slower;
        if (s->fallback && !s->load.have) {
            slower = 12;
        } else if (s->fallback) {
            slower = (uint8_t)(fastest_for(worst, p->margin_db + p->hysteresis_db, floor_sf) + 2);
        } else {
            slower = (uint8_t)(s->data_sf + 2);
        }
        target = slower > 12 ? 12 : slower;
        snprintf(p->reason, sizeof p->reason, "SF%u failed (%s, channel %s): SF%u, holding %d periods",
                 s->data_sf, s->fallback ? "radio fell back" : "no data heard",
                 sfp_channel_name(p->channel), target, p->hold_periods);
    } else {
        const uint8_t keep = fastest_for(worst, p->margin_db, floor_sf);
        const uint8_t up = fastest_for(worst, p->margin_db + p->hysteresis_db, floor_sf);
        const uint8_t cur = s->data_sf;
        if (keep > cur) {
            target = keep;  // not enough margin here: slow down at once
            snprintf(p->reason, sizeof p->reason, "SNR %.1f dB too low for SF%u: SF%u", worst,
                     cur, target);
        } else if (up < cur && now_ms >= p->hold_until_ms) {
            target = up;
            snprintf(p->reason, sizeof p->reason, "SNR %.1f dB allows SF%u", worst, target);
        } else {
            target = cur;
            snprintf(p->reason, sizeof p->reason, "SNR %.1f dB: stay at SF%u%s, channel %s", worst,
                     cur, now_ms < p->hold_until_ms ? " (holding)" : "",
                     sfp_channel_name(p->channel));
        }
    }
    p->last_target = target;
    return target != s->next_sf ? target : 0;
}
