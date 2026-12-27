// Spreading-factor policy for LoRaKISS adaptive SF (tncattach --adapt-sf).
//
// Pure C, no I/O: parses the radio's status report (SetHardware 0x82) and
// decides which data SF the leader should ask for. The radio does the
// switching, the schedule and the rollback; this only chooses.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SFP_MAX_PEERS 4

typedef struct {
    uint16_t id;
    float snr_rx;      // dB, how we hear the peer
    float snr_tx;      // dB, how the peer hears us
    bool have_tx;
    int age_s;
    bool data_ok;      // heard at the data SF during the last data phase
    uint8_t min_sf;
} sfp_peer_t;

// Channel load over the data phase just ended (firmware with the load block).
typedef struct {
    bool have;          // false: older firmware, no load data
    uint8_t tx_pct;     // our airtime
    uint8_t rx_pct;     // decoded airtime from our network
    uint8_t busy;       // busy channel checks (saturates at 255)
    uint8_t giveups;    // listen before talk gave up and sent anyway
    uint8_t garbled;    // frames that failed their CRC
    bool starved;       // the peers not heard for a keepalive interval
    bool deferred;      // a fallback was held back because the channel was busy
} sfp_load_t;

typedef enum { SFP_CH_UNKNOWN, SFP_CH_QUIET, SFP_CH_LOADED, SFP_CH_CONGESTED } sfp_channel_t;

typedef struct {
    bool on, leader, synced, in_window, fallback, mismatch;
    bool foreign;  // another network (different network id) heard recently
    uint8_t epoch, data_sf, next_sf, min_sf, period_s;
    int n_peers;
    sfp_peer_t peers[SFP_MAX_PEERS];
    sfp_load_t load;
} sfp_status_t;

typedef struct {
    // Settings
    float margin_db;      // SNR kept above an SF's limit (default 8)
    float hysteresis_db;  // extra SNR needed to move to a faster SF (default 2)
    uint8_t min_sf;       // never faster than this (default 5; the radios may limit more)
    int hold_periods;     // after a failed SF, no faster SF for this many periods (default 4)
    // State
    uint64_t hold_until_ms;
    uint8_t last_target;
    sfp_channel_t channel;  // how the last report's data phase looked
    char reason[128];     // why the last decision was made, for logs
} sfp_t;

// Quiet: little traffic. Loaded: busy but working (our or the peer's frames
// fill the channel). Congested: signs that frames are being lost to
// contention (give-ups, garbled frames, starvation, a held-back fallback).
sfp_channel_t sfp_classify(const sfp_load_t* l);
const char* sfp_channel_name(sfp_channel_t c);

void sfp_init(sfp_t* p);

// Lowest SNR (dB) each SF can decode.
float sfp_snr_limit(uint8_t sf);

// Parses a status report (the bytes after the KISS command byte, starting
// with 0x82). Returns false if it is malformed.
bool sfp_parse_status(const uint8_t* b, size_t len, sfp_status_t* s);

// Returns the SF to ask the radio for, or 0 to leave things as they are.
// Link quality (SNR) decides the SF; channel load only decides whether a
// failure is blamed on the SF: a congested channel never makes it slower.
uint8_t sfp_decide(sfp_t* p, const sfp_status_t* s, uint64_t now_ms);
