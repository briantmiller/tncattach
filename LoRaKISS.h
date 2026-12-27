// LoRaKISS support for tncattach: paces writes to the radio using the flow
// reports the LoRaKISS firmware sends, and queues packets in tncattach with
// small packets first and CoDel on the rest.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <poll.h>

extern bool lk_enabled;
extern int lk_window;           // packets allowed in flight (in the radio)
extern int lk_codel_target_ms;  // 0 = derive from the radio's service time
extern int lk_queue_bytes;      // tncattach queue limit

// Adaptive spreading factor (--adapt-sf): the radios run the schedule and
// the switching; tncattach chooses the SF when its radio is the leader.
extern bool lk_adapt;
extern int lk_adapt_period;     // s between SF12 discovery windows
extern int lk_adapt_period_max; // s: a stable network may stretch the period to this (0 = off)
extern float lk_sf_hysteresis;  // dB more SNR needed to move to a faster SF (default 2)
extern int lk_sf_hold;          // periods without a faster SF after a failure (default 4)
extern const char* lk_adapt_log; // file: one line per adaptive-SF status report (NULL = none)
extern float lk_sf_margin;      // dB kept above an SF's decoding limit
extern int lk_sf_min;           // fastest SF allowed

// Clears DTR/RTS, asks the radio for flow reports and waits for the first.
// Returns false if the radio does not answer within `timeout_ms`.
bool lk_start(int tnc_fd, int timeout_ms);

// A packet read from the network interface.
void lk_enqueue(const uint8_t* frame, int len);

// A KISS SETHARDWARE (0x06) frame from the radio, unescaped, without the
// command byte.
void lk_hw_frame(const uint8_t* p, int len);

// Writes queued packets while the radio has room; runs the watchdog. Call
// after any event and at least every 100 ms.
void lk_pump(void);

// Milliseconds until lk_pump() next needs to run, for poll().
int lk_poll_timeout(void);

// Writes a SetHardware frame (body = sub-command and arguments) to the radio.
void lk_send_sethw(const uint8_t* body, int len);

// Before the main loop only: sends a SetHardware request and waits for the
// radio's reply with sub-command `reply_sub`. Returns the reply length (copied
// to `out`, starting with the sub-command) or -1 on timeout.
int lk_request(const uint8_t* body, int len, uint8_t reply_sub, uint8_t* out, int out_max,
               int timeout_ms);

// tncattach's own state as key=value lines (for the control socket).
size_t lk_status_text(char* out, size_t max);

// ---- LoRaKISSCtl.c: radio settings, interface set-up, control socket ----

// Radio settings given on the command line; -1 (or NULL) = leave as is.
extern double lk_set_freq_mhz;
extern int lk_set_bw_khz, lk_set_cr, lk_set_power, lk_set_sync, lk_set_preamble, lk_set_sf;
extern long lk_set_node_id, lk_set_net_id;
extern bool lk_set_save;
// Interface: MAC ("auto" = 02:4c:4b:00:00:NN from the IPv4 address) and
// static neighbours.
extern const char* lk_mac;
bool lk_add_neigh(const char* spec);  // "IP=MAC"
// Control socket path; NULL = /run/tncattach-<interface>.sock, "none" = off.
extern const char* lk_ctl_path;

// Applies the settings above. Returns false (after printing why) on failure.
bool lk_apply_settings(void);
// After a radio restart: sends them again without waiting (not saved).
void lk_resend_settings(void);
// The radio's factory chip id (its MAC), if it reported one.
bool lk_chip_id(uint8_t out[6]);
// Called by open_tap() with the interface down, and after it is up.
bool lk_tap_before_up(int inet_fd, const char* ifname, const char* ipv4_addr);
bool lk_tap_after_up(int inet_fd, const char* ifname);
// Opens the control socket (after the interface exists).
bool lk_ctl_open(const char* ifname);
void lk_ctl_close(void);
// Adds the socket's descriptors to a poll set; returns how many.
int lk_ctl_fill(struct pollfd* fds, int max);
// Services them after poll().
void lk_ctl_service(struct pollfd* fds, int n);
// Hands a SetHardware frame from the radio to clients waiting for it.
void lk_ctl_radio_frame(const uint8_t* p, int len);
#define LK_CTL_MAX_FDS 5
