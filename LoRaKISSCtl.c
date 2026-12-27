// LoRaKISS extras for tncattach: radio settings at start-up, interface set-up
// (MAC, multicast, static neighbours) and a control socket for diagnostics.
//
// Control socket protocol: KISS frames over a Unix stream socket.
//   client -> tncattach  [FEND 0x06 <sub> <args...> FEND]
//     sub 0xF0           tncattach's own status; reply [0x06 0xF0 <text>],
//                        text = key=value lines
//     other subs         forwarded to the radio; the radio's reply with the
//                        same sub-command is sent back to this client
//     0x81, 0x83         refused (they would break tncattach's own state):
//                        reply [0x06 <sub> 0xFF 0xF6] (status -10)
//   Only SetHardware (0x06) frames are accepted; data frames are ignored.
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <net/if.h>
#include <net/if_arp.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "KISS.h"
#include "LoRaKISS.h"

// ---------------------------------------------------------------------------
// Radio settings
// ---------------------------------------------------------------------------
double lk_set_freq_mhz = -1;
int lk_set_bw_khz = -1, lk_set_cr = -1, lk_set_power = -1000, lk_set_sync = -1;
int lk_set_preamble = -1, lk_set_sf = -1;
long lk_set_node_id = -1, lk_set_net_id = -1;
bool lk_set_save = false;

static void put_u16(uint8_t* p, uint32_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static void put_u32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}

static bool set_one(const char* name, const uint8_t* body, int len, const char* shown) {
    uint8_t r[8];
    const int n = lk_request(body, len, body[0], r, sizeof r, 2000);
    if (n < 3) {
        printf("Error: the radio did not answer the %s setting\r\n", name);
        return false;
    }
    const int16_t st = (int16_t)((r[1] << 8) | r[2]);
    if (st != 0) {
        printf("Error: the radio refused %s %s (status %d)\r\n", name, shown, st);
        return false;
    }
    printf("Radio: %s %s\r\n", name, shown);
    return true;
}

// After a radio restart, from the main loop: sends the settings again without
// waiting for replies (unsaved ones were lost in the restart). Not saved.
void lk_resend_settings(void) {
    uint8_t b[8];
    if (lk_set_freq_mhz > 0) { b[0] = 0x01; put_u32(b + 1, (uint32_t)(lk_set_freq_mhz * 1e6 + 0.5)); lk_send_sethw(b, 5); }
    if (lk_set_bw_khz > 0) { b[0] = 0x02; put_u32(b + 1, (uint32_t)lk_set_bw_khz * 1000); lk_send_sethw(b, 5); }
    if (lk_set_sf > 0) { b[0] = 0x03; b[1] = (uint8_t)lk_set_sf; lk_send_sethw(b, 2); }
    if (lk_set_cr > 0) { b[0] = 0x04; b[1] = (uint8_t)lk_set_cr; lk_send_sethw(b, 2); }
    if (lk_set_power > -1000) { b[0] = 0x05; b[1] = (uint8_t)(int8_t)lk_set_power; lk_send_sethw(b, 2); }
    if (lk_set_sync >= 0) { b[0] = 0x06; b[1] = (uint8_t)lk_set_sync; lk_send_sethw(b, 2); }
    if (lk_set_preamble > 0) { b[0] = 0x07; put_u16(b + 1, (uint32_t)lk_set_preamble); lk_send_sethw(b, 3); }
    if (lk_set_node_id >= 0) { b[0] = 0x0B; put_u16(b + 1, (uint32_t)lk_set_node_id); lk_send_sethw(b, 3); }
    if (lk_set_net_id >= 0) { b[0] = 0x0C; put_u16(b + 1, (uint32_t)lk_set_net_id); lk_send_sethw(b, 3); }
}

static uint8_t chip_id[6];
static bool have_chip_id;

static void query_chip_id(void) {
    const uint8_t q = 0x0D;
    uint8_t r[8];
    if (lk_request(&q, 1, 0x0D, r, sizeof r, 1000) >= 7) {
        memcpy(chip_id, r + 1, 6);
        have_chip_id = true;
    }
}

bool lk_chip_id(uint8_t out[6]) {
    if (have_chip_id) memcpy(out, chip_id, 6);
    return have_chip_id;
}

bool lk_apply_settings(void) {
    uint8_t b[8];
    char shown[32];
    query_chip_id();
    if (have_chip_id) {
        printf("Radio chip id %02x:%02x:%02x:%02x:%02x:%02x\r\n", chip_id[0], chip_id[1],
               chip_id[2], chip_id[3], chip_id[4], chip_id[5]);
    }
    if (lk_set_freq_mhz > 0) {
        b[0] = 0x01; put_u32(b + 1, (uint32_t)(lk_set_freq_mhz * 1e6 + 0.5));
        snprintf(shown, sizeof shown, "%.3f MHz", lk_set_freq_mhz);
        if (!set_one("frequency", b, 5, shown)) return false;
    }
    if (lk_set_bw_khz > 0) {
        b[0] = 0x02; put_u32(b + 1, (uint32_t)lk_set_bw_khz * 1000);
        snprintf(shown, sizeof shown, "%d kHz", lk_set_bw_khz);
        if (!set_one("bandwidth", b, 5, shown)) return false;
    }
    if (lk_set_sf > 0) {
        b[0] = 0x03; b[1] = (uint8_t)lk_set_sf;
        snprintf(shown, sizeof shown, "SF%d", lk_set_sf);
        if (!set_one("spreading factor", b, 2, shown)) return false;
    }
    if (lk_set_cr > 0) {
        b[0] = 0x04; b[1] = (uint8_t)lk_set_cr;
        snprintf(shown, sizeof shown, "4/%d", lk_set_cr);
        if (!set_one("coding rate", b, 2, shown)) return false;
    }
    if (lk_set_power > -1000) {
        b[0] = 0x05; b[1] = (uint8_t)(int8_t)lk_set_power;
        snprintf(shown, sizeof shown, "%d dBm", lk_set_power);
        if (!set_one("power", b, 2, shown)) return false;
    }
    if (lk_set_sync >= 0) {
        b[0] = 0x06; b[1] = (uint8_t)lk_set_sync;
        snprintf(shown, sizeof shown, "0x%02X", lk_set_sync);
        if (!set_one("sync word", b, 2, shown)) return false;
    }
    if (lk_set_preamble > 0) {
        b[0] = 0x07; put_u16(b + 1, (uint32_t)lk_set_preamble);
        snprintf(shown, sizeof shown, "%d symbols", lk_set_preamble);
        if (!set_one("preamble", b, 3, shown)) return false;
    }
    if (lk_set_node_id >= 0) {
        b[0] = 0x0B; put_u16(b + 1, (uint32_t)lk_set_node_id);
        snprintf(shown, sizeof shown, "0x%04lX", lk_set_node_id);
        if (!set_one("node id", b, 3, shown)) return false;
    }
    if (lk_set_net_id >= 0) {
        b[0] = 0x0C; put_u16(b + 1, (uint32_t)lk_set_net_id);
        snprintf(shown, sizeof shown, "%ld", lk_set_net_id);
        if (!set_one("network id", b, 3, shown)) return false;
    }
    if (lk_set_save) {
        b[0] = 0x7F;
        if (!set_one("settings", b, 1, "saved to flash")) return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Interface set-up
// ---------------------------------------------------------------------------
const char* lk_mac = NULL;

#define MAX_NEIGH 16
static struct { struct in_addr ip; uint8_t mac[6]; } neigh[MAX_NEIGH];
static int n_neigh;

static bool parse_mac(const char* s, uint8_t* mac) {
    unsigned v[6];
    char extra;
    if (sscanf(s, "%x:%x:%x:%x:%x:%x%c", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &extra) != 6)
        return false;
    for (int i = 0; i < 6; i++) {
        if (v[i] > 255) return false;
        mac[i] = (uint8_t)v[i];
    }
    return true;
}

bool lk_add_neigh(const char* spec) {
    char ip[64];
    const char* eq = strchr(spec, '=');
    if (!eq || eq - spec >= (long)sizeof ip || n_neigh >= MAX_NEIGH) return false;
    memcpy(ip, spec, eq - spec);
    ip[eq - spec] = 0;
    if (inet_pton(AF_INET, ip, &neigh[n_neigh].ip) != 1) return false;
    if (!parse_mac(eq + 1, neigh[n_neigh].mac)) return false;
    n_neigh++;
    return true;
}

bool lk_tap_before_up(int inet, const char* ifname, const char* ipv4_addr) {
    struct ifreq ifr;
    if (lk_mac) {
        uint8_t mac[6];
        if (strcmp(lk_mac, "radio") == 0) {
            // The radio's factory MAC with the locally-administered bit set
            // (and the multicast bit clear): unique per chip, and it moves
            // with the radio from host to host.
            if (!have_chip_id) {
                printf("Error: --mac radio needs --lorakiss and firmware that reports its chip id\r\n");
                return false;
            }
            memcpy(mac, chip_id, 6);
            mac[0] = (uint8_t)((mac[0] | 0x02) & 0xFE);
        } else if (strcmp(lk_mac, "auto") == 0) {
            struct in_addr a;
            if (!ipv4_addr || inet_pton(AF_INET, ipv4_addr, &a) != 1) {
                printf("Error: --mac auto needs --ipv4\r\n");
                return false;
            }
            const uint8_t* o = (const uint8_t*)&a.s_addr;
            const uint8_t m[6] = {0x02, 0x4c, 0x4b, 0x00, o[2], o[3]};  // "LK" + last two octets
            memcpy(mac, m, 6);
        } else if (!parse_mac(lk_mac, mac)) {
            printf("Error: --mac must be aa:bb:cc:dd:ee:ff, radio or auto\r\n");
            return false;
        }
        memset(&ifr, 0, sizeof ifr);
        strncpy(ifr.ifr_name, ifname, IFNAMSIZ - 1);
        ifr.ifr_hwaddr.sa_family = ARPHRD_ETHER;
        memcpy(ifr.ifr_hwaddr.sa_data, mac, 6);
        if (ioctl(inet, SIOCSIFHWADDR, &ifr) < 0) {
            perror("Could not set the interface MAC address");
            return false;
        }
        printf("Interface MAC %02x:%02x:%02x:%02x:%02x:%02x\r\n", mac[0], mac[1], mac[2], mac[3],
               mac[4], mac[5]);
    }
    // SAND and other routing protocols use link-local multicast.
    memset(&ifr, 0, sizeof ifr);
    strncpy(ifr.ifr_name, ifname, IFNAMSIZ - 1);
    if (ioctl(inet, SIOCGIFFLAGS, &ifr) == 0) {
        ifr.ifr_flags |= IFF_MULTICAST;
        ioctl(inet, SIOCSIFFLAGS, &ifr);
    }
    return true;
}

bool lk_tap_after_up(int inet, const char* ifname) {
    // One-way links cannot run ARP: install the neighbours by hand.
    for (int i = 0; i < n_neigh; i++) {
        struct arpreq req;
        memset(&req, 0, sizeof req);
        struct sockaddr_in* pa = (struct sockaddr_in*)&req.arp_pa;
        pa->sin_family = AF_INET;
        pa->sin_addr = neigh[i].ip;
        req.arp_ha.sa_family = ARPHRD_ETHER;
        memcpy(req.arp_ha.sa_data, neigh[i].mac, 6);
        req.arp_flags = ATF_PERM | ATF_COM;
        strncpy(req.arp_dev, ifname, sizeof req.arp_dev - 1);
        char ip[INET_ADDRSTRLEN];
        inet_ntop(AF_INET, &neigh[i].ip, ip, sizeof ip);
        if (ioctl(inet, SIOCSARP, &req) < 0) {
            printf("Error: could not add neighbour %s: %s\r\n", ip, strerror(errno));
            return false;
        }
        printf("Neighbour %s -> %02x:%02x:%02x:%02x:%02x:%02x (permanent)\r\n", ip,
               neigh[i].mac[0], neigh[i].mac[1], neigh[i].mac[2], neigh[i].mac[3],
               neigh[i].mac[4], neigh[i].mac[5]);
    }
    return true;
}

// ---------------------------------------------------------------------------
// Control socket
// ---------------------------------------------------------------------------
const char* lk_ctl_path = NULL;

#define MAX_CLIENTS (LK_CTL_MAX_FDS - 1)
#define CTL_FRAME_MAX 64
#define HOST_STATUS 0xF0
#define WAIT_MS 6000  // a radio at SF12 can be busy ~4 s (a control frame, then a fragment)

typedef struct {
    int fd;
    bool in_frame, esc;
    uint8_t buf[CTL_FRAME_MAX + 1];
    int len;
    int wait_sub;
    uint64_t wait_until;
} client_t;

static int listen_fd = -1;
static char sock_path[sizeof(((struct sockaddr_un*)0)->sun_path)];
static client_t clients[MAX_CLIENTS];
static char ifname_saved[IFNAMSIZ];

static uint64_t mono_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void client_close(client_t* c) {
    if (c->fd >= 0) close(c->fd);
    c->fd = -1;
}

// Writes a KISS SetHardware frame to a client; drops a client that cannot keep up.
static void client_send(client_t* c, const uint8_t* body, size_t len) {
    uint8_t f[2 * 1024 + 4];
    size_t n = 0;
    f[n++] = FEND;
    f[n++] = CMD_SETHARDWARE;
    for (size_t i = 0; i < len && n < sizeof f - 3; i++) {
        if (body[i] == FEND) { f[n++] = FESC; f[n++] = TFEND; }
        else if (body[i] == FESC) { f[n++] = FESC; f[n++] = TFESC; }
        else f[n++] = body[i];
    }
    f[n++] = FEND;
    if (write(c->fd, f, n) != (ssize_t)n) client_close(c);
}

static void client_frame(client_t* c) {
    if (c->len < 2 || (c->buf[0] & 0x0F) != CMD_SETHARDWARE) return;
    const uint8_t* body = c->buf + 1;
    const int len = c->len - 1;
    const uint8_t sub = body[0];
    if (sub == HOST_STATUS) {
        uint8_t out[1024];
        out[0] = HOST_STATUS;
        size_t n = (size_t)snprintf((char*)out + 1, sizeof out - 1, "interface=%s\n", ifname_saved);
        n += lk_status_text((char*)out + 1 + n, sizeof out - 1 - n);
        client_send(c, out, 1 + n);
        return;
    }
    if (sub == 0x81 || sub == 0x83) {
        const uint8_t refused[] = {sub, 0xFF, 0xF6};  // -10
        client_send(c, refused, sizeof refused);
        return;
    }
    c->wait_sub = sub;
    c->wait_until = mono_ms() + WAIT_MS;
    lk_send_sethw(body, len);
}

static void client_read(client_t* c) {
    uint8_t in[256];
    const ssize_t n = read(c->fd, in, sizeof in);
    if (n <= 0) {
        if (n < 0 && (errno == EAGAIN || errno == EINTR)) return;
        client_close(c);
        return;
    }
    for (ssize_t i = 0; i < n; i++) {
        const uint8_t b = in[i];
        if (b == FEND) {
            if (c->in_frame && c->len > 0) client_frame(c);
            if (c->fd < 0) return;
            c->in_frame = true;
            c->esc = false;
            c->len = 0;
        } else if (c->in_frame) {
            uint8_t v = b;
            if (c->esc) {
                v = b == TFEND ? FEND : b == TFESC ? FESC : b;
                c->esc = false;
            } else if (b == FESC) {
                c->esc = true;
                continue;
            }
            if (c->len < CTL_FRAME_MAX + 1) c->buf[c->len++] = v;
        }
    }
}

void lk_ctl_radio_frame(const uint8_t* p, int len) {
    if (listen_fd < 0) return;  // no socket (yet): the client table is unused
    const uint64_t now = mono_ms();
    for (int i = 0; i < MAX_CLIENTS; i++) {
        client_t* c = &clients[i];
        if (c->fd < 0 || c->wait_sub < 0) continue;
        if (now > c->wait_until) {
            c->wait_sub = -1;  // the client has given up by now
        } else if (c->wait_sub == p[0]) {
            c->wait_sub = -1;
            client_send(c, p, (size_t)len);
        }
    }
}

bool lk_ctl_open(const char* ifname) {
    for (int i = 0; i < MAX_CLIENTS; i++) clients[i].fd = -1;
    strncpy(ifname_saved, ifname, sizeof ifname_saved - 1);
    if (lk_ctl_path && strcmp(lk_ctl_path, "none") == 0) return true;
    if (lk_ctl_path) {
        snprintf(sock_path, sizeof sock_path, "%s", lk_ctl_path);
    } else {
        snprintf(sock_path, sizeof sock_path, "/run/tncattach-%s.sock", ifname);
    }
    listen_fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (listen_fd < 0) {
        perror("Could not create the control socket");
        return false;
    }
    struct sockaddr_un a;
    memset(&a, 0, sizeof a);
    a.sun_family = AF_UNIX;
    snprintf(a.sun_path, sizeof a.sun_path, "%s", sock_path);
    unlink(sock_path);
    if (bind(listen_fd, (struct sockaddr*)&a, sizeof a) < 0 || listen(listen_fd, 4) < 0) {
        printf("Error: could not open the control socket %s: %s\r\n", sock_path, strerror(errno));
        close(listen_fd);
        listen_fd = -1;
        return false;
    }
    chmod(sock_path, 0660);
    fcntl(listen_fd, F_SETFL, O_NONBLOCK);
    printf("Control socket %s\r\n", sock_path);
    return true;
}

void lk_ctl_close(void) {
    for (int i = 0; i < MAX_CLIENTS; i++) client_close(&clients[i]);
    if (listen_fd >= 0) {
        close(listen_fd);
        listen_fd = -1;
        unlink(sock_path);
    }
}

int lk_ctl_fill(struct pollfd* fds, int max) {
    int n = 0;
    if (listen_fd < 0 || max < 1) return 0;
    fds[n].fd = listen_fd;
    fds[n].events = POLLIN;
    fds[n].revents = 0;
    n++;
    for (int i = 0; i < MAX_CLIENTS && n < max; i++) {
        fds[n].fd = clients[i].fd;  // -1 entries are ignored by poll()
        fds[n].events = POLLIN;
        fds[n].revents = 0;
        n++;
    }
    return n;
}

void lk_ctl_service(struct pollfd* fds, int n) {
    if (n < 1 || listen_fd < 0) return;
    if (fds[0].revents & POLLIN) {
        const int fd = accept(listen_fd, NULL, NULL);
        if (fd >= 0) {
            int slot = -1;
            for (int i = 0; i < MAX_CLIENTS; i++)
                if (clients[i].fd < 0) { slot = i; break; }
            if (slot < 0) {
                close(fd);  // too many clients
            } else {
                fcntl(fd, F_SETFL, O_NONBLOCK);
                memset(&clients[slot], 0, sizeof clients[slot]);
                clients[slot].fd = fd;
                clients[slot].wait_sub = -1;
            }
        }
    }
    for (int i = 1; i < n && i - 1 < MAX_CLIENTS; i++) {
        client_t* c = &clients[i - 1];
        if (c->fd < 0 || fds[i].fd != c->fd) continue;
        if (fds[i].revents & (POLLHUP | POLLERR)) {
            client_close(c);
        } else if (fds[i].revents & POLLIN) {
            client_read(c);
        }
    }
}
