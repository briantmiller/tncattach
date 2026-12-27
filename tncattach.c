#include <stdlib.h>
#include <stdbool.h>
#include <signal.h>
#include <poll.h>
#include <argp.h>
#include <syslog.h>
#include <sys/stat.h>
#include <time.h>
#include "Constants.h"
#include "Serial.h"
#include "KISS.h"
#include "TCP.h"
#include "TAP.h"
#include "LoRaKISS.h"

#define BAUDRATE_DEFAULT 0
#define SERIAL_BUFFER_SIZE 512

#define IF_FD_INDEX 0
#define TNC_FD_INDEX 1
#define N_FDS 2

struct pollfd fds[N_FDS + LK_CTL_MAX_FDS];  // + control socket (LoRaKISS)

int attached_tnc;
int attached_if = -1;  // -1 until the interface exists (LoRaKISS opens the radio first)

char if_name[IFNAMSIZ];

uint8_t serial_buffer[MTU_MAX];
uint8_t if_buffer[MTU_MAX];

bool verbose = false;
bool noipv6 = false;
bool noup = false;
bool daemonize = false;
bool set_ipv4 = false;
bool set_ipv6 = false;
bool set_linklocal = false;
bool set_netmask = false;
bool kiss_over_tcp = false;
char* ipv4_addr;
char* netmask;

char* ipv6_addr;
long ipv6_prefixLen;

char* tcp_host;
int tcp_port;

int mtu;
int device_type = IF_TUN;

char* id;
int id_interval = -1;
time_t last_id = 0;
bool tx_since_last_id = false;

void cleanup(void) {
    lk_ctl_close();
    if (kiss_over_tcp) {
        close_tcp(attached_tnc);
    } else {
        close_port(attached_tnc);
    }
    close_tap(attached_if);
}

bool is_ipv6(uint8_t* frame) {
    if (device_type == IF_TAP) {
        if (frame[12] == 0x86 && frame[13] == 0xdd) {
            return true;
        } else {
            return false;
        }
    } else if (device_type == IF_TUN) {
        if (frame[2] == 0x86 && frame[3] == 0xdd) {
            return true;
        } else {
            return false;
        }
    } else {
        printf("Error: Unsupported interface type\r\n");
        cleanup();
        exit(1);
    }
}

time_t time_now(void) {
    time_t now = time(NULL);
    if (now == -1) {
        if (daemonize) {
            syslog(LOG_ERR, "Could not get system time, exiting now");
        } else {
            printf("Error: Could not get system time, exiting now\r\n");
        }
        cleanup();
        exit(1);
    } else {
        return now;
    }
}

void transmit_id(void) {
    time_t now = time(NULL);
    int id_len = strlen(id);
    if (verbose) {
        if (!daemonize) {
            printf("Transmitting %d bytes of identification data on %s: %s\r\n", id_len, if_name, id);
        }
    }

    uint8_t* id_frame = malloc(strlen(id));
    memcpy(id_frame, id, id_len);
    kiss_write_frame(attached_tnc, id_frame, id_len);
    last_id = now;
    tx_since_last_id = false;

}

bool should_id(void) {
    if (id_interval != -1) {
        time_t now = time_now();
        return now > last_id + id_interval;
    } else {
        return false;
    }
}

void signal_handler(int signal) {
    if (daemonize) syslog(LOG_NOTICE, "tncattach daemon exiting");

    // Transmit final ID if necessary
    if (id_interval != -1 && tx_since_last_id) transmit_id();

    cleanup();
    exit(0);
}

void read_loop(void) {
    bool should_continue = true;
    int min_frame_size;
    if (device_type == IF_TAP) {
        min_frame_size = ETHERNET_MIN_FRAME_SIZE;
    } else if (device_type == IF_TUN) {
        min_frame_size = TUN_MIN_FRAME_SIZE;
    } else {
        if (daemonize) {
            syslog(LOG_ERR, "Unsupported interface type");
        } else {
            printf("Error: Unsupported interface type\r\n");
        }

        cleanup();
        exit(1);
    }

    int poll_timeout = lk_enabled ? lk_poll_timeout() : 1000;
    while (should_continue) {
        const int n_ctl = lk_enabled ? lk_ctl_fill(fds + N_FDS, LK_CTL_MAX_FDS) : 0;
        int poll_result = poll(fds, N_FDS + n_ctl, poll_timeout);
        if (n_ctl && poll_result > 0) lk_ctl_service(fds + N_FDS, n_ctl);
        if (lk_enabled && poll_result != -1) lk_pump();  // pace and run the watchdog
        if (poll_result != -1) {
            if (poll_result == 0) {
                // No resources are ready for reading,
                // run scheduled tasks instead.
                if (id_interval != -1 && tx_since_last_id) {
                    time_t now = time_now();
                    if (now > last_id + id_interval) transmit_id();
                }
            } else {
                for (int fdi = 0; fdi < N_FDS; fdi++) {
                    if (fds[fdi].revents != 0) {
                        // Check for hangup event
                        if (fds[fdi].revents & POLLHUP) {
                            if (fdi == IF_FD_INDEX) {
                                if (daemonize) {
                                    syslog(LOG_ERR, "Received hangup from interface");
                                } else {
                                    printf("Received hangup from interface\r\n");
                                }
                                cleanup();
                                exit(1);
                            }
                            if (fdi == TNC_FD_INDEX) {
                                if (daemonize) {
                                    syslog(LOG_ERR, "Received hangup from TNC");
                                } else {
                                    printf("Received hangup from TNC\r\n");
                                }
                                cleanup();
                                exit(1);
                            }
                        }

                        // Check for error event
                        if (fds[fdi].revents & POLLERR) {
                            if (fdi == IF_FD_INDEX) {
                                if (daemonize) {
                                    syslog(LOG_ERR, "Received error event from interface");
                                } else {
                                    perror("Received error event from interface\r\n");
                                }
                                cleanup();
                                exit(1);
                            }
                            if (fdi == TNC_FD_INDEX) {
                                if (daemonize) {
                                    syslog(LOG_ERR, "Received error event from TNC");
                                } else {
                                    perror("Received error event from TNC\r\n");
                                }
                                cleanup();
                                exit(1);
                            }
                        }

                        // If data is ready, read it
                        if (fds[fdi].revents & POLLIN) {
                            if (fdi == IF_FD_INDEX) {
                                int if_len = read(attached_if, if_buffer, sizeof(if_buffer));
                                if (if_len > 0) {
                                    if (if_len >= min_frame_size) {
                                        if (lk_enabled && (!noipv6 || !is_ipv6(if_buffer))) {
                                            // Queued in tncattach; lk_pump() writes it when the radio has room.
                                            lk_enqueue(if_buffer, if_len);
                                            lk_pump();
                                            tx_since_last_id = true;
                                            if (should_id()) transmit_id();
                                        } else if (!noipv6 || (noipv6 && !is_ipv6(if_buffer))) {

                                            int tnc_written = kiss_write_frame(attached_tnc, if_buffer, if_len);
                                            if (verbose && !daemonize) printf("Got %d bytes from interface, wrote %d bytes (KISS-framed and escaped) to TNC\r\n", if_len, tnc_written);
                                            tx_since_last_id = true;

                                            if (should_id()) transmit_id();
                                        }
                                    }
                                } else {
                                    if (daemonize) {
                                        syslog(LOG_ERR, "Could not read from network interface, exiting now");
                                    } else {
                                        printf("Error: Could not read from network interface, exiting now\r\n");
                                    }
                                    cleanup();
                                    exit(1);
                                }
                            }

                            if (fdi == TNC_FD_INDEX) {
                                int tnc_len = read(attached_tnc, serial_buffer, sizeof(serial_buffer));
                                if (tnc_len > 0) {
                                    for (int i = 0; i < tnc_len; i++) {
                                        kiss_serial_read(serial_buffer[i]);
                                    }
                                    if (lk_enabled) lk_pump();  // a flow report may have opened the window
                                } else {
                                    if (daemonize) {
                                        syslog(LOG_ERR, "Could not read from TNC, exiting now");
                                    } else {
                                        printf("Error: Could not read from TNC, exiting now\r\n");
                                    }

                                    cleanup();
                                    exit(1);
                                }
                            }
                        }
                    }
                }
            }
        } else {
            should_continue = false;
        }
    }
    cleanup();
    exit(1);
}

const char *argp_program_version = "tncattach 0.1.9";
const char *argp_program_bug_address = "<mark@unsigned.io>";
static char doc[] = "\r\nAttach TNC devices as system network interfaces\vTo attach the TNC connected to /dev/ttyUSB0 as an ethernet device with an MTU of 512 bytes and assign an IPv4 address, while filtering IPv6 traffic, use:\r\n\r\n\ttncattach /dev/ttyUSB0 115200 -m 512 -e --noipv6 --ipv4 10.0.0.1/24\r\n\r\nStation identification can be performed automatically to comply with Part 97 rules. See the README for a complete description. Use the --id and --interval options, which should commonly be set to your callsign, and 600 seconds.";
static char args_doc[] = "port baudrate";
static struct argp_option options[] = {
    { "mtu", 'm', "MTU", 0, "Specify interface MTU", 1},
    { "ethernet", 'e', 0, 0, "Create a full ethernet device", 2},
    { "ipv4", 'i', "IP_ADDRESS", 0, "Configure an IPv4 address on interface", 3},
    { "ipv6", '6', "IP6_ADDRESS", 0, "Configure an IPv6 address on interface", 4},
    { "ll", 'l', 0, 0, "Add a link-local Ipv6 address", 5},
    { "noipv6", 'n', 0, 0, "Filter IPv6 traffic from reaching TNC", 6},
    { "noup", 1, 0, 0, "Only create interface, don't bring it up", 7},
    { "kisstcp", 'T', 0, 0, "Use KISS over TCP instead of serial port", 8},
    { "tcphost", 'H', "TCP_HOST", 0, "Host to connect to when using KISS over TCP", 9},
    { "tcpport", 'P', "TCP_PORT", 0, "TCP port when using KISS over TCP", 10},
    { "interval", 't', "SECONDS", 0, "Maximum interval between station identifications", 11},
    { "id", 's', "CALLSIGN", 0, "Station identification data", 12},
    { "daemon", 'd', 0, 0, "Run tncattach as a daemon", 13},
    { "verbose", 'v', 0, 0, "Enable verbose output", 14},
    { "lorakiss", 'L', 0, 0, "LoRaKISS radio: queue in tncattach and pace writes with the radio's flow reports", 15},
    { "window", 'w', "PACKETS", 0, "With --lorakiss: packets allowed in the radio at once (1-4, default 2)", 16},
    { "codel-target", 2, "MS", 0, "With --lorakiss: CoDel queue-delay target, 0 = from the radio's airtime (default)", 17},
    { "queue-bytes", 3, "BYTES", 0, "With --lorakiss: tncattach queue limit (default 65536)", 18},
    { "adapt-sf", 4, 0, 0, "With --lorakiss: choose the spreading factor automatically (both radios need it)", 19},
    { "sf-margin", 5, "DB", 0, "With --adapt-sf: SNR margin above an SF's decoding limit (default 8)", 20},
    { "adapt-period", 6, "SECONDS", 0, "With --adapt-sf: time between SF12 discovery windows (default 30)", 21},
    { "sf-min", 7, "SF", 0, "With --adapt-sf: fastest spreading factor to use, 5-12 (default 5)", 22},
    { "power", 8, "DBM", 0, "With --lorakiss: set the radio's transmit power", 23},
    { "freq", 9, "MHZ", 0, "With --lorakiss: set the radio's frequency", 24},
    { "bw", 10, "KHZ", 0, "With --lorakiss: set the radio's bandwidth (125, 250, 500)", 25},
    { "cr", 11, "5-8", 0, "With --lorakiss: set the coding rate (5 = 4/5 ... 8 = 4/8)", 26},
    { "sync", 12, "WORD", 0, "With --lorakiss: set the LoRa sync word (e.g. 0x12)", 27},
    { "preamble", 13, "SYMBOLS", 0, "With --lorakiss: set the preamble length", 28},
    { "sf", 14, "SF", 0, "With --lorakiss: set the radio's spreading factor (with --adapt-sf: the SF it starts on after a reboot)", 29},
    { "node-id", 15, "ID", 0, "With --lorakiss: set the radio's node id (0 = from its MAC)", 30},
    { "net-id", 16, "ID", 0, "With --lorakiss: set the network id for adaptive SF", 31},
    { "save-settings", 17, 0, 0, "With --lorakiss: save the radio settings to its flash", 32},
    { "mac", 18, "MAC", 0, "Interface MAC: aa:bb:cc:dd:ee:ff; radio (from the radio's factory chip id, so it moves with the radio; needs --lorakiss); auto (02:4c:4b:00 + last two octets of --ipv4)", 33},
    { "neigh", 19, "IP=MAC", 0, "Static neighbour (repeatable, up to 16): one-way links cannot run ARP", 34},
    { "sf-hysteresis", 22, "DB", 0, "With --adapt-sf: extra SNR needed to move to a faster SF (default 2)", 38},
    { "sf-hold", 23, "PERIODS", 0, "With --adapt-sf: periods without a faster SF after a failure (default 4)", 39},
    { "adapt-log", 24, "FILE", 0, "With --adapt-sf: append one line per adaptive-SF status report and decision", 40},
    { "adapt-period-max", 21, "SECONDS", 0, "With --adapt-sf: let a stable network stretch the discovery period up to this (default off)", 37},
    { "ctl", 20, "PATH", 0, "With --lorakiss: control socket (default /run/tncattach-IFACE.sock; none = off)", 35},
    { 0 }
};

#define N_ARGS 2
struct arguments {
    char *args[N_ARGS];
    char *ipv4;
    char *ipv6;
    char *id;
    bool valid_id;
    int id_interval;
    int baudrate;
    int tcpport;
    int mtu;
    bool tap;
    bool daemon;
    bool verbose;
    bool set_ipv4;
    bool set_netmask;
    bool set_ipv6;
    bool link_local_v6;
    bool set_netmask_v6;
    bool noipv6;
    bool noup;
    bool kiss_over_tcp;
    bool set_tcp_host;
    bool set_tcp_port;
    bool lorakiss;
    int lk_window;
    int lk_codel_target;
    int lk_queue_bytes;
    bool adapt;
    bool radio_setting;  // any of the radio settings below was given
    int adapt_period;
    float sf_margin;
    int sf_min;
};

static error_t parse_opt(int key, char *arg, struct argp_state *state) {
    struct arguments *arguments = state->input;

    switch (key) {
        case 'v':
            arguments->verbose = true;
            break;

        case 'e':
            arguments->tap = true;
            break;

        case 'm':
            arguments->mtu = atoi(arg);
            if (arguments->mtu < MTU_MIN || arguments->mtu > MTU_MAX) {
                printf("Error: Invalid MTU specified\r\n\r\n");
                argp_usage(state);
            }

            if((arguments->set_ipv6 || arguments->link_local_v6) && arguments->mtu < 1280)
            {
                printf("IPv6 and/or link-local IPv6 was requested, but the MTU provided is lower than 1280\n");
                exit(EXIT_FAILURE);
            }

            break;

        case 't':
            arguments->id_interval = atoi(arg);
            if (arguments->id_interval < 0) {
                printf("Error: Invalid identification interval specified\r\n\r\n");
                argp_usage(state);
            }
            break;

        case 's':
            arguments->id = arg;
            if (strlen(arg) < 1 || strlen(arg) > arguments->mtu) {
                printf("Error: Invalid identification string specified\r\n\r\n");
                argp_usage(state);
            } else {
                arguments->valid_id = true;
            }
            break;

        case 'i':
            arguments->ipv4 = arg;
            arguments->set_ipv4 = true;

            if (strchr(arg, '/')) {
                char* net = strchr(arg, '/');
                int pos = net-arg;
                ipv4_addr = (char*)malloc(pos+1);
                int mask = atoi(net+1);
                strncpy(ipv4_addr, arg, pos);
                ipv4_addr[pos] = 0;  // strncpy does not terminate it (upstream bug)
                switch (mask) {
                    case 0:
                        netmask = "0.0.0.0";
                        break;
                    case 1:
                        netmask = "128.0.0.0";
                        break;
                    case 2:
                        netmask = "192.0.0.0";
                        break;
                    case 3:
                        netmask = "224.0.0.0";
                        break;
                    case 4:
                        netmask = "240.0.0.0";
                        break;
                    case 5:
                        netmask = "248.0.0.0";
                        break;
                    case 6:
                        netmask = "252.0.0.0";
                        break;
                    case 7:
                        netmask = "254.0.0.0";
                        break;
                    case 8:
                        netmask = "255.0.0.0";
                        break;
                    case 9:
                        netmask = "255.128.0.0";
                        break;
                    case 10:
                        netmask = "255.192.0.0";
                        break;
                    case 11:
                        netmask = "255.224.0.0";
                        break;
                    case 12:
                        netmask = "255.240.0.0";
                        break;
                    case 13:
                        netmask = "255.248.0.0";
                        break;
                    case 14:
                        netmask = "255.252.0.0";
                        break;
                    case 15:
                        netmask = "255.254.0.0";
                        break;
                    case 16:
                        netmask = "255.255.0.0";
                        break;
                    case 17:
                        netmask = "255.255.128.0";
                        break;
                    case 18:
                        netmask = "255.255.192.0";
                        break;
                    case 19:
                        netmask = "255.255.224.0";
                        break;
                    case 20:
                        netmask = "255.255.240.0";
                        break;
                    case 21:
                        netmask = "255.255.248.0";
                        break;
                    case 22:
                        netmask = "255.255.252.0";
                        break;
                    case 23:
                        netmask = "255.255.254.0";
                        break;
                    case 24:
                        netmask = "255.255.255.0";
                        break;
                    case 25:
                        netmask = "255.255.255.128";
                        break;
                    case 26:
                        netmask = "255.255.255.192";
                        break;
                    case 27:
                        netmask = "255.255.255.224";
                        break;
                    case 28:
                        netmask = "255.255.255.240";
                        break;
                    case 29:
                        netmask = "255.255.255.248";
                        break;
                    case 30:
                        netmask = "255.255.255.252";
                        break;
                    case 31:
                        netmask = "255.255.255.254";
                        break;
                    case 32:
                        netmask = "255.255.255.255";
                        break;

                    default:
                        printf("Error: Invalid subnet mask specified\r\n");
                        cleanup();
                        exit(1);
                }

                arguments->set_netmask = true;
            } else {
                arguments->set_netmask = false;
                ipv4_addr = (char*)malloc(strlen(arg)+1);
                strcpy(ipv4_addr, arg);
            }

            break;
        case '6':
            if(arguments->noipv6)
            {
                perror("Sorry, but you had noipv6 set yet want to use ipv6?\n");
                exit(EXIT_FAILURE);
            }

            char* ipPart_s = strtok(arg, "/");
            char* prefixPart_s = strtok(NULL, "/");
            printf("ipPart_s: %s\n", ipPart_s);

            if(!prefixPart_s)
            {
                printf("No prefix length was provided\n");
                exit(1);
            }
            printf("prefixPart_s: %s\n", prefixPart_s);

            long prefixLen_l = strtol(prefixPart_s, NULL, 10); // TODO: Add handling here for errors (using errno)

            if(prefixLen_l == 0) {
                printf("Prefix length '%s' is not numeric\n", prefixPart_s);
                exit(EXIT_FAILURE);
            }
            else if(!(prefixLen_l >= 0 && prefixLen_l <= 128))
            {
                printf("Prefix length '%s' is not within valid range of 0-128\n", prefixPart_s);
                exit(EXIT_FAILURE);
            }

            arguments->ipv6 = ipPart_s;
            
            arguments->set_ipv6 = true;

            // Copy across global IPv6 address
            ipv6_addr = malloc(strlen(arguments->ipv6)+1);
            strcpy(ipv6_addr, arguments->ipv6);

            // Set global IPv6 prefix length
            ipv6_prefixLen = prefixLen_l;

            printf("MTU was %d, setting to minimum of %d as is required for IPv6\n", arguments->mtu, 1280);
            arguments->mtu = 1280;
            break;

        case 'l':
            if(arguments->noipv6)
            {
                perror("Sorry, but you had noipv6 set yet want to use ipv6 link-local?\n");
                exit(EXIT_FAILURE);
            }
            arguments->link_local_v6 = true;

            printf("MTU was %d, setting to minimum of %d as is required for IPv6\n", arguments->mtu, 1280);
            arguments->mtu = 1280;
            break;

        case 'n':
            arguments->noipv6 = true;
            if(arguments->set_ipv6)
            {
                printf("Requested no IPv6 yet you have set the IPv6 to '%s'\n", arguments->ipv6);
                exit(1);
            }
            break;

        case 'd':
            arguments->daemon = true;
            arguments->verbose = false;
            break;

        case 'T':
            arguments->kiss_over_tcp = true;
            break;

        case 'H':
            arguments->set_tcp_host = true;
            tcp_host = (char*)malloc(strlen(arg)+1);
            strcpy(tcp_host, arg);
            break;

        case 'P':
            arguments->set_tcp_port = true;
            tcp_port = atoi(arg);
            break;

        case 1:
            arguments->noup = true;
            break;

        case 'L':
            arguments->lorakiss = true;
            break;

        case 'w':
            arguments->lk_window = atoi(arg);
            if (arguments->lk_window < 1 || arguments->lk_window > 4) {
                printf("Error: --window must be 1 to 4 (the radio queues 4 packets)\r\n");
                exit(1);
            }
            break;

        case 2:
            arguments->lk_codel_target = atoi(arg);
            if (arguments->lk_codel_target < 0) {
                printf("Error: --codel-target must be 0 (automatic) or more milliseconds\r\n");
                exit(1);
            }
            break;

        case 4:
            arguments->adapt = true;
            break;

        case 5:
            arguments->sf_margin = atof(arg);
            if (arguments->sf_margin < 0 || arguments->sf_margin > 30) {
                printf("Error: --sf-margin must be 0 to 30 dB\r\n");
                exit(1);
            }
            break;

        case 6:
            arguments->adapt_period = atoi(arg);
            if (arguments->adapt_period < 10 || arguments->adapt_period > 255) {
                printf("Error: --adapt-period must be 10 to 255 seconds\r\n");
                exit(1);
            }
            break;

        case 8:  arguments->radio_setting = true; lk_set_power = atoi(arg); break;
        case 9:  arguments->radio_setting = true; lk_set_freq_mhz = atof(arg); break;
        case 10: arguments->radio_setting = true; lk_set_bw_khz = atoi(arg); break;
        case 11: arguments->radio_setting = true; lk_set_cr = atoi(arg); break;
        case 12: arguments->radio_setting = true; lk_set_sync = (int)strtol(arg, NULL, 0); break;
        case 13: arguments->radio_setting = true; lk_set_preamble = atoi(arg); break;
        case 14: arguments->radio_setting = true; lk_set_sf = atoi(arg); break;
        case 15: arguments->radio_setting = true; lk_set_node_id = strtol(arg, NULL, 0); break;
        case 16: arguments->radio_setting = true; lk_set_net_id = strtol(arg, NULL, 0); break;
        case 17: arguments->radio_setting = true; lk_set_save = true; break;
        case 18: lk_mac = arg; break;  // aa:bb:..., auto or radio
        case 19:
            if (!lk_add_neigh(arg)) {
                printf("Error: --neigh must be IPV4=aa:bb:cc:dd:ee:ff (up to 16)\r\n");
                exit(1);
            }
            break;
        case 20: lk_ctl_path = arg; break;
        case 22:
            lk_sf_hysteresis = atof(arg);
            if (lk_sf_hysteresis < 0 || lk_sf_hysteresis > 20) {
                printf("Error: --sf-hysteresis must be 0 to 20 dB\r\n");
                exit(1);
            }
            break;
        case 23:
            lk_sf_hold = atoi(arg);
            if (lk_sf_hold < 0 || lk_sf_hold > 100) {
                printf("Error: --sf-hold must be 0 to 100 periods\r\n");
                exit(1);
            }
            break;
        case 24: lk_adapt_log = arg; break;
        case 21:
            lk_adapt_period_max = atoi(arg);
            if (lk_adapt_period_max < 10 || lk_adapt_period_max > 255) {
                printf("Error: --adapt-period-max must be 10 to 255 seconds\r\n");
                exit(1);
            }
            break;

        case 7:
            arguments->sf_min = atoi(arg);
            if (arguments->sf_min < 5 || arguments->sf_min > 12) {
                printf("Error: --sf-min must be 5 to 12\r\n");
                exit(1);
            }
            break;

        case 3:
            arguments->lk_queue_bytes = atoi(arg);
            if (arguments->lk_queue_bytes < 2 * MTU_MAX) {
                printf("Error: --queue-bytes must be at least %d\r\n", 2 * MTU_MAX);
                exit(1);
            }
            break;

        case ARGP_KEY_ARG:
            // Check if there's now too many text arguments
            if (state->arg_num >= N_ARGS) argp_usage(state);

            // If not add to args
            arguments->args[state->arg_num] = arg;
            break;

        case ARGP_KEY_END:
            // Check if there's too few text arguments
            if (!arguments->kiss_over_tcp && state->arg_num < N_ARGS) argp_usage(state);

            // Check if text arguments were given when
            // KISS over TCP was specified
            if (arguments->kiss_over_tcp && state->arg_num != 0) argp_usage(state);

            break;

        default:
            return ARGP_ERR_UNKNOWN;
    }

    return 0;
}

static void become_daemon() {
    pid_t pid;
    pid = fork();

    if (pid < 0) {
        perror("Fork failed");
        exit(EXIT_FAILURE);
    }

    if (pid > 0) {
        exit(0);
    }

    if (setsid() < 0) exit(1);

    signal(SIGCHLD, signal_handler);
    signal(SIGHUP, signal_handler);

    pid = fork();
    if (pid < 0) exit(1);
    if (pid > 0) exit(0);

    umask(0);
    chdir("/");

    openlog("tncattach", LOG_PID, LOG_DAEMON);
}

static struct argp argp = {options, parse_opt, args_doc, doc};
int main(int argc, char **argv) {
    struct arguments arguments;
    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);  // remove the control socket on kill or systemd stop

    arguments.baudrate = BAUDRATE_DEFAULT;
    arguments.mtu = MTU_DEFAULT;
    arguments.tap = false;
    arguments.verbose = false;
    arguments.set_ipv4 = false;
    arguments.set_netmask = false;
    arguments.set_ipv6 = false;
    arguments.link_local_v6 = false;
    arguments.set_netmask_v6 = false;
    arguments.noipv6 = false;
    arguments.daemon = false;
    arguments.noup = false;
    arguments.id_interval = -1;
    arguments.valid_id = false;
    arguments.kiss_over_tcp = false;
    arguments.lorakiss = false;
    arguments.lk_window = lk_window;
    arguments.lk_codel_target = lk_codel_target_ms;
    arguments.lk_queue_bytes = lk_queue_bytes;
    arguments.adapt = false;
    arguments.radio_setting = false;
    arguments.adapt_period = lk_adapt_period;
    arguments.sf_margin = lk_sf_margin;
    arguments.sf_min = lk_sf_min;

    argp_parse(&argp, argc, argv, 0, 0, &arguments);

    if (arguments.kiss_over_tcp) kiss_over_tcp = true;

    if (!kiss_over_tcp) {
        arguments.baudrate = atoi(arguments.args[1]);
    } else {
        if (!(arguments.set_tcp_host && arguments.set_tcp_port)) {
            if (!arguments.set_tcp_host) printf("Error: KISS over TCP was requested, but no host was specified\r\n");
            if (!arguments.set_tcp_port) printf("Error: KISS over TCP was requested, but no port was specified\r\n");
            exit(1);
        }
    }
    
    if (arguments.daemon) daemonize = true;
    if (arguments.verbose) verbose = true;
    if (arguments.tap) device_type = IF_TAP;
    if (arguments.noipv6) noipv6 = true;
    if (arguments.set_ipv4) set_ipv4 = true;
    if (arguments.set_netmask) set_netmask = true;
    if (arguments.set_ipv6) set_ipv6 = true;
    if (arguments.noup) noup = true;
    mtu = arguments.mtu;
    lk_enabled = arguments.lorakiss;
    lk_window = arguments.lk_window;
    lk_codel_target_ms = arguments.lk_codel_target;
    lk_queue_bytes = arguments.lk_queue_bytes;
    lk_adapt = arguments.adapt;
    lk_adapt_period = arguments.adapt_period;
    lk_sf_margin = arguments.sf_margin;
    lk_sf_min = arguments.sf_min;
    if (lk_adapt && !lk_enabled) {
        printf("Error: --adapt-sf needs --lorakiss\r\n");
        exit(1);
    }
    if ((arguments.radio_setting || lk_ctl_path) && !lk_enabled) {
        printf("Error: radio settings and --ctl need --lorakiss\r\n");
        exit(1);
    }

    if (arguments.id_interval >= 0) {
        if (!arguments.valid_id) {
            printf("Error: Periodic identification requested, but no valid indentification data specified\r\n");
            cleanup();
            exit(1);
        } else {
            id_interval = arguments.id_interval;
            id = malloc(strlen(arguments.id) + 1);  // room for the terminator (upstream bug)
            strcpy(id, arguments.id);
        }
    } else if (arguments.valid_id && arguments.id_interval == -1) {
        printf("Error: Periodic identification requested, but no indentification interval specified\r\n");
        cleanup();
        exit(1);
    }

    // With --lorakiss the radio is opened first, so its settings and chip id
    // (for --mac radio) are known before the interface is created.
    if (!lk_enabled) attached_if = open_tap();

    if (!arguments.kiss_over_tcp) {
        attached_tnc = open_port(arguments.args[0]);
        if (!setup_port(attached_tnc, arguments.baudrate)) {
            printf("Error during serial port setup");
            return 0;
        }
    } else {
        attached_tnc = open_tcp(tcp_host, tcp_port);
    }

    if (lk_enabled) {
        if (!lk_start(attached_tnc, 5000)) {
            printf("Error: no flow report from the LoRaKISS radio within 5 s. Check the baud rate\r\n"
                   "matches the firmware, the firmware has flow reports (HW_FLOW), and nothing\r\n"
                   "else has the port open.\r\n");
            cleanup();
            exit(1);
        }
        printf("LoRaKISS radio answered; pacing with a window of %d packets\r\n", lk_window);
        if (!lk_apply_settings()) {
            cleanup();
            exit(1);
        }
        attached_if = open_tap();
        if (lk_adapt) {
            printf("Adaptive SF on: SF12 discovery window every %d s, margin %.1f dB, fastest SF%d\r\n",
                   lk_adapt_period, lk_sf_margin, lk_sf_min);
        }
    }

    printf("TNC interface configured as %s\r\n", if_name);
    if (lk_enabled && !lk_ctl_open(if_name)) {
        cleanup();
        exit(1);
    }

    fds[IF_FD_INDEX].fd = attached_if;
    fds[IF_FD_INDEX].events = POLLIN;
    fds[TNC_FD_INDEX].fd = attached_tnc;
    fds[TNC_FD_INDEX].events = POLLIN;
    
    if (daemonize) {
        become_daemon();
        syslog(LOG_NOTICE, "tncattach daemon running");
    }

    read_loop();

    return 0;
}
