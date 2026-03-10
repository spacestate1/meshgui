/*
 * meshgui - Meshtastic Serial Monitor
 *
 * Connects to a Meshtastic device over USB serial, decodes the protobuf
 * protocol, and displays messages and node info in a Nuklear/SDL2 GUI.
 *
 * Build: ./build.sh
 * Run:   ./meshgui
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <ctype.h>
#include <stdbool.h>
#include <time.h>
#include <math.h>
#include <dirent.h>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <errno.h>
#include <signal.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <pthread.h>

#include <curl/curl.h>

#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#include "stb_image.h"

#include <SDL.h>

#define NK_INCLUDE_FIXED_TYPES
#define NK_INCLUDE_STANDARD_IO
#define NK_INCLUDE_STANDARD_VARARGS
#define NK_INCLUDE_DEFAULT_ALLOCATOR
#define NK_INCLUDE_VERTEX_BUFFER_OUTPUT
#define NK_INCLUDE_FONT_BAKING
#define NK_INCLUDE_DEFAULT_FONT
#define NK_IMPLEMENTATION
#include "nuklear.h"

#define NK_SDL_RENDERER_IMPLEMENTATION
#include "nuklear_sdl_renderer.h"

/* ================================================================
 * Headless Mode Support
 * ================================================================ */

static bool g_headless = false;
static volatile sig_atomic_t g_quit = 0;

static void sigint_handler(int sig) {
    (void)sig;
    g_quit = 1;
}

static uint32_t get_ticks(void) {
    if (g_headless) {
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        return (uint32_t)(ts.tv_sec * 1000 + ts.tv_nsec / 1000000);
    }
    return SDL_GetTicks();
}

/* ================================================================
 * Constants
 * ================================================================ */

#define SERIAL_START1   0x94
#define SERIAL_START2   0xC3
#define MAX_NODES       256
#define MAX_MESSAGES    512
#define MAX_DEVICES     32
#define RX_BUF_SIZE     8192
#define FRAME_MAX       4096
#define WIN_W           1280
#define WIN_H           960
#define SIG_MAX_SAMPLES 10000
#define SIG_MAX_NODES   64
#define SIG_MAGIC       0x53494748  /* "SIGH" */
#define PKT_FINE_MAX    300         /* 5 min at 1 sample/sec */
#define PKT_COARSE_MAX  20160      /* 1 week at 30s intervals */

/* Map tile cache */
#define MAP_TILE_SIZE   256        /* OSM tiles are 256x256 px */
#define MAP_TILE_MAX    128        /* max cached tile textures */
#define MAP_ZOOM_MIN    2
#define MAP_ZOOM_MAX    18

/* Meshtastic PortNum (subset) */
enum {
    PORT_TEXT_MESSAGE = 1,
    PORT_POSITION     = 3,
    PORT_NODEINFO     = 4,
    PORT_ROUTING      = 5,
    PORT_ADMIN        = 6,
    PORT_STOREFORWARD = 65,
    PORT_TELEMETRY    = 67,
    PORT_TRACEROUTE   = 70,
    PORT_NEIGHBORINFO = 71,
};

/* Protobuf wire types */
enum {
    PB_VARINT = 0,
    PB_64BIT  = 1,
    PB_LEN    = 2,
    PB_32BIT  = 5,
};

static const char *hw_model_name(int m) {
    switch (m) {
    case 0:   return "UNSET";
    case 4:   return "TBEAM";
    case 7:   return "T_ECHO";
    case 9:   return "RAK4631";
    case 31:  return "STATION_G2";
    case 33:  return "T_ECHO+";
    case 43:  return "HELTEC_V3";
    case 50:  return "T_DECK";
    case 69:  return "T114";
    case 71:  return "T1000_E";
    case 94:  return "MESH_POCKET";
    case 95:  return "SOLAR_NODE";
    case 99:  return "WIO_L1";
    case 101: return "MUZI_R1";
    case 110: return "HELTEC_V4";
    case 122: return "TBEAM_1W";
    default: {
        static char buf[16];
        snprintf(buf, sizeof(buf), "HW_%d", m);
        return buf;
    }
    }
}

static const char *portnum_name(int p) {
    switch (p) {
    case PORT_TEXT_MESSAGE: return "TEXT";
    case PORT_POSITION:    return "POS";
    case PORT_NODEINFO:    return "NODE";
    case PORT_ROUTING:     return "ROUTE";
    case PORT_STOREFORWARD:return "S&F";
    case PORT_TELEMETRY:   return "TELEM";
    case PORT_TRACEROUTE:  return "TRACE";
    case PORT_NEIGHBORINFO:return "NBOR";
    default: {
        static char buf[16];
        snprintf(buf, sizeof(buf), "PORT_%d", p);
        return buf;
    }
    }
}

static const char *modem_preset_name(int p) {
    switch (p) {
    case 0: return "LONG_FAST";
    case 1: return "LONG_SLOW";
    case 2: return "VERY_LONG_SLOW";
    case 3: return "MEDIUM_SLOW";
    case 4: return "MEDIUM_FAST";
    case 5: return "SHORT_SLOW";
    case 6: return "SHORT_FAST";
    case 7: return "LONG_MODERATE";
    case 8: return "SHORT_TURBO";
    case 9: return "LONG_TURBO";
    default: return "UNKNOWN";
    }
}

static const char *region_name(int r) {
    switch (r) {
    case 0:  return "UNSET";
    case 1:  return "US";
    case 2:  return "EU_433";
    case 3:  return "EU_868";
    case 4:  return "CN";
    case 5:  return "JP";
    case 6:  return "ANZ";
    case 7:  return "KR";
    case 8:  return "TW";
    case 9:  return "RU";
    case 10: return "IN";
    case 11: return "NZ_865";
    case 12: return "TH";
    case 13: return "LORA_24";
    case 14: return "UA_433";
    case 15: return "UA_868";
    case 16: return "MY_433";
    case 17: return "MY_919";
    case 18: return "SG_923";
    case 19: return "PH_433";
    case 20: return "PH_868";
    case 21: return "PH_915";
    case 22: return "ANZ_433";
    case 23: return "KZ_433";
    case 24: return "KZ_863";
    case 25: return "NP_865";
    case 26: return "BR_902";
    default: return "OTHER";
    }
}

static const char *bt_mode_name(int m) {
    switch (m) {
    case 0: return "RANDOM_PIN";
    case 1: return "FIXED_PIN";
    case 2: return "NO_PIN";
    default: return "UNKNOWN";
    }
}

static const char *device_role_name(int r) {
    switch (r) {
    case 0:  return "CLIENT";
    case 1:  return "CLIENT_MUTE";
    case 2:  return "ROUTER";
    case 3:  return "ROUTER_CLIENT";
    case 4:  return "REPEATER";
    case 5:  return "TRACKER";
    case 6:  return "SENSOR";
    case 7:  return "TAK";
    case 8:  return "CLIENT_HIDDEN";
    case 9:  return "LOST_AND_FOUND";
    case 10: return "TAK_TRACKER";
    case 11: return "ROUTER_LATE";
    case 12: return "CLIENT_BASE";
    default: return "UNKNOWN";
    }
}

static const char *hw_cpu_name(int m) {
    switch (m) {
    case 4:   return "ESP32 (TBEAM)";
    case 7:   return "nRF52840 (T-Echo)";
    case 9:   return "nRF52840 (RAK4631)";
    case 31:  return "ESP32-S3 (Station G2)";
    case 33:  return "nRF52840 (T-Echo+)";
    case 43:  return "ESP32-S3 (Heltec V3)";
    case 50:  return "ESP32-S3 (T-Deck)";
    case 69:  return "nRF52840 (T114)";
    case 71:  return "nRF52840 (T1000-E)";
    case 94:  return "ESP32-S3 (Mesh Pocket)";
    case 95:  return "ESP32-S3 (Solar Node)";
    case 99:  return "ESP32 (Wio L1)";
    case 101: return "ESP32-S3 (Muzi R1)";
    case 110: return "ESP32-S3 (Heltec V4)";
    case 122: return "ESP32 (TBEAM 1W)";
    default:  return "Unknown";
    }
}

static const char *firmware_edition_name(int e) {
    switch (e) {
    case 0:   return "VANILLA";
    case 1:   return "SMART_CITIZEN";
    case 16:  return "OPEN_SAUCE";
    case 17:  return "DEFCON";
    case 18:  return "BURNING_MAN";
    case 19:  return "HAMVENTION";
    case 127: return "DIY_EDITION";
    default:  return "UNKNOWN";
    }
}

static const char *rebroadcast_mode_name(int m) {
    switch (m) {
    case 0: return "ALL";
    case 1: return "ALL_SKIP_DECODING";
    case 2: return "LOCAL_ONLY";
    case 3: return "KNOWN_ONLY";
    case 4: return "NONE";
    case 5: return "CORE_PORTNUMS_ONLY";
    default: return "UNKNOWN";
    }
}

static const char *buzzer_mode_name(int m) {
    switch (m) {
    case 0: return "ALL_ENABLED";
    case 1: return "DISABLED";
    case 2: return "NOTIFICATIONS_ONLY";
    case 3: return "SYSTEM_ONLY";
    case 4: return "DIRECT_MSG_ONLY";
    default: return "UNKNOWN";
    }
}

/* ================================================================
 * Data Structures
 * ================================================================ */

typedef struct {
    uint32_t num;
    char     id[20];
    char     long_name[64];
    char     short_name[8];
    int      hw_model;
    int      role;
    int      battery_level;
    float    voltage;
    uint32_t metrics_time;   /* when battery/metrics were last updated */
    float    channel_util;
    float    air_util_tx;
    uint32_t uptime;
    float    snr;
    int      rssi;
    int      hops_away;
    uint32_t last_heard;
    int32_t  latitude_i;
    int32_t  longitude_i;
    int      altitude;
    bool     has_position;
    bool     is_favorite;
    int      msg_cnt;       /* transient: message count for display */
    uint8_t  public_key[32];
    bool     has_pubkey;
} MeshNode;

typedef struct {
    uint32_t from_num;
    uint32_t to_num;
    char     text[512];
    uint32_t rx_time;
    float    snr;
    int      rssi;
    int      hop_limit;
    int      hop_start;
    int      portnum;
    int      channel;    /* channel index (0=primary, 1+=secondary) */
    bool     is_dm;
} MeshMessage;

typedef struct {
    uint32_t time;
    float    snr;
    int      rssi;
} SignalSample;

typedef struct {
    uint32_t     node_num;
    SignalSample samples[SIG_MAX_SAMPLES];
    int          head;
    int          count;
} SignalHistory;

/* Telemetry sample — device metrics over time */
#define TELEM_MAX_SAMPLES 5000
#define TELEM_MAX_NODES   64

typedef struct {
    uint32_t time;
    int      battery;     /* 0-100 percent */
    float    voltage;
    float    chan_util;
    float    air_util;
    uint32_t uptime;
} TelemSample;

typedef struct {
    uint32_t    node_num;
    TelemSample samples[TELEM_MAX_SAMPLES];
    int         head;
    int         count;
} TelemHistory;

/* Packet rate sample — for real-time RX/TX/Relay graph */
typedef struct {
    uint32_t time;       /* get_ticks() */
    int      rx_delta;   /* packets received this interval */
    int      tx_delta;   /* packets sent this interval */
    int      relay_delta;/* packets relayed this interval */
    int      rx_bytes;   /* bytes received this interval */
    int      tx_bytes;   /* bytes sent this interval */
    int      relay_bytes;/* bytes relayed this interval */
} PacketSample;

/* Coarse packet sample — for longer time ranges (30s intervals) */
typedef struct {
    uint32_t time;       /* get_ticks() */
    int      rx_total;   /* cumulative rx at this point */
    int      tx_total;   /* cumulative tx at this point */
    int      relay_total;/* cumulative relay at this point */
    int      rx_bytes_total;
    int      tx_bytes_total;
    int      relay_bytes_total;
} PacketCoarse;

/* Relay log entry — header-level info for packets we forwarded */
#define RELAY_LOG_MAX 500

typedef struct {
    uint32_t time;       /* rx_time (unix) */
    uint32_t from_num;
    uint32_t to_num;
    int      portnum;
    float    snr;
    int      rssi;
    int      hop_limit;
    int      hop_start;
    int      channel;
    bool     is_relay;   /* true if our node rebroadcast this */
    bool     encrypted;  /* true if packet had no decoded payload */
    char     payload_preview[256]; /* decoded payload preview for unencrypted packets */
} RelayEntry;

typedef struct {
    int          zoom, tx, ty;    /* tile coordinates */
    SDL_Texture *tex;
    uint32_t     last_use;        /* get_ticks() for LRU eviction */
} MapTile;

/* async tile fetch queue */
#define TILE_QUEUE_MAX 64

typedef struct {
    int zoom, tx, ty;
} TileRequest;

typedef struct {
    int      zoom, tx, ty;
    uint8_t *pixels;   /* RGBA, caller frees via stbi_image_free */
    int      w, h;
} TileResult;

typedef struct {
    pthread_t       thread;
    pthread_mutex_t mutex;
    pthread_cond_t  cond;
    bool            running;
    CURL           *curl;          /* reused handle for the worker */

    TileRequest     req_queue[TILE_QUEUE_MAX];
    int             req_head, req_tail, req_count;

    TileResult      res_queue[TILE_QUEUE_MAX];
    int             res_count;

    /* de-dup: track what's already queued or in-flight */
    TileRequest     pending[TILE_QUEUE_MAX];
    int             pending_count;
} TileFetcher;

enum {
    ST_DEVICE_SELECT = 0,
    ST_SUDO_DIALOG,
    ST_CONNECTING,
    ST_CONNECTED,
};

typedef struct {
    /* serial */
    int      serial_fd;
    uint8_t  rx_buf[RX_BUF_SIZE];
    int      rx_len;

    /* state */
    int      state;
    uint32_t config_id;
    uint32_t my_node_num;
    char     fw_version[32];

    /* my_info fields */
    uint32_t reboot_count;
    uint32_t min_app_version;
    char     pio_env[32];
    int      firmware_edition;
    uint32_t nodedb_count;

    /* device metadata */
    uint32_t meta_device_state_version;
    bool     meta_has_wifi;
    bool     meta_has_bluetooth;
    bool     meta_has_ethernet;
    bool     meta_can_shutdown;
    int      meta_hw_model;
    int      meta_role;
    uint32_t meta_position_flags;
    bool     meta_has_remote_hardware;
    bool     meta_has_pkc;
    uint32_t meta_excluded_modules;
    bool     has_device_metadata;

    char     status[256];

    /* devices */
    char     devs[MAX_DEVICES][64];
    char     dev_label[MAX_DEVICES][128]; /* display label: "/dev/ttyACM1 [Meshtastic - CH343]" */
    bool     dev_is_mesh[MAX_DEVICES];    /* true if USB VID/PID matches known Meshtastic hardware */
    int      dev_count;
    int      dev_sel;

    /* sudo */
    char     sudo_pass[128];
    int      sudo_pass_len;
    bool     sudo_failed;

    /* mesh data */
    MeshNode    nodes[MAX_NODES];
    int         node_count;
    MeshMessage msgs[MAX_MESSAGES];
    int         msg_count;
    int         msg_scroll;

    /* send message (broadcast compose bar) */
    char     send_buf[256];
    int      send_len;
    int      send_chan;      /* channel index to send on */

    /* DM dialog */
    bool     show_dm;
    uint32_t dm_target;     /* node num for DM dialog */

    /* node detail panel */
    uint32_t sel_node;      /* selected node num, 0 = none */

    /* node list sorting */
    int      sort_col;      /* 0=name,1=hw,2=hops,3=snr,4=rssi,5=last_heard */
    bool     sort_asc;      /* true=ascending, false=descending */
    int      sel_idx;       /* index in sorted list, for scroll-follow */
    bool     scroll_to_sel; /* flag to scroll node list to selected */
    char     search[64];   /* node name search filter */
    int      search_len;
    char     dm_buf[256];
    int      dm_len;
    int      dm_chan;

    /* radio config (from LoRaConfig) */
    int      lora_preset;   /* ModemPreset enum */
    int      lora_region;   /* RegionCode enum */
    int      lora_hop_limit;
    int      lora_tx_power;
    bool     lora_tx_enabled;
    uint32_t lora_bw;
    uint32_t lora_sf;
    uint32_t lora_cr;
    int      lora_freq_slot;   /* channel_num / frequency slot */
    bool     lora_ignore_mqtt; /* ignore_mqtt (field 104) */
    bool     lora_ok_to_mqtt;  /* config_ok_to_mqtt (field 105) */
    bool     lora_sx126x_rx_boosted_gain; /* field 13 */
    bool     lora_override_duty_cycle;    /* field 12 */
    float    lora_override_frequency;     /* field 100 */
    bool     lora_pa_fan_disabled;        /* field 103 */

    /* channels */
    struct {
        char name[32];
        int  role;   /* 0=disabled, 1=primary, 2=secondary */
        int  index;
    } channels[8];
    int      chan_count;

    /* bluetooth config */
    bool     bt_enabled;
    int      bt_mode;      /* 0=RANDOM_PIN, 1=FIXED_PIN, 2=NO_PIN */
    uint32_t bt_pin;

    /* device config (from DeviceConfig, Config field 1) */
    int      dev_role;                    /* Role enum */
    int      dev_rebroadcast_mode;        /* RebroadcastMode enum */
    uint32_t dev_node_info_broadcast_secs;
    bool     dev_double_tap_as_button_press;
    bool     dev_led_heartbeat_disabled;
    int      dev_buzzer_mode;             /* BuzzerMode enum */

    /* preferences dialog */
    bool     show_prefs;
    bool     save_history;  /* persist messages & nodes to disk */

    /* security config */
    uint8_t  my_public_key[32];
    uint8_t  my_private_key[32];
    bool     has_my_pubkey;
    bool     has_my_privkey;
    uint8_t  admin_keys[4][32];   /* up to 4 admin keys */
    int      admin_key_count;
    bool     admin_channel_enabled;
    bool     sec_serial_enabled;       /* security.serial_enabled (field 4) */
    bool     sec_is_managed;           /* security.is_managed (field 5) */
    bool     sec_debug_log_api_enabled;/* security.debug_log_api_enabled (field 6) */
    /* signal history */
    SignalHistory *sig_pool;
    int      sig_pool_count;
    int      sig_time_filter;  /* 0=5min,1=30min,2=1h,3=24h,4=1w */

    /* telemetry history */
    TelemHistory *telem_pool;
    int      telem_pool_count;

    /* telemetry graph popup */
    bool     show_telem;        /* popup visible */
    uint32_t telem_node;        /* which node's data to show */
    int      telem_time_filter; /* same scale as sig_time_filter */
    bool     telem_show_batt;
    bool     telem_show_volt;
    bool     telem_show_chan;
    bool     telem_show_air;
    char     telem_status[128]; /* feedback message */
    uint32_t telem_req_time;    /* when request was sent */
    uint32_t telem_req_node;    /* which node we requested from */

    /* unread messages */
    int      last_read_msg;
    int      msg_chan_filter;  /* -1=All, 0+=channel index */

    /* reconnect */
    char     last_dev[64];
    bool     auto_reconnect;
    uint32_t reconnect_time;
    int      reconnect_attempts;

    /* packet stats */
    int      rx_count;       /* total packets received */
    int      relay_count;    /* packets we likely relayed */
    int      tx_count;       /* packets we sent */
    int      rx_bytes;       /* total bytes received */
    int      tx_bytes;       /* total bytes sent */
    int      relay_bytes;    /* total bytes relayed */
    RelayEntry relay_log[RELAY_LOG_MAX];
    int      relay_log_head;
    int      relay_log_count;
    bool     show_relay_log;
    bool     show_device_info;
    int      relay_payload_idx; /* index into relay_log for payload popup, -1 = none */

    /* packet rate graph — fine (1/sec, 5 min) */
    PacketSample pkt_fine[PKT_FINE_MAX];
    int      pkt_fine_head;
    int      pkt_fine_count;
    uint32_t pkt_fine_tick;  /* get_ticks() of last fine sample */
    int      pkt_prev_rx;   /* rx_count at last fine sample */
    int      pkt_prev_tx;
    int      pkt_prev_relay;
    int      pkt_prev_rx_bytes;
    int      pkt_prev_tx_bytes;
    int      pkt_prev_relay_bytes;

    /* packet rate graph — coarse (30s, 1 week) */
    PacketCoarse *pkt_coarse;  /* heap-allocated [PKT_COARSE_MAX] */
    int      pkt_coarse_head;
    int      pkt_coarse_count;
    uint32_t pkt_coarse_tick;

    int      pkt_time_filter; /* 0=live, 1=30m, 2=1h, 3=day, 4=week */
    int      pkt_line_mode;  /* 0=bytes/interval, 1=avg bytes/pkt */

    /* packet data export dialog */
    bool     show_pkt_export;
    char     export_dir[512];
    char     export_entries[64][256]; /* directory listing */
    bool     export_is_dir[64];
    int      export_entry_count;
    int      export_sel;             /* selected entry index */
    char     export_status[128];

    /* map view */
    bool     show_map;
    bool     map_centered;     /* true once we've auto-centered on nodes */
    float    map_center_lat;   /* center in degrees */
    float    map_center_lon;
    int      map_zoom;         /* OSM zoom level */
    bool     map_dragging;
    float    map_drag_start_lat, map_drag_start_lon;
    int      map_drag_x, map_drag_y;
    MapTile      map_tiles[MAP_TILE_MAX];
    int          map_tile_count;
    SDL_Renderer *renderer;    /* stored for texture creation */
    TileFetcher  *fetcher;     /* async tile download thread */
    uint32_t     map_last_click_time; /* for double-click detection */
    uint32_t     map_last_click_node; /* node clicked last time */
    bool         show_map_node_pkts;  /* node packet popup visible */
    uint32_t     map_pkt_node;        /* which node's packets to show */

    /* control */
    bool     running;

    /* headless mode */
    bool     headless;
    char     json_dir[256];
    uint32_t json_write_time;
    int      json_interval;    /* seconds between JSON exports, default 10 */

    /* timing */
    uint32_t hs_step;     /* handshake step: 0=flush,1=req,2=wait,3=done */
    uint32_t hs_time;
    uint32_t hb_time;     /* last heartbeat */
    uint32_t refresh_time; /* last auto-refresh */
    bool     refreshing;   /* true while waiting for config_complete after refresh */

    /* debug log */
#define DLOG_LINES 64
#define DLOG_LINE_LEN 128
    char     dlog[DLOG_LINES][DLOG_LINE_LEN];
    int      dlog_head;
    int      dlog_count;

    /* BBS */
#define BBS_MAX_POSTS 64
#define BBS_POST_LEN  200
#define BBS_AUTHOR_LEN 40
#define BBS_MAX_VISITORS 32
    bool     bbs_enabled;
    bool     show_bbs;
    bool     show_bbs_table;   /* full table view dialog */
    struct {
        char     text[BBS_POST_LEN];
        char     author[BBS_AUTHOR_LEN];
        uint32_t time;
        uint32_t node_num;     /* sender node number (0 = local/admin) */
        int      channel;      /* channel it was posted on */
    } bbs_posts[BBS_MAX_POSTS];
    int      bbs_count;
    char     bbs_file[256];    /* persistence path */

    /* BBS visitor log — tracks nodes that sent commands */
    struct {
        uint32_t node_num;
        uint32_t last_time;    /* last command time */
        char     last_cmd[64]; /* last command they sent */
        int      channel;      /* channel they used */
    } bbs_visitors[BBS_MAX_VISITORS];
    int      bbs_visitor_count;

    /* BBS GUI state */
    int      bbs_edit_idx;     /* post being edited, -1 = none */
    char     bbs_edit_buf[BBS_POST_LEN];
    int      bbs_edit_len;
    int      bbs_reply_idx;    /* visitor index for DM reply, -1 = none */
    char     bbs_reply_buf[256];
    int      bbs_reply_len;
    char     bbs_compose[BBS_POST_LEN];
    int      bbs_compose_len;

    /* BBS configurable command names */
#define BBS_CMD_LEN 16
#define BBS_CMD_COUNT 6
    char     bbs_cmd[BBS_CMD_COUNT][BBS_CMD_LEN]; /* 0=help 1=time 2=list 3=read 4=post 5=menu */
    int      bbs_cmd_len[BBS_CMD_COUNT];
    char     bbs_cmd_file[256];
    bool     bbs_show_settings;
} App;

/* forward declarations */
static void history_save(App *a);
static void history_load(App *a);
static bool msg_is_dup(App *a, uint32_t from, uint32_t rx_time, const char *text);
static const char *node_name(App *a, uint32_t num);
static void send_text_message(App *a, const char *text, uint32_t dest, int channel);
static bool bbs_handle_message(App *a, uint32_t from, const char *text, int channel);
static void bbs_load(App *a);
static void bbs_save(App *a);
static void sig_save(App *a);
static void sig_load(App *a);

__attribute__((format(printf, 2, 3)))
static void dlog(App *a, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    char *line = a->dlog[a->dlog_head];
    /* prefix with timestamp */
    uint32_t t = get_ticks();
    int off = snprintf(line, DLOG_LINE_LEN, "[%u.%03u] ", t / 1000, t % 1000);
    vsnprintf(line + off, DLOG_LINE_LEN - off, fmt, ap);
    va_end(ap);
    fprintf(stderr, "%s\n", line);
    a->dlog_head = (a->dlog_head + 1) % DLOG_LINES;
    if (a->dlog_count < DLOG_LINES) a->dlog_count++;
}

/* ================================================================
 * Protobuf Mini-Decoder
 * ================================================================ */

typedef struct { const uint8_t *d; int len, pos; } Pb;

static void pb_init(Pb *p, const uint8_t *d, int len) {
    p->d = d; p->len = len; p->pos = 0;
}

static uint64_t pb_varint(Pb *p) {
    uint64_t v = 0; int s = 0;
    while (p->pos < p->len && s < 64) {
        uint8_t b = p->d[p->pos++];
        v |= (uint64_t)(b & 0x7F) << s;
        if (!(b & 0x80)) return v;
        s += 7;
    }
    return v;
}

static bool pb_tag(Pb *p, int *fld, int *wt) {
    if (p->pos >= p->len) return false;
    uint64_t t = pb_varint(p);
    *fld = (int)(t >> 3);
    *wt  = (int)(t & 7);
    return *fld != 0;
}

static uint32_t pb_fixed32(Pb *p) {
    if (p->pos + 4 > p->len) { p->pos = p->len; return 0; }
    uint32_t v = p->d[p->pos] | ((uint32_t)p->d[p->pos+1]<<8) |
                 ((uint32_t)p->d[p->pos+2]<<16) | ((uint32_t)p->d[p->pos+3]<<24);
    p->pos += 4;
    return v;
}

static float pb_float(Pb *p) {
    uint32_t bits = pb_fixed32(p);
    float f; memcpy(&f, &bits, 4);
    return f;
}

static bool pb_bytes(Pb *p, const uint8_t **out, int *olen) {
    uint64_t len = pb_varint(p);
    if (p->pos >= p->len || len > (uint64_t)(p->len - p->pos) || len > (uint64_t)INT_MAX) {
        p->pos = p->len; return false;
    }
    *out = p->d + p->pos;
    *olen = (int)len;
    p->pos += (int)len;
    return true;
}

static bool pb_string(Pb *p, char *buf, int bsz) {
    const uint8_t *d; int n;
    if (!pb_bytes(p, &d, &n)) return false;
    int c = n < bsz - 1 ? n : bsz - 1;
    memcpy(buf, d, c); buf[c] = '\0';
    return true;
}

static void pb_skip(Pb *p, int wt) {
    switch (wt) {
    case PB_VARINT: pb_varint(p); break;
    case PB_64BIT:  p->pos += 8; break;
    case PB_LEN: {
        uint64_t n = pb_varint(p);
        if (p->pos >= p->len || n > (uint64_t)(p->len - p->pos)) { p->pos = p->len; return; }
        p->pos += (int)n;
    } break;
    case PB_32BIT:  p->pos += 4; break;
    default:        p->pos = p->len; break;
    }
    if (p->pos > p->len) p->pos = p->len;
}

/* ================================================================
 * Protobuf Mini-Encoder
 * ================================================================ */

static int pb_enc_varint(uint8_t *buf, uint64_t val) {
    int n = 0;
    do { buf[n] = val & 0x7F; val >>= 7; if (val) buf[n] |= 0x80; n++; } while (val);
    return n;
}

static int pb_enc_tag(uint8_t *buf, int fld, int wt) {
    return pb_enc_varint(buf, ((uint64_t)fld << 3) | wt);
}

/* Buffer-based encoder for nested messages */
#define PBB_CAP 512
typedef struct { uint8_t d[PBB_CAP]; int len; bool overflow; } PbBuf;

static void pbb_init(PbBuf *b) { b->len = 0; b->overflow = false; }

static int pbb_remaining(PbBuf *b) { return PBB_CAP - b->len; }

static void pbb_varint(PbBuf *b, int fld, uint64_t val) {
    if (b->overflow || pbb_remaining(b) < 20) { b->overflow = true; return; }
    b->len += pb_enc_tag(b->d + b->len, fld, PB_VARINT);
    b->len += pb_enc_varint(b->d + b->len, val);
}

static void pbb_fixed32(PbBuf *b, int fld, uint32_t val) {
    if (b->overflow || pbb_remaining(b) < 14) { b->overflow = true; return; }
    b->len += pb_enc_tag(b->d + b->len, fld, PB_32BIT);
    b->d[b->len++] = val & 0xFF;
    b->d[b->len++] = (val >> 8) & 0xFF;
    b->d[b->len++] = (val >> 16) & 0xFF;
    b->d[b->len++] = (val >> 24) & 0xFF;
}

static void pbb_bytes(PbBuf *b, int fld, const uint8_t *data, int len) {
    int need = 10 + len; /* tag(5) + varint_len(5) + data */
    if (b->overflow || len < 0 || pbb_remaining(b) < need) { b->overflow = true; return; }
    b->len += pb_enc_tag(b->d + b->len, fld, PB_LEN);
    b->len += pb_enc_varint(b->d + b->len, (uint64_t)len);
    memcpy(b->d + b->len, data, len);
    b->len += len;
}

static void pbb_sub(PbBuf *b, int fld, PbBuf *sub) {
    int need = 10 + sub->len; /* tag(5) + varint_len(5) + sub data */
    if (b->overflow || sub->overflow || pbb_remaining(b) < need) { b->overflow = true; return; }
    b->len += pb_enc_tag(b->d + b->len, fld, PB_LEN);
    b->len += pb_enc_varint(b->d + b->len, sub->len);
    memcpy(b->d + b->len, sub->d, sub->len);
    b->len += sub->len;
}

/* ================================================================
 * Meshtastic Protocol Decoders
 * ================================================================ */

static MeshNode *node_find(App *a, uint32_t num) {
    for (int i = 0; i < a->node_count; i++)
        if (a->nodes[i].num == num) return &a->nodes[i];
    return NULL;
}

static MeshNode *node_get(App *a, uint32_t num) {
    MeshNode *n = node_find(a, num);
    if (n) return n;
    if (a->node_count >= MAX_NODES) return NULL;
    n = &a->nodes[a->node_count++];
    memset(n, 0, sizeof(*n));
    n->num = num;
    snprintf(n->id, sizeof(n->id), "!%08x", num);
    snprintf(n->long_name, sizeof(n->long_name), "Mesh %04x", num & 0xFFFF);
    snprintf(n->short_name, sizeof(n->short_name), "%04x", num & 0xFFFF);
    return n;
}

static const char *node_name(App *a, uint32_t num) {
    if (num == 0xFFFFFFFF) return "^all";
    MeshNode *n = node_find(a, num);
    if (n) return n->long_name;
    static char buf[20];
    snprintf(buf, sizeof(buf), "!%08x", num);
    return buf;
}

/* ================================================================
 * Signal History
 * ================================================================ */

static SignalHistory *sig_find(App *a, uint32_t node_num) {
    for (int i = 0; i < a->sig_pool_count; i++)
        if (a->sig_pool[i].node_num == node_num) return &a->sig_pool[i];
    return NULL;
}

static SignalHistory *sig_get(App *a, uint32_t node_num) {
    SignalHistory *h = sig_find(a, node_num);
    if (h) return h;
    if (a->sig_pool_count >= SIG_MAX_NODES) return NULL;
    h = &a->sig_pool[a->sig_pool_count++];
    memset(h, 0, sizeof(*h));
    h->node_num = node_num;
    return h;
}

static void sig_push(App *a, uint32_t node_num, uint32_t t, float snr, int rssi) {
    if (!a->sig_pool || !node_num) return;
    if (snr == 0 && rssi == 0) return;  /* skip empty readings */
    SignalHistory *h = sig_get(a, node_num);
    if (!h) return;
    SignalSample *s = &h->samples[h->head];
    s->time = t ? t : (uint32_t)time(NULL);
    s->snr  = snr;
    s->rssi = rssi;
    h->head = (h->head + 1) % SIG_MAX_SAMPLES;
    if (h->count < SIG_MAX_SAMPLES) h->count++;
}

static int sig_filter_seconds(int idx) {
    switch (idx) {
    case 0: return 300;      /* 5 min */
    case 1: return 1800;     /* 30 min */
    case 2: return 3600;     /* 1 hour */
    case 3: return 86400;    /* 24 hours */
    case 4: return 604800;   /* 1 week */
    default: return 3600;
    }
}

/* telemetry history helpers */
static TelemHistory *telem_find(App *a, uint32_t node_num) {
    for (int i = 0; i < a->telem_pool_count; i++)
        if (a->telem_pool[i].node_num == node_num) return &a->telem_pool[i];
    return NULL;
}

static TelemHistory *telem_get(App *a, uint32_t node_num) {
    TelemHistory *h = telem_find(a, node_num);
    if (h) return h;
    if (a->telem_pool_count >= TELEM_MAX_NODES) return NULL;
    h = &a->telem_pool[a->telem_pool_count++];
    memset(h, 0, sizeof(*h));
    h->node_num = node_num;
    return h;
}

static void telem_push(App *a, uint32_t node_num, uint32_t t,
                        int batt, float volt, float chan, float air, uint32_t up) {
    if (!a->telem_pool || !node_num) return;
    if (batt == 0 && volt < 0.01f) return;
    TelemHistory *h = telem_get(a, node_num);
    if (!h) return;
    TelemSample *s = &h->samples[h->head];
    s->time     = t ? t : (uint32_t)time(NULL);
    s->battery  = batt;
    s->voltage  = volt;
    s->chan_util = chan;
    s->air_util = air;
    s->uptime   = up;
    h->head = (h->head + 1) % TELEM_MAX_SAMPLES;
    if (h->count < TELEM_MAX_SAMPLES) h->count++;
}

static void dec_user(Pb *p, MeshNode *n) {
    int f, w;
    while (pb_tag(p, &f, &w)) {
        switch (f) {
        case 1: pb_string(p, n->id, sizeof(n->id)); break;
        case 2: pb_string(p, n->long_name, sizeof(n->long_name)); break;
        case 3: pb_string(p, n->short_name, sizeof(n->short_name)); break;
        case 5: n->hw_model = (int)pb_varint(p); break;
        case 6: { const uint8_t *kd; int kl;
                  if (pb_bytes(p, &kd, &kl) && kl == 32) {
                      memcpy(n->public_key, kd, 32);
                      n->has_pubkey = true;
                  }
                  break; }
        case 7: n->role     = (int)pb_varint(p); break;
        default: pb_skip(p, w); break;
        }
    }
}

static void dec_position(Pb *p, MeshNode *n) {
    int f, w;
    while (pb_tag(p, &f, &w)) {
        switch (f) {
        case 1: n->latitude_i  = (int32_t)pb_fixed32(p); n->has_position = true; break;
        case 2: n->longitude_i = (int32_t)pb_fixed32(p); break;
        case 3: n->altitude    = (int)pb_varint(p); break;
        default: pb_skip(p, w); break;
        }
    }
}

static void dec_devmetrics(App *a, Pb *p, MeshNode *n, uint32_t rx_time) {
    int f, w;
    while (pb_tag(p, &f, &w)) {
        switch (f) {
        case 1: n->battery_level = (int)pb_varint(p);  break;
        case 2: n->voltage       = pb_float(p);         break;
        case 3: n->channel_util  = pb_float(p);         break;
        case 4: n->air_util_tx   = pb_float(p);         break;
        case 5: n->uptime        = (uint32_t)pb_varint(p); break;
        default: pb_skip(p, w); break;
        }
    }
    n->metrics_time = rx_time ? rx_time : (uint32_t)time(NULL);
    telem_push(a, n->num, n->metrics_time,
               n->battery_level, n->voltage, n->channel_util, n->air_util_tx, n->uptime);
}

static void dec_nodeinfo(App *a, Pb *p) {
    /* first pass: extract node num */
    Pb cp = *p;
    uint32_t num = 0;
    int f, w;
    while (pb_tag(&cp, &f, &w)) {
        if (f == 1 && w == PB_VARINT) { num = (uint32_t)pb_varint(&cp); break; }
        pb_skip(&cp, w);
    }
    if (!num) return;

    MeshNode *n = node_get(a, num);
    if (!n) return;

    while (pb_tag(p, &f, &w)) {
        switch (f) {
        case 1: pb_varint(p); break;
        case 2: { const uint8_t *d; int l;
                  if (pb_bytes(p, &d, &l)) { Pb s; pb_init(&s, d, l); dec_user(&s, n); }
                  break; }
        case 3: { const uint8_t *d; int l;
                  if (pb_bytes(p, &d, &l)) { Pb s; pb_init(&s, d, l); dec_position(&s, n); }
                  break; }
        case 4: n->snr        = pb_float(p); break;
        case 5: n->last_heard = pb_fixed32(p); break;
        case 6: { const uint8_t *d; int l;
                  if (pb_bytes(p, &d, &l)) { Pb s; pb_init(&s, d, l); dec_devmetrics(a, &s, n, n->last_heard); }
                  break; }
        case 9:  n->hops_away   = (int)pb_varint(p); break;
        case 10: n->is_favorite = pb_varint(p) != 0; break;
        default: pb_skip(p, w); break;
        }
    }
    /* record signal sample */
    if (n->snr != 0 || n->rssi != 0)
        sig_push(a, num, n->last_heard, n->snr, n->rssi);
}

static void send_admin_get_metadata(App *a); /* forward decl */

static void dec_packet(App *a, Pb *p) {
    uint32_t from = 0, to = 0, rx_time = 0;
    float snr = 0;
    int rssi = 0, hop_limit = 0, hop_start = 0, channel = 0;
    const uint8_t *dec_data = NULL;
    int dec_len = 0;
    bool has_decoded = false;
    int f, w;
    while (pb_tag(p, &f, &w)) {
        switch (f) {
        case 1:  from      = pb_fixed32(p); break;
        case 2:  to        = pb_fixed32(p); break;
        case 3:  channel   = (int)pb_varint(p); break;
        case 4:  { const uint8_t *d; int l;
                   if (pb_bytes(p, &d, &l)) { dec_data = d; dec_len = l; has_decoded = true; }
                   break; }
        case 5:  pb_skip(p, w); break;  /* encrypted payload — presence without field 4 means encrypted */
        case 6:  pb_fixed32(p); break;  /* id */
        case 7:  rx_time   = pb_fixed32(p); break;
        case 8:  snr       = pb_float(p); break;
        case 9:  hop_limit = (int)pb_varint(p); break;
        case 12: rssi      = (int32_t)(int64_t)pb_varint(p); break;
        case 15: hop_start = (int)pb_varint(p); break;
        default: pb_skip(p, w); break;
        }
    }

    /* fallback: if radio didn't set rx_time, use local clock */
    if (!rx_time)
        rx_time = (uint32_t)time(NULL);

    /* packet stats — count BEFORE has_decoded check so encrypted relays are tracked */
    int pkt_bytes = dec_len > 0 ? dec_len : 0;
    if (from != 0) {
        a->rx_count++;
        a->rx_bytes += pkt_bytes;
        if (from == a->my_node_num) {
            a->tx_count++;
            a->tx_bytes += pkt_bytes;
        }

        /* detect relay: packet not from us, not addressed to us, still has hops
           -> our node will rebroadcast it */
        bool is_relay = (from != a->my_node_num &&
                         to != a->my_node_num &&
                         hop_limit > 0);
        if (is_relay) {
            a->relay_count++;
            a->relay_bytes += pkt_bytes;
        }

        /* log all non-self packets to the packet log */
        if (from != a->my_node_num) {
            int portnum_hdr = 0;
            /* try to get portnum from decoded payload if available */
            if (has_decoded && dec_len > 0) {
                Pb peek; pb_init(&peek, dec_data, dec_len);
                int pf, pw;
                while (pb_tag(&peek, &pf, &pw)) {
                    if (pf == 1) { portnum_hdr = (int)pb_varint(&peek); break; }
                    else pb_skip(&peek, pw);
                }
            }
            int idx = a->relay_log_head;
            RelayEntry *re = &a->relay_log[idx];
            re->time      = rx_time;
            re->from_num  = from;
            re->to_num    = to;
            re->portnum   = portnum_hdr;
            re->snr       = snr;
            re->rssi      = rssi;
            re->hop_limit = hop_limit;
            re->hop_start = hop_start;
            re->channel   = channel;
            re->is_relay  = is_relay;
            re->encrypted = !has_decoded;
            re->payload_preview[0] = '\0';
            a->relay_log_head = (idx + 1) % RELAY_LOG_MAX;
            if (a->relay_log_count < RELAY_LOG_MAX) a->relay_log_count++;
        }
    }

    if (!has_decoded) return;

    /* decode Data sub-message */
    Pb dr; pb_init(&dr, dec_data, dec_len);
    int portnum = 0;
    const uint8_t *payload = NULL;
    int payload_len = 0;
    while (pb_tag(&dr, &f, &w)) {
        switch (f) {
        case 1: portnum = (int)pb_varint(&dr); break;
        case 2: pb_bytes(&dr, &payload, &payload_len); break;
        default: pb_skip(&dr, w); break;
        }
    }

    /* backfill payload preview into the relay log entry we just wrote */
    if (from != a->my_node_num && a->relay_log_count > 0) {
        int prev = (a->relay_log_head - 1 + RELAY_LOG_MAX) % RELAY_LOG_MAX;
        RelayEntry *re = &a->relay_log[prev];
        if (re->from_num == from && re->time == rx_time) {
            if (portnum == PORT_TEXT_MESSAGE && payload && payload_len > 0) {
                int cp = payload_len < (int)sizeof(re->payload_preview)-1
                       ? payload_len : (int)sizeof(re->payload_preview)-1;
                memcpy(re->payload_preview, payload, cp);
                re->payload_preview[cp] = '\0';
            } else if (portnum == PORT_POSITION && payload && payload_len > 0) {
                int32_t lat = 0, lon = 0;
                int alt = 0, sats = 0, spd = 0, trk = 0, src = 0;
                uint32_t ptime = 0;
                Pb pp; pb_init(&pp, payload, payload_len);
                int pf, pw;
                while (pb_tag(&pp, &pf, &pw)) {
                    switch (pf) {
                    case 1:  lat   = (int32_t)pb_fixed32(&pp); break;
                    case 2:  lon   = (int32_t)pb_fixed32(&pp); break;
                    case 3:  alt   = (int)pb_varint(&pp); break;
                    case 4:  ptime = pb_fixed32(&pp); break;
                    case 5:  src   = (int)pb_varint(&pp); break;
                    case 15: spd   = (int)pb_varint(&pp); break;
                    case 16: trk   = (int)pb_varint(&pp); break;
                    case 19: sats  = (int)pb_varint(&pp); break;
                    default: pb_skip(&pp, pw); break;
                    }
                }
                const char *src_name = "?";
                switch (src) { case 0: src_name = "UNSET"; break;
                               case 1: src_name = "MANUAL"; break;
                               case 2: src_name = "GPS_INT"; break;
                               case 3: src_name = "GPS_EXT"; break; }
                int off = snprintf(re->payload_preview, sizeof(re->payload_preview),
                    "Lat: %.5f  Lon: %.5f\nAlt: %dm  Sats: %d\n"
                    "Speed: %d  Track: %d\nSource: %s",
                    lat / 1e7, lon / 1e7, alt, sats, spd, trk, src_name);
                if (ptime) {
                    time_t t = (time_t)ptime;
                    struct tm *tm = localtime(&t);
                    if (tm)
                        snprintf(re->payload_preview + off,
                                 sizeof(re->payload_preview) - off,
                                 "\nTime: %04d-%02d-%02d %02d:%02d:%02d",
                                 tm->tm_year+1900, tm->tm_mon+1, tm->tm_mday,
                                 tm->tm_hour, tm->tm_min, tm->tm_sec);
                }
            } else if (portnum == PORT_TELEMETRY && payload && payload_len > 0) {
                /* Telemetry wraps DeviceMetrics in field 2 */
                int batt = 0; float volt = 0, ch_util = 0, air_util = 0;
                uint32_t up = 0;
                Pb tp; pb_init(&tp, payload, payload_len);
                int tf, tw2;
                while (pb_tag(&tp, &tf, &tw2)) {
                    if (tf == 2 && tw2 == PB_LEN) {
                        const uint8_t *dd; int dl;
                        if (pb_bytes(&tp, &dd, &dl)) {
                            Pb dm; pb_init(&dm, dd, dl);
                            int df, dw;
                            while (pb_tag(&dm, &df, &dw)) {
                                switch (df) {
                                case 1: batt     = (int)pb_varint(&dm); break;
                                case 2: volt     = pb_float(&dm); break;
                                case 3: ch_util  = pb_float(&dm); break;
                                case 4: air_util = pb_float(&dm); break;
                                case 5: up       = (uint32_t)pb_varint(&dm); break;
                                default: pb_skip(&dm, dw); break;
                                }
                            }
                        }
                    } else {
                        pb_skip(&tp, tw2);
                    }
                }
                char upstr[32];
                if (up >= 86400) snprintf(upstr, sizeof(upstr), "%ud %uh", up/86400, (up%86400)/3600);
                else if (up >= 3600) snprintf(upstr, sizeof(upstr), "%uh %um", up/3600, (up%3600)/60);
                else snprintf(upstr, sizeof(upstr), "%um %us", up/60, up%60);
                snprintf(re->payload_preview, sizeof(re->payload_preview),
                    "Battery: %d%%  Voltage: %.2fV\n"
                    "Ch Util: %.1f%%  Air Util: %.1f%%\n"
                    "Uptime: %s",
                    batt, volt, ch_util, air_util, upstr);
            } else if (portnum == PORT_NODEINFO && payload && payload_len > 0) {
                char lname[64] = {0}, sname[8] = {0};
                int hw = 0;
                Pb np; pb_init(&np, payload, payload_len);
                int nf, nw;
                while (pb_tag(&np, &nf, &nw)) {
                    switch (nf) {
                    case 1: pb_string(&np, lname, sizeof(lname)); break;
                    case 2: pb_string(&np, sname, sizeof(sname)); break;
                    case 5: hw = (int)pb_varint(&np); break;
                    default: pb_skip(&np, nw); break;
                    }
                }
                snprintf(re->payload_preview, sizeof(re->payload_preview),
                    "Name: %s  Short: %s\nHardware: %s",
                    lname[0] ? lname : "(none)",
                    sname[0] ? sname : "(none)",
                    hw_model_name(hw));
            } else if (portnum == PORT_NEIGHBORINFO && payload && payload_len > 0) {
                int nbr_count = 0;
                int off = 0;
                off += snprintf(re->payload_preview + off,
                                sizeof(re->payload_preview) - off, "Neighbors:");
                Pb np; pb_init(&np, payload, payload_len);
                int nf, nw;
                while (pb_tag(&np, &nf, &nw)) {
                    if (nf == 1 && nw == PB_LEN) {
                        const uint8_t *nd; int nl;
                        if (pb_bytes(&np, &nd, &nl)) {
                            uint32_t nnum = 0; float nsnr = 0;
                            Pb nb; pb_init(&nb, nd, nl);
                            int bf, bw;
                            while (pb_tag(&nb, &bf, &bw)) {
                                switch (bf) {
                                case 1: nnum = (uint32_t)pb_varint(&nb); break;
                                case 2: nsnr = pb_float(&nb); break;
                                default: pb_skip(&nb, bw); break;
                                }
                            }
                            if (nnum && off < (int)sizeof(re->payload_preview) - 40) {
                                off += snprintf(re->payload_preview + off,
                                    sizeof(re->payload_preview) - off,
                                    "\n  %s (SNR %.1f)", node_name(a, nnum), nsnr);
                                nbr_count++;
                            }
                        }
                    } else {
                        pb_skip(&np, nw);
                    }
                }
                if (nbr_count == 0)
                    snprintf(re->payload_preview, sizeof(re->payload_preview), "Neighbors: (none)");
            } else if (portnum == PORT_STOREFORWARD && payload && payload_len > 0) {
                int rr = 0, period = 0, secondary = 0;
                int hist_msgs = 0, hist_window = 0;
                int stat_total = 0, stat_saved = 0, stat_max = 0, stat_uptime = 0;
                int stat_reqs = 0, stat_ret_max = 0, stat_ret_win = 0;
                bool has_heartbeat = false, has_history = false, has_stats = false;
                Pb sp; pb_init(&sp, payload, payload_len);
                int sf, sw2;
                while (pb_tag(&sp, &sf, &sw2)) {
                    switch (sf) {
                    case 1: rr = (int)pb_varint(&sp); break;
                    case 2: { /* stats */
                        has_stats = true;
                        const uint8_t *sd; int sl;
                        if (pb_bytes(&sp, &sd, &sl)) {
                            Pb st; pb_init(&st, sd, sl);
                            int tf, tw3;
                            while (pb_tag(&st, &tf, &tw3)) {
                                switch (tf) {
                                case 1: stat_total  = (int)pb_varint(&st); break;
                                case 2: stat_saved  = (int)pb_varint(&st); break;
                                case 3: stat_max    = (int)pb_varint(&st); break;
                                case 4: stat_uptime = (int)pb_varint(&st); break;
                                case 5: stat_reqs   = (int)pb_varint(&st); break;
                                case 8: stat_ret_max= (int)pb_varint(&st); break;
                                case 9: stat_ret_win= (int)pb_varint(&st); break;
                                default: pb_skip(&st, tw3); break;
                                }
                            }
                        }
                        break;
                    }
                    case 3: { /* history */
                        has_history = true;
                        const uint8_t *hd; int hl;
                        if (pb_bytes(&sp, &hd, &hl)) {
                            Pb hp; pb_init(&hp, hd, hl);
                            int hf, hw2;
                            while (pb_tag(&hp, &hf, &hw2)) {
                                switch (hf) {
                                case 1: hist_msgs   = (int)pb_varint(&hp); break;
                                case 2: hist_window = (int)pb_varint(&hp); break;
                                default: pb_skip(&hp, hw2); break;
                                }
                            }
                        }
                        break;
                    }
                    case 4: { /* heartbeat */
                        has_heartbeat = true;
                        const uint8_t *hd; int hl;
                        if (pb_bytes(&sp, &hd, &hl)) {
                            Pb hp; pb_init(&hp, hd, hl);
                            int hf, hw2;
                            while (pb_tag(&hp, &hf, &hw2)) {
                                switch (hf) {
                                case 1: period    = (int)pb_varint(&hp); break;
                                case 2: secondary = (int)pb_varint(&hp); break;
                                default: pb_skip(&hp, hw2); break;
                                }
                            }
                        }
                        break;
                    }
                    default: pb_skip(&sp, sw2); break;
                    }
                }
                const char *rr_name = "?";
                switch (rr) {
                    case 0: rr_name = "UNSET"; break;
                    case 1: rr_name = "ROUTER_ERROR"; break;
                    case 2: rr_name = "ROUTER_HEARTBEAT"; break;
                    case 3: rr_name = "ROUTER_PING"; break;
                    case 4: rr_name = "ROUTER_PONG"; break;
                    case 5: rr_name = "ROUTER_BUSY"; break;
                    case 6: rr_name = "ROUTER_HISTORY"; break;
                    case 7: rr_name = "ROUTER_STATS"; break;
                    case 8: rr_name = "ROUTER_TEXT_DIRECT"; break;
                    case 9: rr_name = "CLIENT_HISTORY"; break;
                    case 10: rr_name = "CLIENT_STATS"; break;
                    case 11: rr_name = "CLIENT_PING"; break;
                }
                int off = snprintf(re->payload_preview, sizeof(re->payload_preview),
                    "Store & Forward: %s", rr_name);
                if (has_heartbeat)
                    off += snprintf(re->payload_preview + off, sizeof(re->payload_preview) - off,
                        "\nHeartbeat period: %ds (%dm)", period, period / 60);
                if (has_stats)
                    off += snprintf(re->payload_preview + off, sizeof(re->payload_preview) - off,
                        "\nMsgs: %d/%d saved  Max: %d\nRequests: %d  Uptime: %ds"
                        "\nReturn max: %d  Window: %d",
                        stat_saved, stat_total, stat_max, stat_reqs, stat_uptime,
                        stat_ret_max, stat_ret_win);
                if (has_history)
                    snprintf(re->payload_preview + off, sizeof(re->payload_preview) - off,
                        "\nHistory: %d msgs  Window: %ds", hist_msgs, hist_window);
                (void)secondary;
            } else if (portnum == PORT_TRACEROUTE && payload && payload_len > 0) {
                int off = snprintf(re->payload_preview, sizeof(re->payload_preview), "Traceroute:");
                Pb tp; pb_init(&tp, payload, payload_len);
                int tf, tw2;
                while (pb_tag(&tp, &tf, &tw2)) {
                    if ((tf == 1 || tf == 3) && tw2 == PB_32BIT) {
                        /* route (field 1) or route_back (field 3) — repeated fixed32 node nums */
                        uint32_t hop = pb_fixed32(&tp);
                        if (off < (int)sizeof(re->payload_preview) - 40)
                            off += snprintf(re->payload_preview + off,
                                sizeof(re->payload_preview) - off,
                                "\n  %s %s", tf == 1 ? "->" : "<-", node_name(a, hop));
                    } else {
                        pb_skip(&tp, tw2);
                    }
                }
            } else if (payload && payload_len > 0) {
                /* unknown type: hex dump fallback */
                int off = 0;
                int maxbytes = payload_len < 40 ? payload_len : 40;
                off += snprintf(re->payload_preview + off,
                                sizeof(re->payload_preview) - off,
                                "[%s] ", portnum_name(portnum));
                for (int b = 0; b < maxbytes && off < (int)sizeof(re->payload_preview) - 4; b++)
                    off += snprintf(re->payload_preview + off,
                                    sizeof(re->payload_preview) - off,
                                    "%02X ", payload[b]);
                if (payload_len > 40)
                    snprintf(re->payload_preview + off,
                             sizeof(re->payload_preview) - off, "...");
            } else {
                snprintf(re->payload_preview, sizeof(re->payload_preview),
                         "[%s] (no payload)", portnum_name(portnum));
            }
        }
    }

    /* update sender node */
    MeshNode *sender = node_get(a, from);
    if (sender) {
        if (rx_time) sender->last_heard = rx_time;
        if (snr != 0) sender->snr = snr;
        if (rssi != 0) sender->rssi = rssi;
        if (hop_start > 0)
            sender->hops_away = hop_start - hop_limit;
        sig_push(a, from, rx_time, snr, rssi);
    }

    switch (portnum) {
    case PORT_TEXT_MESSAGE: {
        if (!payload || !payload_len) break;
        /* dedup: skip if same sender+time+text already exists (e.g. from history) */
        { char tmp[512];
          int cp2 = payload_len < (int)sizeof(tmp)-1 ? payload_len : (int)sizeof(tmp)-1;
          memcpy(tmp, payload, cp2); tmp[cp2] = '\0';
          if (msg_is_dup(a, from, rx_time, tmp)) break;
        }
        if (a->msg_count >= MAX_MESSAGES) {
            memmove(&a->msgs[0], &a->msgs[1], (MAX_MESSAGES-1)*sizeof(MeshMessage));
            a->msg_count = MAX_MESSAGES - 1;
        }
        MeshMessage *m = &a->msgs[a->msg_count++];
        memset(m, 0, sizeof(*m));
        m->from_num  = from;
        m->to_num    = to;
        m->rx_time   = rx_time;
        m->snr       = snr;
        m->rssi      = rssi;
        m->hop_limit = hop_limit;
        m->hop_start = hop_start;
        m->portnum   = portnum;
        m->channel   = channel;
        m->is_dm     = (to != 0xFFFFFFFF);
        int cp = payload_len < (int)sizeof(m->text)-1 ? payload_len : (int)sizeof(m->text)-1;
        memcpy(m->text, payload, cp);
        m->text[cp] = '\0';
        a->msg_scroll = 1;
        /* BBS: handle commands from other nodes (not our own echoes) */
        if (from != a->my_node_num)
            bbs_handle_message(a, from, m->text, channel);
        break;
    }
    case PORT_NODEINFO: {
        if (!payload || !payload_len) break;
        MeshNode *n = node_get(a, from);
        if (n) { Pb s; pb_init(&s, payload, payload_len); dec_user(&s, n); }
        break;
    }
    case PORT_POSITION: {
        if (!payload || !payload_len) break;
        MeshNode *n = node_get(a, from);
        if (n) { Pb s; pb_init(&s, payload, payload_len); dec_position(&s, n); }
        break;
    }
    case PORT_TELEMETRY: {
        if (!payload || !payload_len) break;
        MeshNode *n = node_get(a, from);
        if (!n) break;
        Pb s; pb_init(&s, payload, payload_len);
        int f2, w2;
        while (pb_tag(&s, &f2, &w2)) {
            if (f2 == 2 && w2 == PB_LEN) {
                const uint8_t *dd; int dl;
                if (pb_bytes(&s, &dd, &dl)) {
                    Pb dm; pb_init(&dm, dd, dl);
                    dec_devmetrics(a, &dm, n, rx_time);
                }
            } else pb_skip(&s, w2);
        }
        /* update telemetry request status if this is the node we asked */
        if (from == a->telem_req_node && a->telem_status[0]) {
            snprintf(a->telem_status, sizeof(a->telem_status),
                     "Received telemetry from %s: Batt %d%% %.2fV",
                     n->long_name, n->battery_level, n->voltage);
        }
        break;
    }
    case PORT_ADMIN: {
        if (!payload || !payload_len) break;
        /* AdminMessage response — look for get_device_metadata_response (field 10) */
        Pb ap; pb_init(&ap, payload, payload_len);
        int af, aw;
        while (pb_tag(&ap, &af, &aw)) {
            if (af == 13 && aw == PB_LEN) {
                /* DeviceMetadata sub-message */
                const uint8_t *md; int ml;
                if (pb_bytes(&ap, &md, &ml)) {
                    Pb dm; pb_init(&dm, md, ml);
                    int df, dw;
                    while (pb_tag(&dm, &df, &dw)) {
                        switch (df) {
                        case 1: pb_string(&dm, a->fw_version, sizeof(a->fw_version)); break;
                        case 2: a->meta_device_state_version = (uint32_t)pb_varint(&dm); break;
                        case 3: a->meta_can_shutdown = pb_varint(&dm) != 0; break;
                        case 4: a->meta_has_wifi = pb_varint(&dm) != 0; break;
                        case 5: a->meta_has_bluetooth = pb_varint(&dm) != 0; break;
                        case 6: a->meta_has_ethernet = pb_varint(&dm) != 0; break;
                        case 7: a->meta_role = (int)pb_varint(&dm); break;
                        case 8: a->meta_position_flags = (uint32_t)pb_varint(&dm); break;
                        case 9: a->meta_hw_model = (int)pb_varint(&dm); break;
                        case 10: a->meta_has_remote_hardware = pb_varint(&dm) != 0; break;
                        case 11: a->meta_has_pkc = pb_varint(&dm) != 0; break;
                        case 12: a->meta_excluded_modules = (uint32_t)pb_varint(&dm); break;
                        default: pb_skip(&dm, dw); break;
                        }
                    }
                    a->has_device_metadata = true;
                }
            } else {
                pb_skip(&ap, aw);
            }
        }
        break;
    }
    }
}

static void handle_from_radio(App *a, const uint8_t *data, int len) {
    Pb p; pb_init(&p, data, len);
    int f, w;
    while (pb_tag(&p, &f, &w)) {
        switch (f) {
        case 2: { /* packet */
            const uint8_t *d; int l;
            if (pb_bytes(&p, &d, &l)) { Pb s; pb_init(&s, d, l); dec_packet(a, &s); }
            break;
        }
        case 3: { /* my_info (MyNodeInfo) */
            const uint8_t *d; int l;
            if (pb_bytes(&p, &d, &l)) {
                Pb s; pb_init(&s, d, l);
                int f2, w2;
                while (pb_tag(&s, &f2, &w2)) {
                    switch (f2) {
                    case 1:  a->my_node_num = (uint32_t)pb_varint(&s); break;
                    case 8:  a->reboot_count = (uint32_t)pb_varint(&s); break;
                    case 11: a->min_app_version = (uint32_t)pb_varint(&s); break;
                    case 12: pb_skip(&s, w2); break; /* device_id (bytes), skip */
                    case 13: pb_string(&s, a->pio_env, sizeof(a->pio_env)); break;
                    case 14: a->firmware_edition = (int)pb_varint(&s); break;
                    case 15: a->nodedb_count = (uint32_t)pb_varint(&s); break;
                    default: pb_skip(&s, w2); break;
                    }
                }
            }
            break;
        }
        case 4: { /* node_info */
            const uint8_t *d; int l;
            if (pb_bytes(&p, &d, &l)) { Pb s; pb_init(&s, d, l); dec_nodeinfo(a, &s); }
            break;
        }
        case 5: { /* config */
            const uint8_t *d; int l;
            if (pb_bytes(&p, &d, &l)) {
                Pb cfg; pb_init(&cfg, d, l);
                int cf, cw;
                while (pb_tag(&cfg, &cf, &cw)) {
                    if (cf == 1 && cw == PB_LEN) { /* device config */
                        const uint8_t *dd; int dl;
                        if (pb_bytes(&cfg, &dd, &dl)) {
                            Pb dev; pb_init(&dev, dd, dl);
                            int df, dw;
                            while (pb_tag(&dev, &df, &dw)) {
                                switch (df) {
                                case 1:  a->dev_role = (int)pb_varint(&dev); break;
                                case 6:  a->dev_rebroadcast_mode = (int)pb_varint(&dev); break;
                                case 7:  a->dev_node_info_broadcast_secs = (uint32_t)pb_varint(&dev); break;
                                case 8:  a->dev_double_tap_as_button_press = pb_varint(&dev) != 0; break;
                                case 10: a->dev_led_heartbeat_disabled = pb_varint(&dev) != 0; break;
                                case 13: a->dev_buzzer_mode = (int)pb_varint(&dev); break;
                                default: pb_skip(&dev, dw); break;
                                }
                            }
                        }
                    } else if (cf == 6 && cw == PB_LEN) { /* lora config */
                        const uint8_t *ld; int ll;
                        if (pb_bytes(&cfg, &ld, &ll)) {
                            Pb lora; pb_init(&lora, ld, ll);
                            int lf, lw;
                            while (pb_tag(&lora, &lf, &lw)) {
                                switch (lf) {
                                case 2:  a->lora_preset   = (int)pb_varint(&lora); break;
                                case 3:  a->lora_bw       = (uint32_t)pb_varint(&lora); break;
                                case 4:  a->lora_sf       = (uint32_t)pb_varint(&lora); break;
                                case 5:  a->lora_cr       = (uint32_t)pb_varint(&lora); break;
                                case 7:  a->lora_region   = (int)pb_varint(&lora); break;
                                case 8:  a->lora_hop_limit= (int)pb_varint(&lora); break;
                                case 9:  a->lora_tx_enabled = pb_varint(&lora) != 0; break;
                                case 10: a->lora_tx_power = (int)(int32_t)(int64_t)pb_varint(&lora); break;
                                case 11: a->lora_freq_slot   = (int)pb_varint(&lora); break;
                                case 12: a->lora_override_duty_cycle = pb_varint(&lora) != 0; break;
                                case 13: a->lora_sx126x_rx_boosted_gain = pb_varint(&lora) != 0; break;
                                case 14: { uint32_t v = pb_fixed32(&lora); float f; memcpy(&f, &v, 4); a->lora_override_frequency = f; break; }
                                case 15: a->lora_pa_fan_disabled = pb_varint(&lora) != 0; break;
                                case 104: a->lora_ignore_mqtt = pb_varint(&lora) != 0; break;
                                case 105: a->lora_ok_to_mqtt  = pb_varint(&lora) != 0; break;
                                default: pb_skip(&lora, lw); break;
                                }
                            }
                        }
                    } else if (cf == 7 && cw == PB_LEN) { /* bluetooth config */
                        const uint8_t *bd; int bl;
                        if (pb_bytes(&cfg, &bd, &bl)) {
                            Pb bt; pb_init(&bt, bd, bl);
                            int bf, bw;
                            while (pb_tag(&bt, &bf, &bw)) {
                                switch (bf) {
                                case 1: a->bt_enabled = pb_varint(&bt) != 0; break;
                                case 2: a->bt_mode    = (int)pb_varint(&bt); break;
                                case 3: a->bt_pin     = (uint32_t)pb_varint(&bt); break;
                                default: pb_skip(&bt, bw); break;
                                }
                            }
                        }
                    } else if (cf == 8 && cw == PB_LEN) { /* security config */
                        const uint8_t *sd; int sl;
                        if (pb_bytes(&cfg, &sd, &sl)) {
                            Pb sec; pb_init(&sec, sd, sl);
                            int sf2, sw2;
                            a->admin_key_count = 0;
                            while (pb_tag(&sec, &sf2, &sw2)) {
                                switch (sf2) {
                                case 1: { const uint8_t *kd; int kl;
                                          if (pb_bytes(&sec, &kd, &kl) && kl == 32) {
                                              memcpy(a->my_public_key, kd, 32);
                                              a->has_my_pubkey = true;
                                          }
                                          break; }
                                case 2: { const uint8_t *kd; int kl;
                                          if (pb_bytes(&sec, &kd, &kl) && kl == 32) {
                                              memcpy(a->my_private_key, kd, 32);
                                              a->has_my_privkey = true;
                                          }
                                          break; }
                                case 3: { const uint8_t *kd; int kl;
                                          if (pb_bytes(&sec, &kd, &kl) && kl == 32 &&
                                              a->admin_key_count < 4) {
                                              memcpy(a->admin_keys[a->admin_key_count], kd, 32);
                                              a->admin_key_count++;
                                          }
                                          break; }
                                case 4: a->sec_serial_enabled = pb_varint(&sec) != 0; break;
                                case 5: a->sec_is_managed = pb_varint(&sec) != 0; break;
                                case 6: a->sec_debug_log_api_enabled = pb_varint(&sec) != 0; break;
                                case 8: a->admin_channel_enabled = pb_varint(&sec) != 0; break;
                                default: pb_skip(&sec, sw2); break;
                                }
                            }
                        }
                    } else pb_skip(&cfg, cw);
                }
            }
            break;
        }
        case 7: { /* config_complete_id */
            uint32_t cid = (uint32_t)pb_varint(&p);
            if (cid == a->config_id) {
                uint32_t now = get_ticks();
                bool first_connect = (a->state == ST_CONNECTING);
                a->state = ST_CONNECTED;
                a->hb_time = now;
                a->refresh_time = now;
                a->refreshing = false;
                if (first_connect) {
                    history_load(a);
                    sig_load(a);
                    send_admin_get_metadata(a);
                }
                fprintf(stderr, "received: device role=%s rebroadcast=%s node_info_secs=%u buzzer=%s\n",
                        device_role_name(a->dev_role),
                        rebroadcast_mode_name(a->dev_rebroadcast_mode),
                        a->dev_node_info_broadcast_secs,
                        buzzer_mode_name(a->dev_buzzer_mode));
                fprintf(stderr, "received: lora preset=%s region=%s hop=%d tx_power=%d tx_en=%d freq_slot=%d rx_boost=%d\n",
                        modem_preset_name(a->lora_preset),
                        region_name(a->lora_region),
                        a->lora_hop_limit, a->lora_tx_power,
                        a->lora_tx_enabled, a->lora_freq_slot,
                        a->lora_sx126x_rx_boosted_gain);
                fprintf(stderr, "received: bluetooth enabled=%d mode=%s pin=%u\n",
                        a->bt_enabled, bt_mode_name(a->bt_mode), a->bt_pin);
                fprintf(stderr, "received: security serial_en=%d admin_ch=%d is_managed=%d debug_log=%d\n",
                        a->sec_serial_enabled, a->admin_channel_enabled,
                        a->sec_is_managed, a->sec_debug_log_api_enabled);
                { const char *my_name = node_name(a, a->my_node_num);
                  snprintf(a->status, sizeof(a->status),
                           "%s | %d nodes | %s %s",
                           my_name, a->node_count,
                           modem_preset_name(a->lora_preset),
                           region_name(a->lora_region)); }
            }
            break;
        }
        case 10: { /* channel */
            const uint8_t *d; int l;
            if (pb_bytes(&p, &d, &l)) {
                int idx = -1, role = 0;
                char name[32] = "";
                Pb ch; pb_init(&ch, d, l);
                int cf, cw;
                while (pb_tag(&ch, &cf, &cw)) {
                    switch (cf) {
                    case 1: idx = (int)(int32_t)(int64_t)pb_varint(&ch); break;
                    case 2: { /* settings */
                        const uint8_t *sd; int sl;
                        if (pb_bytes(&ch, &sd, &sl)) {
                            Pb s; pb_init(&s, sd, sl);
                            int sf2, sw2;
                            while (pb_tag(&s, &sf2, &sw2)) {
                                if (sf2 == 3) pb_string(&s, name, sizeof(name));
                                else pb_skip(&s, sw2);
                            }
                        }
                        break;
                    }
                    case 3: role = (int)pb_varint(&ch); break;
                    default: pb_skip(&ch, cw); break;
                    }
                }
                if (idx >= 0 && idx < 8 && role > 0) {
                    a->channels[idx].index = idx;
                    a->channels[idx].role = role;
                    if (name[0])
                        snprintf(a->channels[idx].name, 32, "%s", name);
                    else if (role == 1)
                        strcpy(a->channels[idx].name, "Primary");
                    else
                        snprintf(a->channels[idx].name, 31, "Channel %d", idx);
                    if (idx >= a->chan_count) a->chan_count = idx + 1;
                }
            }
            break;
        }
        case 13: { /* metadata (DeviceMetadata) */
            const uint8_t *d; int l;
            if (pb_bytes(&p, &d, &l)) {
                Pb s; pb_init(&s, d, l);
                int f2, w2;
                while (pb_tag(&s, &f2, &w2)) {
                    switch (f2) {
                    case 1: pb_string(&s, a->fw_version, sizeof(a->fw_version)); break;
                    case 2: a->meta_device_state_version = (uint32_t)pb_varint(&s); break;
                    case 3: a->meta_can_shutdown = pb_varint(&s) != 0; break;
                    case 4: a->meta_has_wifi = pb_varint(&s) != 0; break;
                    case 5: a->meta_has_bluetooth = pb_varint(&s) != 0; break;
                    case 6: a->meta_has_ethernet = pb_varint(&s) != 0; break;
                    case 7: a->meta_role = (int)pb_varint(&s); break;
                    case 8: a->meta_position_flags = (uint32_t)pb_varint(&s); break;
                    case 9: a->meta_hw_model = (int)pb_varint(&s); break;
                    case 10: a->meta_has_remote_hardware = pb_varint(&s) != 0; break;
                    case 11: a->meta_has_pkc = pb_varint(&s) != 0; break;
                    case 12: a->meta_excluded_modules = (uint32_t)pb_varint(&s); break;
                    default: pb_skip(&s, w2); break;
                    }
                }
                a->has_device_metadata = true;
            }
            break;
        }
        default:
            pb_skip(&p, w);
            break;
        }
    }
}

/* ================================================================
 * Serial Port
 * ================================================================ */

static int serial_open(const char *dev) {
    int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) return -1;

    struct termios tty;
    if (tcgetattr(fd, &tty) != 0) { close(fd); return -1; }
    cfmakeraw(&tty);
    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);
    tty.c_cflag |= CREAD | CLOCAL;
    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 0;
    if (tcsetattr(fd, TCSANOW, &tty) != 0) { close(fd); return -1; }
    tcflush(fd, TCIOFLUSH);
    return fd;
}

static void serial_frame(int fd, const uint8_t *data, int len) {
    uint8_t hdr[4] = { SERIAL_START1, SERIAL_START2,
                       (uint8_t)(len >> 8), (uint8_t)(len & 0xFF) };
    (void)write(fd, hdr, 4);
    if (len > 0 && data) (void)write(fd, data, len);
}

static void serial_want_config(int fd, uint32_t cid) {
    uint8_t buf[16]; int n = 0;
    n += pb_enc_tag(buf+n, 3, PB_VARINT);
    n += pb_enc_varint(buf+n, cid);
    serial_frame(fd, buf, n);
}

static void serial_heartbeat(int fd) {
    uint8_t buf[4]; int n = 0;
    n += pb_enc_tag(buf+n, 7, PB_LEN);
    buf[n++] = 0;
    serial_frame(fd, buf, n);
}

/* ================================================================
 * Admin Config Sending
 * ================================================================ */

static void send_admin(App *a, PbBuf *admin_msg) {
    /* Data: portnum=ADMIN_APP(6), payload=admin_msg, want_response=true */
    PbBuf data;
    pbb_init(&data);
    pbb_varint(&data, 1, PORT_ADMIN);
    pbb_sub(&data, 2, admin_msg);
    pbb_varint(&data, 3, 1);

    /* MeshPacket: to=self, decoded=data, id=random, hop_limit */
    PbBuf pkt;
    pbb_init(&pkt);
    pbb_fixed32(&pkt, 2, a->my_node_num);
    pbb_sub(&pkt, 4, &data);
    uint32_t pkt_id = (uint32_t)(get_ticks() * 1000u + (unsigned)rand());
    pbb_fixed32(&pkt, 6, pkt_id);
    pbb_varint(&pkt, 9, (uint64_t)a->lora_hop_limit);

    /* ToRadio: packet=pkt */
    PbBuf toradio;
    pbb_init(&toradio);
    pbb_sub(&toradio, 1, &pkt);

    if (toradio.overflow) return;
    serial_frame(a->serial_fd, toradio.d, toradio.len);
}

static void send_admin_get_metadata(App *a) {
    if (a->serial_fd < 0) return;
    PbBuf admin;
    pbb_init(&admin);
    pbb_varint(&admin, 12, 1);  /* get_device_metadata_request = true */
    send_admin(a, &admin);
}

/* hex helpers */
static void key_to_hex(const uint8_t *key, char *hex, int keylen) {
    for (int i = 0; i < keylen; i++)
        sprintf(hex + i * 2, "%02x", key[i]);
    hex[keylen * 2] = '\0';
}

static bool hex_to_key(const char *hex, uint8_t *key, int keylen) {
    int hlen = (int)strlen(hex);
    if (hlen != keylen * 2) return false;
    for (int i = 0; i < keylen; i++) {
        unsigned int b;
        if (sscanf(hex + i * 2, "%2x", &b) != 1) return false;
        key[i] = (uint8_t)b;
    }
    return true;
}

static void send_text_message(App *a, const char *text, uint32_t dest, int channel) {
    if (a->serial_fd < 0 || !text || !text[0]) return;
    int tlen = (int)strlen(text);

    /* Data: portnum=TEXT_MESSAGE(1), payload=text bytes */
    PbBuf data;
    pbb_init(&data);
    pbb_varint(&data, 1, PORT_TEXT_MESSAGE);
    pbb_bytes(&data, 2, (const uint8_t *)text, tlen);

    /* MeshPacket: to=dest, decoded=data, id=rand, hop_limit, channel */
    PbBuf pkt;
    pbb_init(&pkt);
    pbb_fixed32(&pkt, 2, dest);
    if (channel > 0)
        pbb_varint(&pkt, 3, (uint64_t)channel);   /* channel */
    pbb_sub(&pkt, 4, &data);                       /* decoded */
    uint32_t pkt_id = (uint32_t)(get_ticks() * 1000u + (unsigned)rand());
    pbb_fixed32(&pkt, 6, pkt_id);                  /* id */
    pbb_varint(&pkt, 9, (uint64_t)a->lora_hop_limit); /* hop_limit */
    if (dest != 0xFFFFFFFF)
        pbb_varint(&pkt, 10, 1);                   /* want_ack for DMs */
    pbb_varint(&pkt, 11, 70);                      /* priority = RELIABLE */

    /* ToRadio: packet=pkt */
    PbBuf toradio;
    pbb_init(&toradio);
    pbb_sub(&toradio, 1, &pkt);

    if (toradio.overflow) return;
    serial_frame(a->serial_fd, toradio.d, toradio.len);

    /* add to local message list */
    if (a->msg_count >= MAX_MESSAGES) {
        memmove(&a->msgs[0], &a->msgs[1], (MAX_MESSAGES-1)*sizeof(MeshMessage));
        a->msg_count = MAX_MESSAGES - 1;
    }
    MeshMessage *m = &a->msgs[a->msg_count++];
    memset(m, 0, sizeof(*m));
    m->from_num  = a->my_node_num;
    m->to_num    = dest;
    m->rx_time   = (uint32_t)time(NULL);
    m->hop_limit = a->lora_hop_limit;
    m->hop_start = a->lora_hop_limit;
    m->portnum   = PORT_TEXT_MESSAGE;
    m->channel   = channel;
    m->is_dm     = (dest != 0xFFFFFFFF);
    int cp = tlen < (int)sizeof(m->text)-1 ? tlen : (int)sizeof(m->text)-1;
    memcpy(m->text, text, cp);
    m->text[cp] = '\0';
    a->msg_scroll = 1;
}

/* ================================================================
 * BBS (Bulletin Board System)
 * ================================================================ */

static void bbs_save(App *a) {
    if (!a->bbs_file[0]) return;
    char tmp[280];
    snprintf(tmp, sizeof(tmp), "%s.tmp", a->bbs_file);
    FILE *f = fopen(tmp, "w");
    if (!f) return;
    for (int i = 0; i < a->bbs_count; i++) {
        /* format: timestamp\tauthor\tnode_num\tchannel\ttext\n */
        fprintf(f, "%u\t%s\t%u\t%d\t%s\n", a->bbs_posts[i].time,
                a->bbs_posts[i].author, a->bbs_posts[i].node_num,
                a->bbs_posts[i].channel, a->bbs_posts[i].text);
    }
    fclose(f);
    rename(tmp, a->bbs_file);
}

static void bbs_load(App *a) {
    if (!a->bbs_file[0]) return;
    FILE *f = fopen(a->bbs_file, "r");
    if (!f) return;
    a->bbs_count = 0;
    char line[512];
    while (fgets(line, sizeof(line), f) && a->bbs_count < BBS_MAX_POSTS) {
        int ll = (int)strlen(line);
        if (ll > 0 && line[ll-1] == '\n') line[--ll] = '\0';
        /* parse: timestamp\tauthor\tnode_num\tchannel\ttext
           (backwards compat: old format has timestamp\tauthor\ttext) */
        char *t1 = strchr(line, '\t');
        if (!t1) continue;
        *t1++ = '\0';
        char *t2 = strchr(t1, '\t');
        if (!t2) continue;
        *t2++ = '\0';
        int idx = a->bbs_count++;
        a->bbs_posts[idx].time = (uint32_t)strtoul(line, NULL, 10);
        snprintf(a->bbs_posts[idx].author, BBS_AUTHOR_LEN, "%s", t1);
        /* try to parse node_num\tchannel\ttext, fallback to old format */
        char *t3 = strchr(t2, '\t');
        if (t3) {
            *t3++ = '\0';
            a->bbs_posts[idx].node_num = (uint32_t)strtoul(t2, NULL, 10);
            char *t4 = strchr(t3, '\t');
            if (t4) {
                *t4++ = '\0';
                a->bbs_posts[idx].channel = atoi(t3);
                snprintf(a->bbs_posts[idx].text, BBS_POST_LEN, "%s", t4);
            } else {
                a->bbs_posts[idx].channel = atoi(t3);
                a->bbs_posts[idx].text[0] = '\0';
            }
        } else {
            /* old format: no node_num/channel fields */
            snprintf(a->bbs_posts[idx].text, BBS_POST_LEN, "%s", t2);
            a->bbs_posts[idx].node_num = 0;
            a->bbs_posts[idx].channel = 0;
        }
    }
    fclose(f);
    fprintf(stderr, "bbs: loaded %d posts from %s\n", a->bbs_count, a->bbs_file);
}

static const char *bbs_cmd_defaults[BBS_CMD_COUNT] = {
    "!help", "!time", "!list", "!read", "!post", "!menu"
};
static const char *bbs_cmd_labels[BBS_CMD_COUNT] = {
    "Help", "Time", "List", "Read", "Post", "Menu"
};

static void bbs_cmd_init(App *a) {
    for (int i = 0; i < BBS_CMD_COUNT; i++) {
        snprintf(a->bbs_cmd[i], BBS_CMD_LEN, "%s", bbs_cmd_defaults[i]);
        a->bbs_cmd_len[i] = (int)strlen(a->bbs_cmd[i]);
    }
}

static void bbs_cmd_save(App *a) {
    if (!a->bbs_cmd_file[0]) return;
    FILE *f = fopen(a->bbs_cmd_file, "w");
    if (!f) return;
    for (int i = 0; i < BBS_CMD_COUNT; i++)
        fprintf(f, "%s\n", a->bbs_cmd[i]);
    fclose(f);
}

static void bbs_cmd_load(App *a) {
    bbs_cmd_init(a);  /* set defaults first */
    if (!a->bbs_cmd_file[0]) return;
    FILE *f = fopen(a->bbs_cmd_file, "r");
    if (!f) return;
    char line[BBS_CMD_LEN + 4];
    for (int i = 0; i < BBS_CMD_COUNT && fgets(line, sizeof(line), f); i++) {
        int ll = (int)strlen(line);
        if (ll > 0 && line[ll-1] == '\n') line[--ll] = '\0';
        if (ll > 0) {
            snprintf(a->bbs_cmd[i], BBS_CMD_LEN, "%s", line);
            a->bbs_cmd_len[i] = (int)strlen(a->bbs_cmd[i]);
        }
    }
    fclose(f);
}

static void bbs_add_post_ex(App *a, const char *author, const char *text,
                           uint32_t node_num, int channel) {
    if (a->bbs_count >= BBS_MAX_POSTS) {
        memmove(&a->bbs_posts[0], &a->bbs_posts[1],
                (BBS_MAX_POSTS - 1) * sizeof(a->bbs_posts[0]));
        a->bbs_count = BBS_MAX_POSTS - 1;
    }
    int idx = a->bbs_count++;
    a->bbs_posts[idx].time = (uint32_t)time(NULL);
    snprintf(a->bbs_posts[idx].author, BBS_AUTHOR_LEN, "%s", author);
    snprintf(a->bbs_posts[idx].text, BBS_POST_LEN, "%s", text);
    a->bbs_posts[idx].node_num = node_num;
    a->bbs_posts[idx].channel = channel;
    bbs_save(a);
}

static void bbs_add_post(App *a, const char *author, const char *text) {
    bbs_add_post_ex(a, author, text, a->my_node_num, 0);
}

static void bbs_delete_post(App *a, int idx) {
    if (idx < 0 || idx >= a->bbs_count) return;
    memmove(&a->bbs_posts[idx], &a->bbs_posts[idx+1],
            (a->bbs_count - idx - 1) * sizeof(a->bbs_posts[0]));
    a->bbs_count--;
    bbs_save(a);
}

/* Handle incoming BBS commands. Returns true if message was a BBS command. */
static void bbs_log_visitor(App *a, uint32_t from, const char *cmd, int channel) {
    /* update existing visitor entry or add new one */
    for (int i = 0; i < a->bbs_visitor_count; i++) {
        if (a->bbs_visitors[i].node_num == from) {
            a->bbs_visitors[i].last_time = (uint32_t)time(NULL);
            snprintf(a->bbs_visitors[i].last_cmd, sizeof(a->bbs_visitors[i].last_cmd), "%s", cmd);
            a->bbs_visitors[i].channel = channel;
            /* move to front (most recent) */
            if (i > 0) {
                typeof(a->bbs_visitors[0]) tmp = a->bbs_visitors[i];
                memmove(&a->bbs_visitors[1], &a->bbs_visitors[0], i * sizeof(a->bbs_visitors[0]));
                a->bbs_visitors[0] = tmp;
            }
            return;
        }
    }
    /* new visitor — insert at front */
    if (a->bbs_visitor_count >= BBS_MAX_VISITORS)
        a->bbs_visitor_count = BBS_MAX_VISITORS - 1;
    memmove(&a->bbs_visitors[1], &a->bbs_visitors[0],
            a->bbs_visitor_count * sizeof(a->bbs_visitors[0]));
    a->bbs_visitor_count++;
    a->bbs_visitors[0].node_num = from;
    a->bbs_visitors[0].last_time = (uint32_t)time(NULL);
    snprintf(a->bbs_visitors[0].last_cmd, sizeof(a->bbs_visitors[0].last_cmd), "%s", cmd);
    a->bbs_visitors[0].channel = channel;
}

/* match a command: exact match for no-arg cmds, prefix+space for arg cmds */
static bool bbs_cmd_match(const char *text, const char *cmd) {
    return strcasecmp(text, cmd) == 0;
}
static bool bbs_cmd_match_prefix(const char *text, const char *cmd) {
    int cl = (int)strlen(cmd);
    return strncasecmp(text, cmd, cl) == 0 && text[cl] == ' ';
}

static bool bbs_handle_message(App *a, uint32_t from, const char *text, int channel) {
    if (!a->bbs_enabled) return false;
    if (!text || !text[0]) return false;

    /* check if text starts with any known command prefix */
    bool is_cmd = false;
    for (int i = 0; i < BBS_CMD_COUNT; i++) {
        if (strncasecmp(text, a->bbs_cmd[i], strlen(a->bbs_cmd[i])) == 0) {
            is_cmd = true;
            break;
        }
    }
    /* also match "!bbs" always as a fallback */
    if (!is_cmd && strcasecmp(text, "!bbs") != 0)
        return false;

    /* log this visitor */
    bbs_log_visitor(a, from, text, channel);

    char reply[480];
    reply[0] = '\0';

    /* help / menu */
    if (bbs_cmd_match(text, a->bbs_cmd[0]) ||
        bbs_cmd_match(text, a->bbs_cmd[5]) ||
        strcasecmp(text, "!bbs") == 0) {
        snprintf(reply, sizeof(reply),
            "=== Rat Radio BBS ===\n"
            "%s MSG - Post a message\n"
            "%s - See all messages\n"
            "%s N - Read message #N\n"
            "%s - Current time\n"
            "%s - Show this menu",
            a->bbs_cmd[4], a->bbs_cmd[2], a->bbs_cmd[3],
            a->bbs_cmd[1], a->bbs_cmd[0]);
    }
    /* time */
    else if (bbs_cmd_match(text, a->bbs_cmd[1])) {
        time_t now = time(NULL);
        struct tm *tm = localtime(&now);
        if (tm)
            snprintf(reply, sizeof(reply),
                "%04d-%02d-%02d %02d:%02d:%02d",
                tm->tm_year+1900, tm->tm_mon+1, tm->tm_mday,
                tm->tm_hour, tm->tm_min, tm->tm_sec);
    }
    /* list */
    else if (bbs_cmd_match(text, a->bbs_cmd[2])) {
        if (a->bbs_count == 0) {
            snprintf(reply, sizeof(reply),
                "=== Rat Radio BBS ===\n"
                "No messages yet.\n"
                "Use %s MSG to post one!", a->bbs_cmd[4]);
        } else {
            int off = snprintf(reply, sizeof(reply),
                "=== Rat Radio BBS ===\n"
                "%d message(s):\n", a->bbs_count);
            int start = a->bbs_count > 8 ? a->bbs_count - 8 : 0;
            for (int i = start; i < a->bbs_count && off < (int)sizeof(reply) - 50; i++) {
                char preview[36];
                snprintf(preview, sizeof(preview), "%s", a->bbs_posts[i].text);
                off += snprintf(reply + off, sizeof(reply) - off,
                    "#%d %s: %s%s\n", i + 1, a->bbs_posts[i].author,
                    preview, strlen(a->bbs_posts[i].text) > 35 ? "..." : "");
            }
        }
    }
    /* read N */
    else if (bbs_cmd_match_prefix(text, a->bbs_cmd[3])) {
        int cl = (int)strlen(a->bbs_cmd[3]);
        int num = atoi(text + cl + 1);
        if (num < 1 || num > a->bbs_count) {
            snprintf(reply, sizeof(reply), "BBS: Invalid post #%d (1-%d)", num, a->bbs_count);
        } else {
            int idx = num - 1;
            time_t t = (time_t)a->bbs_posts[idx].time;
            struct tm *tm = localtime(&t);
            char ts[32] = "?";
            if (tm)
                snprintf(ts, sizeof(ts), "%04d-%02d-%02d %02d:%02d",
                    tm->tm_year+1900, tm->tm_mon+1, tm->tm_mday,
                    tm->tm_hour, tm->tm_min);
            snprintf(reply, sizeof(reply), "#%d [%s] %s:\n%s",
                num, ts, a->bbs_posts[idx].author, a->bbs_posts[idx].text);
        }
    }
    /* post MSG */
    else if (bbs_cmd_match_prefix(text, a->bbs_cmd[4])) {
        int cl = (int)strlen(a->bbs_cmd[4]);
        const char *msg = text + cl + 1;
        while (*msg == ' ') msg++;
        if (!*msg) {
            snprintf(reply, sizeof(reply), "BBS: Empty post. Usage: %s YOUR MESSAGE", a->bbs_cmd[4]);
        } else {
            /* rate limit: max 10 posts per hour per node */
            uint32_t cutoff = (uint32_t)time(NULL) - 3600;
            int recent = 0;
            for (int i = 0; i < a->bbs_count; i++) {
                if (a->bbs_posts[i].node_num == from && a->bbs_posts[i].time > cutoff)
                    recent++;
            }
            if (recent >= 10) {
                snprintf(reply, sizeof(reply), "BBS: Rate limit reached (max 10 posts/hour). Try again later.");
                fprintf(stderr, "bbs: rate limited !%08x (%d posts in last hour)\n", from, recent);
            } else {
                const char *author = node_name(a, from);
                bbs_add_post_ex(a, author, msg, from, channel);
                snprintf(reply, sizeof(reply), "BBS: Posted #%d by %s", a->bbs_count, author);
                fprintf(stderr, "bbs: new post #%d by %s: %.60s\n", a->bbs_count, author, msg);
            }
        }
    }
    else {
        return false;
    }

    if (reply[0]) {
        send_text_message(a, reply, from, channel);
        fprintf(stderr, "bbs: replied to !%08x: %.60s\n", from, reply);
    }
    return true;
}

static void send_admin_get_metrics(App *a, uint32_t dest) {
    if (a->serial_fd < 0 || !dest) return;

    /* AdminMessage: get_device_metrics_request = true (field 6, varint 1) */
    PbBuf admin;
    pbb_init(&admin);
    pbb_varint(&admin, 6, 1);

    /* Data: portnum=ADMIN(6), payload=admin, want_response=true(field 5) */
    PbBuf data;
    pbb_init(&data);
    pbb_varint(&data, 1, PORT_ADMIN);
    pbb_sub(&data, 2, &admin);
    pbb_varint(&data, 5, 1);  /* want_response */

    /* MeshPacket: to=dest, decoded=data */
    PbBuf pkt;
    pbb_init(&pkt);
    pbb_fixed32(&pkt, 2, dest);
    pbb_sub(&pkt, 4, &data);
    uint32_t pkt_id = (uint32_t)(get_ticks() * 1000u + (unsigned)rand());
    pbb_fixed32(&pkt, 6, pkt_id);
    pbb_varint(&pkt, 9, (uint64_t)a->lora_hop_limit);
    pbb_varint(&pkt, 10, 1);  /* want_ack */
    pbb_varint(&pkt, 11, 70); /* priority = RELIABLE */

    /* ToRadio: packet=pkt */
    PbBuf toradio;
    pbb_init(&toradio);
    pbb_sub(&toradio, 1, &pkt);

    if (toradio.overflow) return;
    serial_frame(a->serial_fd, toradio.d, toradio.len);
}

static void serial_read(App *a) {
    if (a->serial_fd < 0) return;
    int avail = RX_BUF_SIZE - a->rx_len;
    if (avail <= 0) return;
    int n = read(a->serial_fd, a->rx_buf + a->rx_len, avail);
    if (n > 0) {
        a->rx_len += n;
    } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        /* real error (EIO = USB unplug, ENXIO = device gone) */
        dlog(a, "serial: disconnected (%s)", strerror(errno));
        close(a->serial_fd);
        a->serial_fd = -1;
    }
}

static void serial_process(App *a) {
    int pos = 0;
    while (pos + 4 <= a->rx_len) {
        if (a->rx_buf[pos] == SERIAL_START1 && a->rx_buf[pos+1] == SERIAL_START2) {
            int flen = (a->rx_buf[pos+2] << 8) | a->rx_buf[pos+3];
            if (flen > FRAME_MAX) { pos += 2; continue; }
            if (pos + 4 + flen <= a->rx_len) {
                if (flen > 0) handle_from_radio(a, a->rx_buf + pos + 4, flen);
                pos += 4 + flen;
            } else break;
        } else pos++;
    }
    if (pos > 0) {
        memmove(a->rx_buf, a->rx_buf + pos, a->rx_len - pos);
        a->rx_len -= pos;
    }
}

/* ================================================================
 * Device Enumeration
 * ================================================================ */

/* Read a sysfs attribute, trim trailing newline. Returns false if unreadable. */
static bool sysfs_read(const char *path, char *buf, int bsz) {
    FILE *f = fopen(path, "r");
    if (!f) { buf[0] = '\0'; return false; }
    if (!fgets(buf, bsz, f)) { buf[0] = '\0'; fclose(f); return false; }
    fclose(f);
    int len = (int)strlen(buf);
    while (len > 0 && (buf[len-1] == '\n' || buf[len-1] == '\r')) buf[--len] = '\0';
    return len > 0;
}

/* Known Meshtastic-compatible USB VID/PID pairs */
static bool is_meshtastic_vid_pid(const char *vid, const char *pid) {
    /* CH343/CH9102 (Heltec V3, various ESP32 boards) */
    if (strcmp(vid, "1a86") == 0 && (strcmp(pid, "55d4") == 0 || strcmp(pid, "55d3") == 0))
        return true;
    /* CH340 (budget ESP32 boards) */
    if (strcmp(vid, "1a86") == 0 && strcmp(pid, "7523") == 0)
        return true;
    /* CP210x (T-Beam, T-Echo, RAK) */
    if (strcmp(vid, "10c4") == 0 && strcmp(pid, "ea60") == 0)
        return true;
    /* ESP32-S3 native USB CDC */
    if (strcmp(vid, "303a") == 0 && strcmp(pid, "1001") == 0)
        return true;
    /* nRF52840 direct USB (RAK4631, T114) */
    if (strcmp(vid, "239a") == 0) return true;
    /* SparkFun */
    if (strcmp(vid, "1b4f") == 0) return true;
    return false;
}

static void scan_devices(App *a) {
    a->dev_count = 0;
    DIR *d = opendir("/dev");
    if (!d) return;
    struct dirent *e;
    while ((e = readdir(d)) && a->dev_count < MAX_DEVICES) {
        if (strncmp(e->d_name, "ttyACM", 6) == 0 ||
            strncmp(e->d_name, "ttyUSB", 6) == 0) {
            int idx = a->dev_count;
            snprintf(a->devs[idx], 64, "/dev/%s", e->d_name);

            /* Read USB product string and VID/PID from sysfs */
            char syspath[256], vid[16] = "", pid[16] = "", product[64] = "";
            /* ttyACM: /sys/class/tty/ttyACMx/device/../idVendor
               ttyUSB: /sys/class/tty/ttyUSBx/device/../../idVendor */
            const char *up = (strncmp(e->d_name, "ttyACM", 6) == 0) ? "/.." : "/../..";
            snprintf(syspath, sizeof(syspath), "/sys/class/tty/%s/device%s/idVendor", e->d_name, up);
            sysfs_read(syspath, vid, sizeof(vid));
            snprintf(syspath, sizeof(syspath), "/sys/class/tty/%s/device%s/idProduct", e->d_name, up);
            sysfs_read(syspath, pid, sizeof(pid));
            snprintf(syspath, sizeof(syspath), "/sys/class/tty/%s/device%s/product", e->d_name, up);
            sysfs_read(syspath, product, sizeof(product));

            bool is_mesh = is_meshtastic_vid_pid(vid, pid);
            a->dev_is_mesh[idx] = is_mesh;

            char devpath[64];
            memcpy(devpath, a->devs[idx], sizeof(devpath));
            if (vid[0] && product[0])
                snprintf(a->dev_label[idx], sizeof(a->dev_label[idx]),
                         "%s  [%s %s:%s]%s",
                         devpath, product, vid, pid,
                         is_mesh ? " *Meshtastic*" : "");
            else if (vid[0])
                snprintf(a->dev_label[idx], sizeof(a->dev_label[idx]),
                         "%s  [%s:%s]%s",
                         devpath, vid, pid,
                         is_mesh ? " *Meshtastic*" : "");
            else
                snprintf(a->dev_label[idx], sizeof(a->dev_label[idx]),
                         "%s", devpath);

            a->dev_count++;
        }
    }
    closedir(d);
    /* sort: Meshtastic-identified devices first, then alphabetical */
    for (int i = 0; i < a->dev_count - 1; i++)
        for (int j = i+1; j < a->dev_count; j++) {
            bool swap = false;
            if (a->dev_is_mesh[j] && !a->dev_is_mesh[i])
                swap = true;
            else if (a->dev_is_mesh[i] == a->dev_is_mesh[j] &&
                     strcmp(a->devs[i], a->devs[j]) > 0)
                swap = true;
            if (swap) {
                char t[64]; strcpy(t, a->devs[i]);
                strcpy(a->devs[i], a->devs[j]); strcpy(a->devs[j], t);
                char tl[128]; strcpy(tl, a->dev_label[i]);
                strcpy(a->dev_label[i], a->dev_label[j]); strcpy(a->dev_label[j], tl);
                bool tm = a->dev_is_mesh[i];
                a->dev_is_mesh[i] = a->dev_is_mesh[j]; a->dev_is_mesh[j] = tm;
            }
        }
    /* auto-select first Meshtastic device */
    a->dev_sel = 0;
    for (int i = 0; i < a->dev_count; i++) {
        if (a->dev_is_mesh[i]) { a->dev_sel = i; break; }
    }
}

/* ================================================================
 * Sudo Elevation
 * ================================================================ */

static bool try_sudo_chmod(const char *pass, const char *dev) {
    int pfd[2];
    if (pipe(pfd) < 0) return false;
    pid_t pid = fork();
    if (pid < 0) { close(pfd[0]); close(pfd[1]); return false; }
    if (pid == 0) {
        close(pfd[1]);
        dup2(pfd[0], STDIN_FILENO);
        close(pfd[0]);
        execlp("sudo", "sudo", "-S", "chmod", "a+rw", dev, NULL);
        _exit(1);
    }
    close(pfd[0]);
    char buf[256];
    snprintf(buf, sizeof(buf), "%s\n", pass);
    (void)write(pfd[1], buf, strlen(buf));
    close(pfd[1]);
    int st;
    waitpid(pid, &st, 0);
    return WIFEXITED(st) && WEXITSTATUS(st) == 0;
}

/* ================================================================
 * Connection Management
 * ================================================================ */

static void begin_handshake(App *a) {
    a->state      = ST_CONNECTING;
    a->node_count = 0;
    a->msg_count  = 0;
    a->rx_len     = 0;
    a->my_node_num = 0;
    a->hs_step    = 0;
    a->hs_time    = get_ticks();
    a->config_id  = (uint32_t)(get_ticks() * 1000u + (unsigned)rand());
    if (a->config_id == 0) a->config_id = 42;
    snprintf(a->status, sizeof(a->status), "Connecting...");

    /* flush: send empty frames */
    serial_frame(a->serial_fd, NULL, 0);
    serial_frame(a->serial_fd, NULL, 0);
    serial_frame(a->serial_fd, NULL, 0);
    a->hs_step = 1;
}

static void start_connect(App *a) {
    const char *dev = a->devs[a->dev_sel];
    snprintf(a->last_dev, sizeof(a->last_dev), "%s", dev);
    a->auto_reconnect = true;
    a->reconnect_attempts = 0;
    a->serial_fd = serial_open(dev);
    if (a->serial_fd < 0) {
        if (errno == EACCES) {
            a->state = ST_SUDO_DIALOG;
            snprintf(a->status, sizeof(a->status),
                     "Permission denied: %s — enter sudo password", dev);
            return;
        }
        snprintf(a->status, sizeof(a->status),
                 "Cannot open %s: %s", dev, strerror(errno));
        return;
    }
    begin_handshake(a);
}

static void disconnect(App *a) {
    history_save(a);
    if (a->serial_fd >= 0) { close(a->serial_fd); a->serial_fd = -1; }
    a->state = ST_DEVICE_SELECT;
    a->status[0] = '\0';
    a->has_device_metadata = false;
}

static void tick_connection(App *a) {
    uint32_t now = get_ticks();

    if (a->state == ST_CONNECTING) {
        if (a->hs_step == 1 && now - a->hs_time > 200) {
            serial_want_config(a->serial_fd, a->config_id);
            a->hs_step = 2;
            a->hs_time = now;
            snprintf(a->status, sizeof(a->status), "Connecting...");
        }
        if (a->hs_step == 2 && now - a->hs_time > 15000) {
            snprintf(a->status, sizeof(a->status), "Timeout — no config_complete");
            disconnect(a);
        }
    }

    if (a->state == ST_CONNECTED && now - a->hb_time > 300000) {
        serial_heartbeat(a->serial_fd);
        a->hb_time = now;
    }

    /* auto-save history every 60s (no config re-request — device streams packets live) */
    if (a->state == ST_CONNECTED && now - a->refresh_time > 60000) {
        a->refresh_time = now;
        history_save(a);
        sig_save(a);
    }

    /* auto-reconnect when serial fd lost — stay in ST_CONNECTED so GUI isn't disrupted */
    if (a->state == ST_CONNECTED && a->serial_fd < 0 &&
        a->auto_reconnect && a->last_dev[0]) {
        if (now - a->reconnect_time > 3000) {
            a->reconnect_attempts++;
            a->refreshing = true;
            int fd = serial_open(a->last_dev);
            if (fd >= 0) {
                a->serial_fd = fd;
                a->rx_len = 0;
                /* flush */
                serial_frame(fd, NULL, 0);
                serial_frame(fd, NULL, 0);
                serial_frame(fd, NULL, 0);
                /* request config in background (stay ST_CONNECTED) */
                a->config_id = (uint32_t)(now * 1000u + (unsigned)rand());
                if (a->config_id == 0) a->config_id = 42;
                serial_want_config(fd, a->config_id);
                a->refresh_time = now;
            }
            a->reconnect_time = now;
        }
    }
}

/* ================================================================
 * Formatting Helpers
 * ================================================================ */

static void fmt_uptime(uint32_t s, char *buf, int bsz) {
    if (s >= 86400)      snprintf(buf, bsz, "%ud%uh", s/86400, (s%86400)/3600);
    else if (s >= 3600)  snprintf(buf, bsz, "%uh%um",  s/3600, (s%3600)/60);
    else if (s >= 60)    snprintf(buf, bsz, "%um%us",  s/60,   s%60);
    else                 snprintf(buf, bsz, "%us",     s);
}

static void fmt_time(uint32_t epoch, char *buf, int bsz) {
    if (!epoch) { snprintf(buf, bsz, "--:--"); return; }
    time_t t = (time_t)epoch;
    struct tm *tm = localtime(&t);
    if (tm) snprintf(buf, bsz, "%02d:%02d:%02d", tm->tm_hour, tm->tm_min, tm->tm_sec);
    else    snprintf(buf, bsz, "??:??");
}

static void fmt_datetime(uint32_t epoch, char *buf, int bsz) {
    if (!epoch) { snprintf(buf, bsz, "--:--"); return; }
    time_t t = (time_t)epoch;
    struct tm tm_val;
    if (!localtime_r(&t, &tm_val)) { snprintf(buf, bsz, "??:??"); return; }
    /* check if today */
    time_t now = time(NULL);
    struct tm now_val;
    localtime_r(&now, &now_val);
    if (tm_val.tm_year == now_val.tm_year && tm_val.tm_yday == now_val.tm_yday)
        snprintf(buf, bsz, "%02d:%02d:%02d", tm_val.tm_hour, tm_val.tm_min, tm_val.tm_sec);
    else
        snprintf(buf, bsz, "%02d/%02d %02d:%02d",
                 tm_val.tm_mon + 1, tm_val.tm_mday, tm_val.tm_hour, tm_val.tm_min);
}

static void fmt_ago(uint32_t epoch, char *buf, int bsz) {
    if (!epoch) { snprintf(buf, bsz, "--"); return; }
    uint32_t now = (uint32_t)time(NULL);
    if (epoch > now) { snprintf(buf, bsz, "now"); return; }
    uint32_t d = now - epoch;
    if      (d < 60)    snprintf(buf, bsz, "%us", d);
    else if (d < 3600)  snprintf(buf, bsz, "%um", d / 60);
    else if (d < 86400) snprintf(buf, bsz, "%uh%um", d / 3600, (d % 3600) / 60);
    else                snprintf(buf, bsz, "%ud%uh", d / 86400, (d % 86400) / 3600);
}

/* Node sort — uses globals since qsort doesn't pass context */
static int g_sort_col = 5;   /* default: last_heard */
static int g_sort_dir = -1;  /* -1 = descending (newest first), 1 = ascending */

static int node_cmp(const void *a, const void *b) {
    const MeshNode *na = (const MeshNode*)a;
    const MeshNode *nb = (const MeshNode*)b;
    int r = 0;
    switch (g_sort_col) {
    case 0: r = strcasecmp(na->long_name, nb->long_name); break;
    case 1: r = na->hw_model - nb->hw_model; break;
    case 2: r = na->hops_away - nb->hops_away; break;
    case 3: r = (na->snr > nb->snr) ? 1 : (na->snr < nb->snr) ? -1 : 0; break;
    case 4: r = na->rssi - nb->rssi; break;
    case 5: r = (na->last_heard > nb->last_heard) ? 1 : (na->last_heard < nb->last_heard) ? -1 : 0; break;
    case 6: r = na->msg_cnt - nb->msg_cnt; break;
    default: break;
    }
    return r * g_sort_dir;
}

/* ================================================================
 * GUI Drawing
 * ================================================================ */

static void gui_device_select(struct nk_context *ctx, App *a) {
    nk_layout_row_dynamic(ctx, 30, 1);
    nk_label(ctx, "Meshtastic Serial Monitor", NK_TEXT_CENTERED);

    nk_layout_row_dynamic(ctx, 4, 1);
    nk_spacing(ctx, 1);

    nk_layout_row_dynamic(ctx, 22, 1);
    nk_label(ctx, "Select serial device:", NK_TEXT_LEFT);

    nk_layout_row_dynamic(ctx, 220, 1);
    if (nk_group_begin(ctx, "DevList", NK_WINDOW_BORDER)) {
        nk_layout_row_dynamic(ctx, 24, 1);
        for (int i = 0; i < a->dev_count; i++) {
            if (a->dev_is_mesh[i]) {
                struct nk_style_toggle save = ctx->style.option;
                ctx->style.option.text_normal = nk_rgb(80, 255, 80);
                ctx->style.option.text_hover  = nk_rgb(120, 255, 120);
                ctx->style.option.text_active = nk_rgb(80, 255, 80);
                if (nk_option_label(ctx, a->dev_label[i], a->dev_sel == i))
                    a->dev_sel = i;
                ctx->style.option = save;
            } else {
                if (nk_option_label(ctx, a->dev_label[i], a->dev_sel == i))
                    a->dev_sel = i;
            }
        }
        if (!a->dev_count) {
            nk_label(ctx, "  No /dev/ttyACM* or /dev/ttyUSB* found", NK_TEXT_LEFT);
        }
        nk_group_end(ctx);
    }

    nk_layout_row_dynamic(ctx, 8, 1);
    nk_spacing(ctx, 1);

    nk_layout_row_dynamic(ctx, 35, 2);
    if (nk_button_label(ctx, "Refresh Devices"))
        scan_devices(a);
    if (a->dev_count > 0 && nk_button_label(ctx, "Connect"))
        start_connect(a);

    if (a->status[0]) {
        nk_layout_row_dynamic(ctx, 8, 1);
        nk_spacing(ctx, 1);
        nk_layout_row_dynamic(ctx, 20, 1);
        nk_label_colored(ctx, a->status, NK_TEXT_LEFT, nk_rgb(255, 200, 100));
    }
}

static void gui_sudo(struct nk_context *ctx, App *a) {
    nk_layout_row_dynamic(ctx, 30, 1);
    nk_label(ctx, "Authentication Required", NK_TEXT_CENTERED);

    nk_layout_row_dynamic(ctx, 4, 1);
    nk_spacing(ctx, 1);

    nk_layout_row_dynamic(ctx, 22, 1);
    nk_label_colored(ctx, a->status, NK_TEXT_LEFT, nk_rgb(255, 200, 100));

    nk_layout_row_dynamic(ctx, 8, 1);
    nk_spacing(ctx, 1);

    nk_layout_row_dynamic(ctx, 22, 1);
    nk_label(ctx, "Sudo Password:", NK_TEXT_LEFT);

    nk_layout_row_dynamic(ctx, 30, 1);
    {
        /* Password masking: edit an asterisk buffer, sync real password */
        char mask[128];
        int old_len = (int)strlen(a->sudo_pass);
        memset(mask, '*', old_len);
        mask[old_len] = '\0';
        int mask_len = old_len;

        nk_edit_string(ctx, NK_EDIT_FIELD | NK_EDIT_SIG_ENTER,
                       mask, &mask_len,
                       (int)sizeof(mask) - 1, nk_filter_default);

        if (mask_len != old_len) {
            char rebuilt[128];
            int pi = 0, ni = 0;
            for (int i = 0; i < mask_len && ni < 127; i++) {
                if (mask[i] == '*' && pi < old_len)
                    rebuilt[ni++] = a->sudo_pass[pi++];
                else
                    rebuilt[ni++] = mask[i]; /* new typed char */
            }
            rebuilt[ni] = '\0';
            memcpy(a->sudo_pass, rebuilt, ni + 1);
        }
    }

    if (a->sudo_failed) {
        nk_layout_row_dynamic(ctx, 20, 1);
        nk_label_colored(ctx, "Authentication failed — wrong password?",
                         NK_TEXT_LEFT, nk_rgb(255, 80, 80));
    }

    nk_layout_row_dynamic(ctx, 8, 1);
    nk_spacing(ctx, 1);

    nk_layout_row_dynamic(ctx, 35, 2);
    if (nk_button_label(ctx, "Cancel")) {
        a->state = ST_DEVICE_SELECT;
        memset(a->sudo_pass, 0, sizeof(a->sudo_pass));
        a->sudo_failed = false;
    }
    if (nk_button_label(ctx, "Authenticate")) {
        const char *dev = a->devs[a->dev_sel];
        if (try_sudo_chmod(a->sudo_pass, dev)) {
            memset(a->sudo_pass, 0, sizeof(a->sudo_pass));
            a->sudo_failed = false;
            a->serial_fd = serial_open(dev);
            if (a->serial_fd >= 0) {
                begin_handshake(a);
            } else {
                snprintf(a->status, sizeof(a->status),
                         "Still cannot open %s: %s", dev, strerror(errno));
                a->state = ST_DEVICE_SELECT;
            }
        } else {
            a->sudo_failed = true;
        }
    }
}

static void gui_connecting(struct nk_context *ctx, App *a) {
    nk_layout_row_dynamic(ctx, 30, 1);
    nk_label(ctx, a->status, NK_TEXT_CENTERED);

    char buf[64];
    snprintf(buf, sizeof(buf), "Nodes loaded: %d  |  fd=%d  rx_len=%d",
             a->node_count, a->serial_fd, a->rx_len);
    nk_layout_row_dynamic(ctx, 25, 1);
    nk_label(ctx, buf, NK_TEXT_CENTERED);

    nk_layout_row_dynamic(ctx, 25, 1);
    nk_label(ctx, "Waiting for device configuration...", NK_TEXT_CENTERED);

    nk_layout_row_dynamic(ctx, 8, 1);
    nk_spacing(ctx, 1);

    /* debug log */
    { char hdr[64];
      snprintf(hdr, sizeof(hdr), "-- Connection Log (%d entries) --", a->dlog_count);
      nk_layout_row_dynamic(ctx, 20, 1);
      nk_label_colored(ctx, hdr, NK_TEXT_CENTERED, nk_rgb(180, 180, 180));
    }

    nk_layout_row_dynamic(ctx, 500, 1);
    if (nk_group_begin(ctx, "ConnLog", NK_WINDOW_BORDER)) {
        for (int i = 0; i < a->dlog_count; i++) {
            int idx = (a->dlog_head - a->dlog_count + i + DLOG_LINES) % DLOG_LINES;
            nk_layout_row_dynamic(ctx, 16, 1);
            nk_label(ctx, a->dlog[idx], NK_TEXT_LEFT);
        }
        nk_group_end(ctx);
    }

    nk_layout_row_dynamic(ctx, 8, 1);
    nk_spacing(ctx, 1);

    nk_layout_row_dynamic(ctx, 35, 2);
    if (nk_button_label(ctx, "Copy Log")) {
        char clip[DLOG_LINES * DLOG_LINE_LEN];
        int off = 0;
        for (int i = 0; i < a->dlog_count; i++) {
            int idx = (a->dlog_head - a->dlog_count + i + DLOG_LINES) % DLOG_LINES;
            int n = snprintf(clip + off, sizeof(clip) - off, "%s\n", a->dlog[idx]);
            if (n > 0) off += n;
        }
        SDL_SetClipboardText(clip);
    }
    if (nk_button_label(ctx, "Cancel"))
        disconnect(a);
}

/* ================================================================
 * History Save/Load — persists messages and nodes to ~/.meshgui/<nodenum>.dat
 * ================================================================ */

#define HISTORY_MAGIC 0x4D475549  /* "MGUI" */
#define HISTORY_VER   2

/* v1 structs for migration (before metrics_time, public_key, channel fields) */
typedef struct {
    uint32_t num;
    char     id[20];
    char     long_name[64];
    char     short_name[8];
    int      hw_model;
    int      role;
    int      battery_level;
    float    voltage;
    float    channel_util;
    float    air_util_tx;
    uint32_t uptime;
    float    snr;
    int      rssi;
    int      hops_away;
    uint32_t last_heard;
    int32_t  latitude_i;
    int32_t  longitude_i;
    int      altitude;
    bool     has_position;
    bool     is_favorite;
    int      msg_cnt;
} MeshNode_v1;

typedef struct {
    uint32_t from_num;
    uint32_t to_num;
    char     text[512];
    uint32_t rx_time;
    float    snr;
    int      rssi;
    int      hop_limit;
    int      hop_start;
    int      portnum;
} MeshMessage_v1;

static void history_path(App *a, char *buf, int bsz) {
    const char *home = getenv("HOME");
    if (!home) home = "/tmp";
    snprintf(buf, bsz, "%s/.meshgui", home);
    mkdir(buf, 0755);
    snprintf(buf, bsz, "%s/.meshgui/%08x.dat", home, a->my_node_num);
}

static void history_save(App *a) {
    if (!a->save_history || !a->my_node_num) return;
    char path[256];
    history_path(a, path, sizeof(path));
    FILE *f = fopen(path, "wb");
    if (!f) return;
    uint32_t magic = HISTORY_MAGIC, ver = HISTORY_VER;
    fwrite(&magic, 4, 1, f);
    fwrite(&ver, 4, 1, f);
    /* save nodes */
    fwrite(&a->node_count, sizeof(int), 1, f);
    fwrite(a->nodes, sizeof(MeshNode), a->node_count, f);
    /* save messages */
    fwrite(&a->msg_count, sizeof(int), 1, f);
    fwrite(a->msgs, sizeof(MeshMessage), a->msg_count, f);
    fclose(f);
}

static bool msg_is_dup(App *a, uint32_t from, uint32_t rx_time, const char *text) {
    for (int i = a->msg_count - 1; i >= 0; i--) {
        MeshMessage *m = &a->msgs[i];
        if (m->from_num == from && m->rx_time == rx_time &&
            strcmp(m->text, text) == 0)
            return true;
        /* stop searching if we're far enough back in time */
        if (rx_time > 0 && m->rx_time > 0 && rx_time - m->rx_time > 3600)
            break;
    }
    return false;
}

static void history_load(App *a) {
    if (!a->save_history || !a->my_node_num) return;
    char path[256];
    history_path(a, path, sizeof(path));
    FILE *f = fopen(path, "rb");
    if (!f) return;
    uint32_t magic, ver;
    if (fread(&magic, 4, 1, f) != 1 || magic != HISTORY_MAGIC) { fclose(f); return; }
    if (fread(&ver, 4, 1, f) != 1 || (ver != HISTORY_VER && ver != 1)) { fclose(f); return; }

    if (ver == 1) {
        /* migrate v1: skip old-format nodes, convert old-format messages */
        int nc = 0;
        if (fread(&nc, sizeof(int), 1, f) == 1 && nc > 0 && nc <= MAX_NODES) {
            fseek(f, (long)nc * (long)sizeof(MeshNode_v1), SEEK_CUR);
        }
        int mc = 0;
        if (fread(&mc, sizeof(int), 1, f) == 1 && mc > 0 && mc <= MAX_MESSAGES) {
            MeshMessage_v1 *old = malloc(sizeof(MeshMessage_v1) * mc);
            if (old) {
                int loaded = (int)fread(old, sizeof(MeshMessage_v1), mc, f);
                for (int i = 0; i < loaded; i++) {
                    MeshMessage *m = &a->msgs[i];
                    memset(m, 0, sizeof(*m));
                    m->from_num  = old[i].from_num;
                    m->to_num    = old[i].to_num;
                    memcpy(m->text, old[i].text, sizeof(old[i].text));
                    m->rx_time   = old[i].rx_time;
                    m->snr       = old[i].snr;
                    m->rssi      = old[i].rssi;
                    m->hop_limit = old[i].hop_limit;
                    m->hop_start = old[i].hop_start;
                    m->portnum   = old[i].portnum;
                    m->channel   = 0;
                    m->is_dm     = (m->to_num != 0xFFFFFFFF && m->to_num != 0);
                }
                if (loaded > 0) a->msg_count = loaded;
                free(old);
            }
        }
        fclose(f);
        return;
    }

    /* v2: current format */
    /* skip saved nodes (device provides fresh ones) */
    int nc = 0;
    if (fread(&nc, sizeof(int), 1, f) == 1 && nc > 0 && nc <= MAX_NODES) {
        fseek(f, (long)nc * sizeof(MeshNode), SEEK_CUR);
    }
    /* load saved messages — replace (single history, not accumulated) */
    int mc = 0;
    if (fread(&mc, sizeof(int), 1, f) == 1 && mc > 0 && mc <= MAX_MESSAGES) {
        int loaded = (int)fread(a->msgs, sizeof(MeshMessage), mc, f);
        if (loaded > 0)
            a->msg_count = loaded;
    }
    fclose(f);
}

/* ================================================================
 * Signal History Persistence
 * ================================================================ */

static void sig_save(App *a) {
    if (!a->save_history || !a->my_node_num || !a->sig_pool) return;
    const char *home = getenv("HOME");
    if (!home) home = "/tmp";
    char dir[256];
    snprintf(dir, sizeof(dir), "%s/.meshgui", home);
    mkdir(dir, 0755);
    for (int i = 0; i < a->sig_pool_count; i++) {
        SignalHistory *h = &a->sig_pool[i];
        if (h->count == 0) continue;
        char path[256];
        snprintf(path, sizeof(path), "%s/.meshgui/%08x_sig.dat", home, h->node_num);
        FILE *f = fopen(path, "wb");
        if (!f) continue;
        uint32_t magic = SIG_MAGIC;
        fwrite(&magic, 4, 1, f);
        fwrite(&h->node_num, 4, 1, f);
        fwrite(&h->head, sizeof(int), 1, f);
        fwrite(&h->count, sizeof(int), 1, f);
        /* write only the used portion of the ring buffer */
        int start = (h->count < SIG_MAX_SAMPLES) ? 0 : h->head;
        int n = h->count;
        for (int j = 0; j < n; j++) {
            int idx = (start + j) % SIG_MAX_SAMPLES;
            fwrite(&h->samples[idx], sizeof(SignalSample), 1, f);
        }
        fclose(f);
    }
}

static void sig_load(App *a) {
    if (!a->save_history || !a->sig_pool) return;
    const char *home = getenv("HOME");
    if (!home) home = "/tmp";
    char dir[256];
    snprintf(dir, sizeof(dir), "%s/.meshgui", home);
    DIR *d = opendir(dir);
    if (!d) return;
    struct dirent *e;
    while ((e = readdir(d))) {
        int slen = (int)strlen(e->d_name);
        if (slen < 12 || strcmp(e->d_name + slen - 8, "_sig.dat") != 0) continue;
        char path[512];
        snprintf(path, sizeof(path), "%s/%s", dir, e->d_name);
        FILE *f = fopen(path, "rb");
        if (!f) continue;
        uint32_t magic, node_num;
        int head, count;
        if (fread(&magic, 4, 1, f) != 1 || magic != SIG_MAGIC) { fclose(f); continue; }
        if (fread(&node_num, 4, 1, f) != 1) { fclose(f); continue; }
        if (fread(&head, sizeof(int), 1, f) != 1) { fclose(f); continue; }
        if (fread(&count, sizeof(int), 1, f) != 1) { fclose(f); continue; }
        if (count <= 0 || count > SIG_MAX_SAMPLES) { fclose(f); continue; }
        SignalHistory *h = sig_get(a, node_num);
        if (!h) { fclose(f); continue; }
        /* read samples sequentially into buffer starting at 0 */
        int loaded = (int)fread(h->samples, sizeof(SignalSample), count, f);
        if (loaded > 0) {
            h->count = loaded;
            h->head = loaded % SIG_MAX_SAMPLES;
        }
        fclose(f);
    }
    closedir(d);
}

/* ================================================================
 * Export Messages to CSV
 * ================================================================ */

static void export_messages_csv(App *a) {
    const char *home = getenv("HOME");
    if (!home) home = "/tmp";
    char dir[256];
    snprintf(dir, sizeof(dir), "%s/.meshgui", home);
    mkdir(dir, 0755);
    char path[256];
    time_t now = time(NULL);
    struct tm tm_val;
    localtime_r(&now, &tm_val);
    snprintf(path, sizeof(path), "%s/.meshgui/export_%04d%02d%02d_%02d%02d%02d.csv",
             home, tm_val.tm_year + 1900, tm_val.tm_mon + 1, tm_val.tm_mday,
             tm_val.tm_hour, tm_val.tm_min, tm_val.tm_sec);
    FILE *f = fopen(path, "w");
    if (!f) return;
    fprintf(f, "time,from,from_name,to,to_name,channel,snr,rssi,hops,dm,text\n");
    for (int i = 0; i < a->msg_count; i++) {
        MeshMessage *m = &a->msgs[i];
        char from_name[64], to_name[64];
        /* copy node names to avoid static buffer reuse */
        snprintf(from_name, sizeof(from_name), "%s", node_name(a, m->from_num));
        snprintf(to_name, sizeof(to_name), "%s", node_name(a, m->to_num));
        /* channel name */
        const char *ch = "";
        if (m->channel >= 0 && m->channel < a->chan_count && a->channels[m->channel].role > 0)
            ch = a->channels[m->channel].name;
        /* escape text for CSV */
        fprintf(f, "%u,!%08x,\"%s\",!%08x,\"%s\",\"%s\",%.1f,%d,%d,%s,\"",
                m->rx_time, m->from_num, from_name,
                m->to_num, to_name, ch, m->snr, m->rssi,
                m->hop_start > 0 ? m->hop_start - m->hop_limit : 0,
                m->is_dm ? "DM" : "broadcast");
        for (const char *p = m->text; *p; p++) {
            if (*p == '"') fputc('"', f);  /* double-quote escape */
            fputc(*p, f);
        }
        fprintf(f, "\"\n");
    }
    fclose(f);
    { char msg[320];
      snprintf(msg, sizeof(msg), "Exported %d messages to %s", a->msg_count, path);
      snprintf(a->status, sizeof(a->status), "%.*s", (int)sizeof(a->status)-1, msg); }
}

/* ================================================================
 * JSON Export (headless mode)
 * ================================================================ */

static void json_write_string(FILE *f, const char *s) {
    fputc('"', f);
    for (; *s; s++) {
        switch (*s) {
        case '"':  fputs("\\\"", f); break;
        case '\\': fputs("\\\\", f); break;
        case '\n': fputs("\\n", f);  break;
        case '\r': fputs("\\r", f);  break;
        case '\t': fputs("\\t", f);  break;
        default:
            if ((unsigned char)*s < 0x20 || (unsigned char)*s > 0x7e)
                fprintf(f, "\\u%04x", (unsigned char)*s);
            else
                fputc(*s, f);
        }
    }
    fputc('"', f);
}

static void json_write_nodes(App *a, const char *path) {
    char tmp[280];
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    FILE *f = fopen(tmp, "w");
    if (!f) return;
    fputs("[\n", f);
    for (int i = 0; i < a->node_count; i++) {
        MeshNode *n = &a->nodes[i];
        if (i > 0) fputs(",\n", f);
        fprintf(f, "  {\"num\":%u,\"id\":", n->num);
        json_write_string(f, n->id);
        fputs(",\"long_name\":", f);
        json_write_string(f, n->long_name);
        fputs(",\"short_name\":", f);
        json_write_string(f, n->short_name);
        fputs(",\"hw_model\":", f);
        json_write_string(f, hw_model_name(n->hw_model));
        fprintf(f, ",\"battery_level\":%d,\"voltage\":%.2f", n->battery_level, n->voltage);
        fprintf(f, ",\"snr\":%.1f,\"rssi\":%d,\"hops_away\":%d", n->snr, n->rssi, n->hops_away);
        fprintf(f, ",\"last_heard\":%u", n->last_heard);
        if (n->has_position) {
            fprintf(f, ",\"latitude\":%.7f,\"longitude\":%.7f,\"altitude\":%d",
                    n->latitude_i / 1e7, n->longitude_i / 1e7, n->altitude);
        } else {
            fputs(",\"latitude\":null,\"longitude\":null,\"altitude\":null", f);
        }
        fprintf(f, ",\"channel_util\":%.1f,\"air_util_tx\":%.1f,\"uptime\":%u",
                n->channel_util, n->air_util_tx, n->uptime);
        fprintf(f, ",\"is_favorite\":%s}", n->is_favorite ? "true" : "false");
    }
    fputs("\n]\n", f);
    fclose(f);
    rename(tmp, path);
}

static void json_write_messages(App *a, const char *path) {
    char tmp[280];
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    FILE *f = fopen(tmp, "w");
    if (!f) return;
    fputs("[\n", f);
    for (int i = 0; i < a->msg_count; i++) {
        MeshMessage *m = &a->msgs[i];
        if (i > 0) fputs(",\n", f);
        char from_name[64], to_name[64];
        snprintf(from_name, sizeof(from_name), "%s", node_name(a, m->from_num));
        snprintf(to_name, sizeof(to_name), "%s", node_name(a, m->to_num));
        fprintf(f, "  {\"from_num\":%u,\"from_name\":", m->from_num);
        json_write_string(f, from_name);
        fprintf(f, ",\"to_num\":%u,\"to_name\":", m->to_num);
        json_write_string(f, to_name);
        fputs(",\"text\":", f);
        json_write_string(f, m->text);
        fprintf(f, ",\"rx_time\":%u,\"snr\":%.1f,\"rssi\":%d", m->rx_time, m->snr, m->rssi);
        int hops = m->hop_start > 0 ? m->hop_start - m->hop_limit : 0;
        fprintf(f, ",\"hops\":%d,\"channel\":%d,\"is_dm\":%s}", hops, m->channel, m->is_dm ? "true" : "false");
    }
    fputs("\n]\n", f);
    fclose(f);
    rename(tmp, path);
}

static void json_write_status(App *a, const char *path) {
    char tmp[280];
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    FILE *f = fopen(tmp, "w");
    if (!f) return;
    const char *state_str = "disconnected";
    if (a->state == ST_CONNECTING) state_str = "connecting";
    else if (a->state == ST_CONNECTED) state_str = "connected";
    fputs("{\n", f);
    fprintf(f, "  \"state\":");
    json_write_string(f, state_str);
    fprintf(f, ",\n  \"my_node_num\":%u,\n  \"my_node_name\":", a->my_node_num);
    json_write_string(f, node_name(a, a->my_node_num));
    fputs(",\n  \"fw_version\":", f);
    json_write_string(f, a->fw_version);
    fprintf(f, ",\n  \"node_count\":%d,\n  \"message_count\":%d", a->node_count, a->msg_count);
    fprintf(f, ",\n  \"lora_preset\":");
    json_write_string(f, modem_preset_name(a->lora_preset));
    fprintf(f, ",\n  \"lora_region\":");
    json_write_string(f, region_name(a->lora_region));
    /* channels */
    fputs(",\n  \"channels\":[", f);
    for (int i = 0; i < a->chan_count; i++) {
        if (a->channels[i].role <= 0) continue;
        if (i > 0) fputc(',', f);
        json_write_string(f, a->channels[i].name);
    }
    fputs("]", f);
    fprintf(f, ",\n  \"rx_count\":%d,\"tx_count\":%d,\"relay_count\":%d",
            a->rx_count, a->tx_count, a->relay_count);
    fprintf(f, ",\n  \"timestamp\":%ld", (long)time(NULL));
    fputs("\n}\n", f);
    fclose(f);
    rename(tmp, path);
}

static void json_export_all(App *a) {
    char path[280];
    snprintf(path, sizeof(path), "%s/nodes.json", a->json_dir);
    json_write_nodes(a, path);
    snprintf(path, sizeof(path), "%s/messages.json", a->json_dir);
    json_write_messages(a, path);
    snprintf(path, sizeof(path), "%s/status.json", a->json_dir);
    json_write_status(a, path);
}

/* ================================================================
 * Headless Main Loop
 * ================================================================ */

static int headless_main(App *a, const char *device) {
    /* setup signal handlers */
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = sigint_handler;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    /* ensure json output directory exists */
    mkdir(a->json_dir, 0755);
    fprintf(stderr, "headless: JSON output -> %s\n", a->json_dir);

    /* auto-detect device if none specified */
    if (!device || !device[0]) {
        scan_devices(a);
        if (a->dev_count == 0) {
            fprintf(stderr, "headless: no serial devices found\n");
            return 1;
        }
        device = a->devs[0];
        fprintf(stderr, "headless: auto-detected %s\n", device);
    }

    snprintf(a->last_dev, sizeof(a->last_dev), "%s", device);
    a->auto_reconnect = true;

    /* initial connection */
    fprintf(stderr, "headless: connecting to %s\n", device);
    a->serial_fd = serial_open(device);
    if (a->serial_fd < 0) {
        fprintf(stderr, "headless: cannot open %s: %s\n", device, strerror(errno));
        return 1;
    }
    begin_handshake(a);

    int prev_state = -1;
    uint32_t reconnect_time = 0;

    while (!g_quit) {
        /* serial I/O */
        if (a->serial_fd >= 0) {
            serial_read(a);
            serial_process(a);
        }
        if (a->state == ST_CONNECTING || a->state == ST_CONNECTED)
            tick_connection(a);

        /* log state changes */
        if (a->state != prev_state) {
            prev_state = a->state;
            if (a->state == ST_CONNECTED)
                fprintf(stderr, "headless: connected — %s | %d nodes | %s %s\n",
                        node_name(a, a->my_node_num), a->node_count,
                        modem_preset_name(a->lora_preset), region_name(a->lora_region));
            else if (a->state == ST_CONNECTING)
                fprintf(stderr, "headless: connecting...\n");
        }

        /* reconnect if device lost */
        if (a->state == ST_CONNECTED && a->serial_fd < 0) {
            uint32_t now = get_ticks();
            if (now - reconnect_time > 5000) {
                reconnect_time = now;
                fprintf(stderr, "headless: device lost, reconnecting to %s\n", a->last_dev);
                int fd = serial_open(a->last_dev);
                if (fd >= 0) {
                    a->serial_fd = fd;
                    a->rx_len = 0;
                    begin_handshake(a);
                }
            }
        }

        /* periodic JSON export */
        if (a->state == ST_CONNECTED) {
            uint32_t now = get_ticks();
            if (now - a->json_write_time >= (uint32_t)(a->json_interval * 1000)) {
                a->json_write_time = now;
                json_export_all(a);
            }
        }

        usleep(50000); /* 50ms */
    }

    /* clean shutdown */
    fprintf(stderr, "\nheadless: shutting down\n");
    json_export_all(a);
    history_save(a);
    sig_save(a);
    if (a->serial_fd >= 0) close(a->serial_fd);
    return 0;
}

static void gui_messages(struct nk_context *ctx, App *a, float panel_h) {
    /* discover which channels have messages */
    int chan_ids[16];   /* channel indices that have messages */
    int chan_msg_ct[16]; /* message count per discovered channel */
    int n_chans = 0;
    bool has_dm = false;
    for (int i = 0; i < a->msg_count; i++) {
        MeshMessage *m = &a->msgs[i];
        if (m->is_dm) { has_dm = true; continue; }
        int found = 0;
        for (int j = 0; j < n_chans; j++) {
            if (chan_ids[j] == m->channel) { chan_msg_ct[j]++; found = 1; break; }
        }
        if (!found && n_chans < 16) {
            chan_ids[n_chans] = m->channel;
            chan_msg_ct[n_chans] = 1;
            n_chans++;
        }
    }

    /* build tab labels: All + channels + DMs */
    int total_tabs = 1 + n_chans + (has_dm ? 1 : 0);

    /* tab_vals: -1=All, 0+=channel index, -2=DMs */
    int   tab_vals[18];
    char  tab_lbls[18][48];
    int   tab_n = 0;

    /* "All" */
    tab_vals[tab_n] = -1;
    snprintf(tab_lbls[tab_n], 48, "All (%d)", a->msg_count);
    tab_n++;

    /* per-channel */
    for (int j = 0; j < n_chans && tab_n < 17; j++) {
        tab_vals[tab_n] = chan_ids[j];
        const char *cname = NULL;
        if (chan_ids[j] >= 0 && chan_ids[j] < a->chan_count &&
            a->channels[chan_ids[j]].role > 0)
            cname = a->channels[chan_ids[j]].name;
        if (cname)
            snprintf(tab_lbls[tab_n], 48, "#%s (%d)", cname, chan_msg_ct[j]);
        else
            snprintf(tab_lbls[tab_n], 48, "Ch%d (%d)", chan_ids[j], chan_msg_ct[j]);
        tab_n++;
    }

    /* DMs */
    if (has_dm && tab_n < 18) {
        tab_vals[tab_n] = -2;
        int dm_ct = 0;
        for (int i = 0; i < a->msg_count; i++)
            if (a->msgs[i].is_dm) dm_ct++;
        snprintf(tab_lbls[tab_n], 48, "DMs (%d)", dm_ct);
        tab_n++;
    }

    /* channel tab bar: buttons (max 3 per row) if <=6, dropdown if >6 */
    float tab_h = 0;
    if (total_tabs > 6) {
        /* dropdown mode */
        tab_h = 28;
        nk_layout_row_dynamic(ctx, tab_h, 1);
        /* find current label */
        const char *cur_lbl = "All";
        for (int t = 0; t < tab_n; t++)
            if (tab_vals[t] == a->msg_chan_filter) { cur_lbl = tab_lbls[t]; break; }
        if (nk_combo_begin_label(ctx, cur_lbl, nk_vec2(200, 300))) {
            nk_layout_row_dynamic(ctx, 22, 1);
            for (int t = 0; t < tab_n; t++) {
                if (nk_combo_item_label(ctx, tab_lbls[t], NK_TEXT_LEFT))
                    a->msg_chan_filter = tab_vals[t];
            }
            nk_combo_end(ctx);
        }
    } else {
        /* button rows, max 3 per row */
        int rows = (tab_n + 2) / 3;
        tab_h = 26 * rows + 2 * (rows - 1);
        int idx = 0;
        for (int r = 0; r < rows; r++) {
            int cols = tab_n - idx;
            if (cols > 3) cols = 3;
            nk_layout_row_dynamic(ctx, 26, cols);
            for (int c = 0; c < cols; c++, idx++) {
                struct nk_style_button bstyle = ctx->style.button;
                if (a->msg_chan_filter == tab_vals[idx]) {
                    if (tab_vals[idx] == -2) {
                        bstyle.normal = nk_style_item_color(nk_rgb(90, 60, 100));
                        bstyle.hover  = nk_style_item_color(nk_rgb(100, 70, 110));
                    } else {
                        bstyle.normal = nk_style_item_color(nk_rgb(60, 90, 130));
                        bstyle.hover  = nk_style_item_color(nk_rgb(70, 100, 140));
                    }
                    bstyle.text_normal = nk_rgb(255, 255, 255);
                }
                if (nk_button_label_styled(ctx, &bstyle, tab_lbls[idx]))
                    a->msg_chan_filter = tab_vals[idx];
            }
        }
    }

    /* unread indicator */
    int unread = a->msg_count - a->last_read_msg;
    char title[64];
    if (unread > 0 && a->last_read_msg > 0)
        snprintf(title, sizeof(title), "Messages [%d new]", unread);
    else
        snprintf(title, sizeof(title), "Messages");

    /* message scroll area — leave room for compose bar below */
    float compose_h = 62;
    float scroll_h = panel_h - compose_h - tab_h - 4;
    if (scroll_h < 60) scroll_h = 60;

    nk_layout_row_dynamic(ctx, scroll_h, 1);
    if (nk_group_begin_titled(ctx, "MsgList", title, NK_WINDOW_TITLE | NK_WINDOW_BORDER)) {
        int shown = 0;
        for (int i = 0; i < a->msg_count; i++) {
            MeshMessage *m = &a->msgs[i];

            /* filter by selected tab */
            if (a->msg_chan_filter == -2) {
                if (!m->is_dm) continue;
            } else if (a->msg_chan_filter >= 0) {
                if (m->is_dm || m->channel != a->msg_chan_filter) continue;
            }
            /* -1 = All: show everything */

            shown++;
            char ts[24];
            fmt_datetime(m->rx_time, ts, sizeof(ts));

            char from_name[64];
            snprintf(from_name, sizeof(from_name), "%s", node_name(a, m->from_num));
            /* resolve channel name */
            const char *ch_name = NULL;
            if (m->channel >= 0 && m->channel < a->chan_count && a->channels[m->channel].role > 0)
                ch_name = a->channels[m->channel].name;
            char ch_tag[40] = "";
            if (ch_name && a->msg_chan_filter == -1)
                snprintf(ch_tag, sizeof(ch_tag), " #%s", ch_name);

            char hdr[256];
            if (m->from_num == a->my_node_num) {
                if (m->is_dm) {
                    char to_name[64];
                    snprintf(to_name, sizeof(to_name), "%s", node_name(a, m->to_num));
                    snprintf(hdr, sizeof(hdr), "[%s%s] You -> %s", ts, ch_tag, to_name);
                } else {
                    snprintf(hdr, sizeof(hdr), "[%s%s] You (broadcast)", ts, ch_tag);
                }
            } else if (m->is_dm) {
                char to_name[64];
                snprintf(to_name, sizeof(to_name), "%s", node_name(a, m->to_num));
                snprintf(hdr, sizeof(hdr), "[%s%s] %s -> %s  SNR:%.1f RSSI:%d",
                         ts, ch_tag, from_name, to_name, m->snr, m->rssi);
            } else {
                snprintf(hdr, sizeof(hdr), "[%s%s] %s  SNR:%.1f RSSI:%d",
                         ts, ch_tag, from_name, m->snr, m->rssi);
            }

            /* header row with copy button */
            float msg_w = nk_window_get_content_region(ctx).w;
            nk_layout_row_begin(ctx, NK_STATIC, 16, 2);
            nk_layout_row_push(ctx, msg_w - 40);
            struct nk_color mc;
            if (m->from_num == a->my_node_num) mc = nk_rgb(80, 255, 80);
            else if (m->is_dm)                 mc = nk_rgb(255, 180, 255);
            else                               mc = nk_rgb(140, 200, 255);
            nk_label_colored(ctx, hdr, NK_TEXT_LEFT, mc);
            nk_layout_row_push(ctx, 32);
            {
                char cpid[16];
                snprintf(cpid, sizeof(cpid), "cp%d", i);
                if (nk_button_label(ctx, "cp")) {
                    char clip[768];
                    snprintf(clip, sizeof(clip), "%s: %s", hdr, m->text);
                    SDL_SetClipboardText(clip);
                }
            }
            nk_layout_row_end(ctx);

            nk_layout_row_dynamic(ctx, 18, 1);
            nk_label(ctx, m->text, NK_TEXT_LEFT);

            nk_layout_row_dynamic(ctx, 3, 1);
            nk_spacing(ctx, 1);
        }

        if (!shown) {
            nk_layout_row_dynamic(ctx, 30, 1);
            nk_label(ctx, "No messages in this channel.", NK_TEXT_CENTERED);
        }

        /* detect if scrolled to bottom to mark messages as read */
        {
            nk_uint sx, sy;
            nk_group_get_scroll(ctx, "MsgList", &sx, &sy);
            int total_content = a->msg_count * 37;
            if ((int)sy + (int)scroll_h >= total_content - 50 || a->msg_count == 0)
                a->last_read_msg = a->msg_count;
        }

        if (a->msg_scroll) {
            nk_group_set_scroll(ctx, "MsgList", 0, 999999);
            a->msg_scroll = 0;
            a->last_read_msg = a->msg_count;
        }

        nk_group_end(ctx);
    }

    /* compose bar (broadcast) */
    nk_layout_row_dynamic(ctx, 4, 1);
    nk_spacing(ctx, 1);

    {
        /* channel combo dropdown by name */
        float bar_w = nk_window_get_content_region(ctx).w;
        float chan_w = 100, send_w = 50, pad = 8;
        float input_w = bar_w - chan_w - send_w - pad * 2;
        if (input_w < 60) input_w = 60;

        nk_layout_row_begin(ctx, NK_STATIC, 28, 3);

        /* channel selector dropdown */
        nk_layout_row_push(ctx, chan_w);
        {
            const char *cur = (a->chan_count > 0 && a->send_chan < a->chan_count)
                ? a->channels[a->send_chan].name : "Ch 0";
            if (nk_combo_begin_label(ctx, cur, nk_vec2(chan_w, 200))) {
                nk_layout_row_dynamic(ctx, 22, 1);
                if (a->chan_count > 0) {
                    for (int i = 0; i < a->chan_count; i++) {
                        if (nk_combo_item_label(ctx, a->channels[i].name, NK_TEXT_LEFT))
                            a->send_chan = i;
                    }
                } else {
                    if (nk_combo_item_label(ctx, "Ch 0", NK_TEXT_LEFT))
                        a->send_chan = 0;
                }
                nk_combo_end(ctx);
            }
        }

        /* text input */
        nk_layout_row_push(ctx, input_w);
        nk_edit_string(ctx, NK_EDIT_FIELD | NK_EDIT_SIG_ENTER,
                       a->send_buf, &a->send_len,
                       (int)sizeof(a->send_buf) - 1, nk_filter_default);

        nk_layout_row_push(ctx, send_w);
        bool do_send = nk_button_label(ctx, "Send");
        nk_layout_row_end(ctx);

        if (do_send && a->send_len > 0) {
            a->send_buf[a->send_len] = '\0';
            send_text_message(a, a->send_buf, 0xFFFFFFFF, a->send_chan);
            a->send_buf[0] = '\0';
            a->send_len = 0;
        }
    }
}

static const char *role_name(int r) {
    switch (r) {
    case 0: return "CLIENT";
    case 1: return "CLIENT_MUTE";
    case 2: return "ROUTER";
    case 3: return "ROUTER_CLIENT";
    case 4: return "REPEATER";
    case 5: return "TRACKER";
    case 6: return "SENSOR";
    case 7: return "TAK";
    case 8: return "CLIENT_HIDDEN";
    case 9: return "LOST_AND_FOUND";
    case 10: return "TAK_TRACKER";
    default: {
        static char buf[16];
        snprintf(buf, sizeof(buf), "ROLE_%d", r);
        return buf;
    }
    }
}

static void node_sort_click(App *a, int col) {
    if (a->sort_col == col)
        a->sort_asc = !a->sort_asc;
    else {
        a->sort_col = col;
        a->sort_asc = (col == 0);  /* name defaults ascending, others descending */
    }
}

static bool isubstr(const char *hay, const char *needle) {
    if (!needle[0]) return true;
    for (; *hay; hay++) {
        const char *h = hay, *n = needle;
        while (*h && *n && (tolower((unsigned char)*h) == tolower((unsigned char)*n))) { h++; n++; }
        if (!*n) return true;
    }
    return false;
}

static int node_msg_count(App *a, uint32_t node_num) {
    int c = 0;
    for (int i = 0; i < a->msg_count; i++) {
        if (a->msgs[i].from_num == node_num || a->msgs[i].to_num == node_num)
            c++;
    }
    return c;
}

static void gui_nodes(struct nk_context *ctx, App *a, float table_h) {
    char title[64];
    snprintf(title, sizeof(title), "Nodes (%d)", a->node_count);

    float gw = nk_window_get_content_region(ctx).w;

    /* search bar */
    nk_layout_row_begin(ctx, NK_STATIC, 24, 2);
    nk_layout_row_push(ctx, 16);
    nk_label(ctx, "\xf0\x9f\x94\x8d", NK_TEXT_LEFT);  /* magnifying glass emoji as icon */
    nk_layout_row_push(ctx, gw - 24);
    nk_edit_string(ctx, NK_EDIT_FIELD, a->search, &a->search_len,
                   (int)sizeof(a->search) - 1, nk_filter_default);
    a->search[a->search_len] = '\0';
    nk_layout_row_end(ctx);

    /* column widths: # | Name | HW | Hop | SNR | RSSI | Msgs | Seen */
    float c_num = 28, c_hw = 80, c_hop = 40, c_snr = 50, c_rssi = 48, c_msgs = 42, c_time = 52;
    float c_name = gw - c_num - c_hw - c_hop - c_snr - c_rssi - c_msgs - c_time - 16;
    if (c_name < 80) c_name = 80;
    if (c_name > 140) c_name = 140;

    /* header row (outside scrolling group) */
    nk_layout_row_begin(ctx, NK_STATIC, 22, 8);
    {
        char lbl[32];
        struct { const char *name; float w; int col; }
            cols[] = {
                {"#", c_num, -1},
                {"Name", c_name, 0}, {"HW", c_hw, 1}, {"Hop", c_hop, 2},
                {"SNR", c_snr, 3}, {"RSSI", c_rssi, 4}, {"Msgs", c_msgs, 6}, {"Seen", c_time, 5}
            };
        for (int c = 0; c < 8; c++) {
            nk_layout_row_push(ctx, cols[c].w);
            if (cols[c].col < 0) {
                nk_label(ctx, cols[c].name, NK_TEXT_RIGHT);
            } else {
                const char *arrow = "";
                if (a->sort_col == cols[c].col)
                    arrow = a->sort_asc ? " ^" : " v";
                snprintf(lbl, sizeof(lbl), "%s%s", cols[c].name, arrow);
                if (nk_button_label(ctx, lbl))
                    node_sort_click(a, cols[c].col);
            }
        }
    }
    nk_layout_row_end(ctx);

    /* scrolling table body */
    float body_h = table_h - 56;  /* account for search bar + header */
    if (body_h < 40) body_h = 40;
    nk_layout_row_dynamic(ctx, body_h, 1);

    if (nk_group_begin(ctx, title, NK_WINDOW_BORDER)) {
        /* sort */
        static MeshNode sorted[MAX_NODES];
        int cnt = a->node_count;
        if (cnt > MAX_NODES) cnt = MAX_NODES;
        memcpy(sorted, a->nodes, cnt * sizeof(MeshNode));
        /* populate msg counts */
        for (int i = 0; i < cnt; i++)
            sorted[i].msg_cnt = node_msg_count(a, sorted[i].num);
        g_sort_col = a->sort_col;
        g_sort_dir = a->sort_asc ? 1 : -1;
        qsort(sorted, cnt, sizeof(MeshNode), node_cmp);

        /* filter by search */
        if (a->search_len > 0) {
            int j = 0;
            for (int i = 0; i < cnt; i++) {
                if (isubstr(sorted[i].long_name, a->search) ||
                    isubstr(sorted[i].short_name, a->search) ||
                    isubstr(sorted[i].id, a->search))
                    sorted[j++] = sorted[i];
            }
            cnt = j;
        }

        /* find selected index */
        int sel_idx = -1;
        for (int i = 0; i < cnt; i++) {
            if (sorted[i].num == a->sel_node) { sel_idx = i; break; }
        }
        a->sel_idx = sel_idx;

        /* rows — eliminate spacing so clicks between rows still hit */
        int row_h = 22;
        float save_spacing_y = ctx->style.window.spacing.y;
        ctx->style.window.spacing.y = 0;
        for (int i = 0; i < cnt; i++) {
            MeshNode *n = &sorted[i];
            bool selected = (n->num == a->sel_node);

            char ts[16];
            fmt_ago(n->last_heard, ts, sizeof(ts));

            char snr_s[16], rssi_s[16], hop_s[8], msg_s[8];
            snprintf(snr_s, sizeof(snr_s), "%.1f", n->snr);
            snprintf(rssi_s, sizeof(rssi_s), "%d", n->rssi);
            snprintf(hop_s, sizeof(hop_s), "%d", n->hops_away);
            snprintf(msg_s, sizeof(msg_s), "%d", n->msg_cnt);

            nk_layout_row_begin(ctx, NK_STATIC, row_h, 8);

            /* color code: green=you, yellow=direct, gray=multi-hop */
            struct nk_color nc;
            if (n->num == a->my_node_num)  nc = nk_rgb(80, 255, 80);
            else if (n->hops_away == 0)    nc = nk_rgb(255, 255, 80);
            else                           nc = nk_rgb(210, 210, 210);

            struct nk_color save_text = ctx->style.selectable.normal.data.color;
            struct nk_color save_hover = ctx->style.selectable.hover.data.color;
            struct nk_color save_pressed = ctx->style.selectable.pressed.data.color;
            struct nk_color save_tn = ctx->style.selectable.text_normal;
            struct nk_color save_th = ctx->style.selectable.text_hover;
            struct nk_color save_tp = ctx->style.selectable.text_pressed;
            struct nk_color save_tan = ctx->style.selectable.text_normal_active;
            struct nk_color save_tah = ctx->style.selectable.text_hover_active;
            struct nk_color save_tap = ctx->style.selectable.text_pressed_active;

            ctx->style.selectable.text_normal = nc;
            ctx->style.selectable.text_hover = nc;
            ctx->style.selectable.text_pressed = nc;
            ctx->style.selectable.text_normal_active = nc;
            ctx->style.selectable.text_hover_active = nc;
            ctx->style.selectable.text_pressed_active = nc;

            /* every cell is selectable for solid click target */
            bool row_clicked = false;
            char row_num[8];
            snprintf(row_num, sizeof(row_num), "%d", i + 1);
            nk_layout_row_push(ctx, c_num);
            { nk_bool s = selected; if (nk_selectable_label(ctx, row_num, NK_TEXT_RIGHT, &s)) row_clicked = true; }
            nk_layout_row_push(ctx, c_name);
            { nk_bool s = selected; if (nk_selectable_label(ctx, n->long_name, NK_TEXT_LEFT, &s)) row_clicked = true; }
            nk_layout_row_push(ctx, c_hw);
            { nk_bool s = selected; if (nk_selectable_label(ctx, hw_model_name(n->hw_model), NK_TEXT_LEFT, &s)) row_clicked = true; }
            nk_layout_row_push(ctx, c_hop);
            { nk_bool s = selected; if (nk_selectable_label(ctx, hop_s, NK_TEXT_RIGHT, &s)) row_clicked = true; }
            nk_layout_row_push(ctx, c_snr);
            { nk_bool s = selected; if (nk_selectable_label(ctx, snr_s, NK_TEXT_RIGHT, &s)) row_clicked = true; }
            nk_layout_row_push(ctx, c_rssi);
            { nk_bool s = selected; if (nk_selectable_label(ctx, rssi_s, NK_TEXT_RIGHT, &s)) row_clicked = true; }
            nk_layout_row_push(ctx, c_msgs);
            { nk_bool s = selected; if (nk_selectable_label(ctx, msg_s, NK_TEXT_RIGHT, &s)) row_clicked = true; }
            nk_layout_row_push(ctx, c_time);
            { nk_bool s = selected; if (nk_selectable_label(ctx, ts, NK_TEXT_RIGHT, &s)) row_clicked = true; }

            /* single click = select, double click = packet detail */
            if (row_clicked) {
                uint32_t now = get_ticks();
                if (a->map_last_click_node == n->num &&
                    now - a->map_last_click_time < 400) {
                    a->show_map_node_pkts = true;
                    a->map_pkt_node = n->num;
                    a->map_last_click_time = 0;
                } else {
                    a->sel_node = n->num;
                    a->map_last_click_time = now;
                    a->map_last_click_node = n->num;
                }
            }

            /* restore style */
            ctx->style.selectable.normal.data.color = save_text;
            ctx->style.selectable.hover.data.color = save_hover;
            ctx->style.selectable.pressed.data.color = save_pressed;
            ctx->style.selectable.text_normal = save_tn;
            ctx->style.selectable.text_hover = save_th;
            ctx->style.selectable.text_pressed = save_tp;
            ctx->style.selectable.text_normal_active = save_tan;
            ctx->style.selectable.text_hover_active = save_tah;
            ctx->style.selectable.text_pressed_active = save_tap;

            nk_layout_row_end(ctx);
        }

        ctx->style.window.spacing.y = save_spacing_y;

        /* scroll to keep selection visible when arrow keys used */
        if (a->scroll_to_sel && sel_idx >= 0) {
            nk_uint scroll_x, scroll_y;
            nk_group_get_scroll(ctx, title, &scroll_x, &scroll_y);
            int row_stride = row_h;
            int sel_top = sel_idx * row_stride;
            int sel_bot = sel_top + row_stride;
            int vis_h = (int)body_h - 8;
            /* scroll down if selection below visible area */
            if (sel_bot > (int)scroll_y + vis_h)
                nk_group_set_scroll(ctx, title, 0, (nk_uint)(sel_bot - vis_h));
            /* scroll up if selection above visible area */
            else if (sel_top < (int)scroll_y)
                nk_group_set_scroll(ctx, title, 0, (nk_uint)sel_top);
            a->scroll_to_sel = false;
        }

        nk_group_end(ctx);
    }
}

static void gui_node_detail(struct nk_context *ctx, App *a, float detail_h) {
    nk_layout_row_dynamic(ctx, detail_h, 1);
    if (nk_group_begin(ctx, "Node Detail", NK_WINDOW_TITLE | NK_WINDOW_BORDER)) {
        MeshNode *n = a->sel_node ? node_find(a, a->sel_node) : NULL;
        if (!n) {
            nk_layout_row_dynamic(ctx, 20, 1);
            nk_label_colored(ctx, "Select a node to view details",
                             NK_TEXT_CENTERED, nk_rgb(100, 100, 100));
            nk_group_end(ctx);
            return;
        }
        char buf[256];

        struct nk_color nc;
        if (n->num == a->my_node_num)  nc = nk_rgb(80, 255, 80);
        else if (n->hops_away == 0)    nc = nk_rgb(255, 255, 80);
        else                           nc = nk_rgb(210, 210, 210);

        /* All info in a compact multi-column row layout */
        float gw = nk_window_get_content_region(ctx).w;
        float col_w = gw / 4.0f - 4;
        if (col_w < 120) col_w = 120;

        /* Row 1: Name, ID, HW, Role */
        nk_layout_row_begin(ctx, NK_STATIC, 18, 4);
        nk_layout_row_push(ctx, col_w);
        snprintf(buf, sizeof(buf), "%s [%s]", n->long_name, n->short_name);
        nk_label_colored(ctx, buf, NK_TEXT_LEFT, nc);
        nk_layout_row_push(ctx, col_w);
        nk_label_colored(ctx, n->id, NK_TEXT_LEFT, nk_rgb(150, 150, 150));
        nk_layout_row_push(ctx, col_w);
        snprintf(buf, sizeof(buf), "HW: %s", hw_model_name(n->hw_model));
        nk_label(ctx, buf, NK_TEXT_LEFT);
        nk_layout_row_push(ctx, col_w);
        snprintf(buf, sizeof(buf), "Role: %s", role_name(n->role));
        nk_label(ctx, buf, NK_TEXT_LEFT);
        nk_layout_row_end(ctx);

        /* Row 2: Radio stats */
        char ts[16];
        fmt_ago(n->last_heard, ts, sizeof(ts));
        nk_layout_row_begin(ctx, NK_STATIC, 18, 4);
        nk_layout_row_push(ctx, col_w);
        snprintf(buf, sizeof(buf), "Hops: %d  SNR: %.1f dB", n->hops_away, n->snr);
        nk_label(ctx, buf, NK_TEXT_LEFT);
        nk_layout_row_push(ctx, col_w);
        snprintf(buf, sizeof(buf), "RSSI: %d dBm  @%s", n->rssi, ts);
        nk_label(ctx, buf, NK_TEXT_LEFT);

        /* Battery with staleness indicator */
        nk_layout_row_push(ctx, col_w);
        if (n->battery_level > 0 || n->voltage > 0.1f) {
            char bts[16];
            if (n->metrics_time) fmt_ago(n->metrics_time, bts, sizeof(bts));
            else snprintf(bts, sizeof(bts), "?");
            snprintf(buf, sizeof(buf), "Batt: %d%% %.2fV (%s)", n->battery_level, n->voltage, bts);
            nk_label(ctx, buf, NK_TEXT_LEFT);
        } else {
            nk_label(ctx, "", NK_TEXT_LEFT);
        }

        /* Uptime */
        nk_layout_row_push(ctx, col_w);
        if (n->uptime) {
            char up[32];
            fmt_uptime(n->uptime, up, sizeof(up));
            snprintf(buf, sizeof(buf), "Up: %s", up);
            nk_label(ctx, buf, NK_TEXT_LEFT);
        } else {
            nk_label(ctx, "", NK_TEXT_LEFT);
        }
        nk_layout_row_end(ctx);

        /* Row 3: Channel util, Air TX, Position, DM button */
        nk_layout_row_begin(ctx, NK_STATIC, 18, 4);
        nk_layout_row_push(ctx, col_w);
        if (n->channel_util > 0 || n->air_util_tx > 0) {
            snprintf(buf, sizeof(buf), "ChUtil: %.1f%%  AirTx: %.1f%%",
                     n->channel_util, n->air_util_tx);
            nk_label(ctx, buf, NK_TEXT_LEFT);
        } else {
            nk_label(ctx, "", NK_TEXT_LEFT);
        }

        nk_layout_row_push(ctx, col_w);
        if (n->has_position) {
            snprintf(buf, sizeof(buf), "Pos: %.5f, %.5f",
                     n->latitude_i / 1e7, n->longitude_i / 1e7);
            nk_label(ctx, buf, NK_TEXT_LEFT);
        } else {
            nk_label(ctx, "Pos: --", NK_TEXT_LEFT);
        }

        nk_layout_row_push(ctx, col_w);
        if (n->has_position) {
            snprintf(buf, sizeof(buf), "Alt: %d m", n->altitude);
            nk_label(ctx, buf, NK_TEXT_LEFT);
        } else {
            nk_label(ctx, "", NK_TEXT_LEFT);
        }

        nk_layout_row_push(ctx, col_w);
        if (n->num != a->my_node_num) {
            if (nk_button_label(ctx, "Direct Message")) {
                a->show_dm = true;
                a->dm_target = n->num;
                a->dm_buf[0] = '\0';
                a->dm_len = 0;
                a->dm_chan = 0;
            }
        } else {
            nk_label(ctx, "", NK_TEXT_LEFT);
        }
        nk_layout_row_end(ctx);

        /* Row 4: Copy buttons */
        nk_layout_row_begin(ctx, NK_STATIC, 20, 4);
        nk_layout_row_push(ctx, col_w);
        if (nk_button_label(ctx, "Copy Node ID")) {
            SDL_SetClipboardText(n->id);
        }
        nk_layout_row_push(ctx, col_w);
        if (n->has_position) {
            if (nk_button_label(ctx, "Copy Position")) {
                snprintf(buf, sizeof(buf), "%.5f, %.5f",
                         n->latitude_i / 1e7, n->longitude_i / 1e7);
                SDL_SetClipboardText(buf);
            }
        } else {
            nk_label(ctx, "", NK_TEXT_LEFT);
        }
        nk_layout_row_push(ctx, col_w);
        if (nk_button_label(ctx, "Copy Info")) {
            char info[512];
            snprintf(info, sizeof(info),
                     "%s [%s] %s\nHW: %s  Role: %s\nHops: %d  SNR: %.1f  RSSI: %d",
                     n->long_name, n->short_name, n->id,
                     hw_model_name(n->hw_model), role_name(n->role),
                     n->hops_away, n->snr, n->rssi);
            SDL_SetClipboardText(info);
        }
        nk_layout_row_push(ctx, col_w);
        if (nk_button_label(ctx, "Telemetry Graph")) {
            a->show_telem = true;
            a->telem_node = n->num;
        }
        nk_layout_row_end(ctx);

        /* Row 5: Public key */
        if (n->has_pubkey) {
            char khex[65];
            key_to_hex(n->public_key, khex, 32);
            nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
            nk_layout_row_push(ctx, col_w);
            { char klbl[80];
              snprintf(klbl, sizeof(klbl), "PubKey: %.16s...", khex);
              nk_label_colored(ctx, klbl, NK_TEXT_LEFT, nk_rgb(150, 150, 150)); }
            nk_layout_row_push(ctx, col_w);
            if (nk_button_label(ctx, "Copy PubKey"))
                SDL_SetClipboardText(khex);
            nk_layout_row_end(ctx);
        }

        nk_group_end(ctx);
    }
}

/* ================================================================
 * Packet Data Export
 * ================================================================ */

static void export_scan_dir(App *a) {
    a->export_entry_count = 0;
    a->export_sel = -1;
    DIR *d = opendir(a->export_dir);
    if (!d) return;
    struct dirent *e;
    while ((e = readdir(d)) && a->export_entry_count < 64) {
        if (strcmp(e->d_name, ".") == 0) continue;
        /* check if it's a directory */
        char full[768];
        snprintf(full, sizeof(full), "%s/%s", a->export_dir, e->d_name);
        struct stat st;
        if (stat(full, &st) != 0) continue;
        if (!S_ISDIR(st.st_mode)) continue;
        int i = a->export_entry_count;
        snprintf(a->export_entries[i], 256, "%s", e->d_name);
        a->export_is_dir[i] = true;
        a->export_entry_count++;
    }
    closedir(d);
    /* sort entries alphabetically */
    for (int i = 0; i < a->export_entry_count - 1; i++) {
        for (int j = i + 1; j < a->export_entry_count; j++) {
            if (strcmp(a->export_entries[i], a->export_entries[j]) > 0) {
                char tmp[256];
                memcpy(tmp, a->export_entries[i], 256);
                memcpy(a->export_entries[i], a->export_entries[j], 256);
                memcpy(a->export_entries[j], tmp, 256);
            }
        }
    }
}

static void export_pkt_csv(App *a) {
    /* generate filename with timestamp */
    time_t now = time(NULL);
    struct tm tm_val;
    localtime_r(&now, &tm_val);
    char path[600];
    snprintf(path, sizeof(path), "%s/meshgui_packets_%04d%02d%02d_%02d%02d%02d.csv",
             a->export_dir, tm_val.tm_year + 1900, tm_val.tm_mon + 1, tm_val.tm_mday,
             tm_val.tm_hour, tm_val.tm_min, tm_val.tm_sec);

    FILE *f = fopen(path, "w");
    if (!f) {
        snprintf(a->export_status, sizeof(a->export_status), "Error: cannot write to %s", path);
        return;
    }

    /* header */
    fprintf(f, "source,seconds_ago,rx_pkts,tx_pkts,relay_pkts,rx_bytes,tx_bytes,relay_bytes\n");

    /* write fine (1s) samples */
    uint32_t now_tick = get_ticks();
    int fn = a->pkt_fine_count;
    int fstart = (fn < PKT_FINE_MAX) ? 0 : a->pkt_fine_head;
    for (int j = 0; j < fn; j++) {
        int idx = (fstart + j) % PKT_FINE_MAX;
        PacketSample *s = &a->pkt_fine[idx];
        float ago = (now_tick - s->time) / 1000.0f;
        fprintf(f, "fine,%.1f,%d,%d,%d,%d,%d,%d\n",
                ago, s->rx_delta, s->tx_delta, s->relay_delta,
                s->rx_bytes, s->tx_bytes, s->relay_bytes);
    }

    /* write coarse (30s) samples */
    int cn = a->pkt_coarse_count;
    int cstart = (cn < PKT_COARSE_MAX) ? 0 : a->pkt_coarse_head;
    for (int j = 0; j < cn; j++) {
        int idx = (cstart + j) % PKT_COARSE_MAX;
        PacketCoarse *c = &a->pkt_coarse[idx];
        float ago = (now_tick - c->time) / 1000.0f;
        fprintf(f, "coarse,%.1f,%d,%d,%d,%d,%d,%d\n",
                ago, c->rx_total, c->tx_total, c->relay_total,
                c->rx_bytes_total, c->tx_bytes_total, c->relay_bytes_total);
    }

    fclose(f);

    int total_rows = fn + cn;
    snprintf(a->export_status, sizeof(a->export_status),
             "Exported %d rows to %s", total_rows, path);
    snprintf(a->status, sizeof(a->status), "Packet data exported to %s", path);
}

/* ================================================================
 * Firmware Flash Helpers
 * ================================================================ */

/* ================================================================
 * BBS GUI Panel
 * ================================================================ */
/* ================================================================
 * BBS Posts Table Dialog
 * ================================================================ */
static void gui_bbs_table(struct nk_context *ctx, App *a) {
    if (!a->show_bbs_table) return;
    float tw = 900, th = 520;
    if (nk_begin(ctx, "BBS Posts", nk_rect(60, 60, tw, th),
                 NK_WINDOW_BORDER | NK_WINDOW_TITLE | NK_WINDOW_MOVABLE |
                 NK_WINDOW_CLOSABLE | NK_WINDOW_SCALABLE)) {

        struct nk_rect bounds = nk_window_get_content_region(ctx);

        /* column widths */
        float col_num   = 30;
        float col_time  = 130;
        float col_auth  = 120;
        float col_node  = 90;
        float col_ch    = 30;
        float col_msg   = bounds.w - col_num - col_time - col_auth - col_node - col_ch - 30;
        if (col_msg < 100) col_msg = 100;

        /* header row */
        nk_layout_row_begin(ctx, NK_STATIC, 20, 6);
        nk_layout_row_push(ctx, col_num);
        nk_label_colored(ctx, "#", NK_TEXT_CENTERED, nk_rgb(200, 200, 200));
        nk_layout_row_push(ctx, col_time);
        nk_label_colored(ctx, "Date / Time", NK_TEXT_LEFT, nk_rgb(200, 200, 200));
        nk_layout_row_push(ctx, col_auth);
        nk_label_colored(ctx, "Author", NK_TEXT_LEFT, nk_rgb(200, 200, 200));
        nk_layout_row_push(ctx, col_node);
        nk_label_colored(ctx, "Node ID", NK_TEXT_LEFT, nk_rgb(200, 200, 200));
        nk_layout_row_push(ctx, col_ch);
        nk_label_colored(ctx, "Ch", NK_TEXT_CENTERED, nk_rgb(200, 200, 200));
        nk_layout_row_push(ctx, col_msg);
        nk_label_colored(ctx, "Message", NK_TEXT_LEFT, nk_rgb(200, 200, 200));
        nk_layout_row_end(ctx);

        /* separator */
        nk_layout_row_dynamic(ctx, 2, 1);
        nk_spacing(ctx, 1);

        /* scrollable post rows */
        nk_layout_row_dynamic(ctx, bounds.h - 60, 1);
        if (nk_group_begin(ctx, "bbs_table_rows", NK_WINDOW_BORDER)) {
            for (int i = a->bbs_count - 1; i >= 0; i--) {
                /* format time */
                char ts[32] = "--";
                if (a->bbs_posts[i].time) {
                    time_t t = (time_t)a->bbs_posts[i].time;
                    struct tm *tm = localtime(&t);
                    if (tm)
                        snprintf(ts, sizeof(ts), "%04d-%02d-%02d %02d:%02d:%02d",
                            tm->tm_year+1900, tm->tm_mon+1, tm->tm_mday,
                            tm->tm_hour, tm->tm_min, tm->tm_sec);
                }

                /* format node id */
                char nid[16] = "local";
                if (a->bbs_posts[i].node_num)
                    snprintf(nid, sizeof(nid), "!%08x", a->bbs_posts[i].node_num);

                /* channel */
                char chstr[8];
                snprintf(chstr, sizeof(chstr), "%d", a->bbs_posts[i].channel);

                /* number */
                char numstr[8];
                snprintf(numstr, sizeof(numstr), "%d", i + 1);

                /* alternate row color */
                struct nk_color row_col = (i % 2 == 0)
                    ? nk_rgb(220, 220, 220) : nk_rgb(180, 210, 255);

                nk_layout_row_begin(ctx, NK_STATIC, 18, 6);
                nk_layout_row_push(ctx, col_num);
                nk_label_colored(ctx, numstr, NK_TEXT_CENTERED, row_col);
                nk_layout_row_push(ctx, col_time);
                nk_label_colored(ctx, ts, NK_TEXT_LEFT, row_col);
                nk_layout_row_push(ctx, col_auth);
                nk_label_colored(ctx, a->bbs_posts[i].author, NK_TEXT_LEFT, nk_rgb(140, 200, 255));
                nk_layout_row_push(ctx, col_node);
                nk_label_colored(ctx, nid, NK_TEXT_LEFT, nk_rgb(160, 160, 160));
                nk_layout_row_push(ctx, col_ch);
                nk_label_colored(ctx, chstr, NK_TEXT_CENTERED, row_col);
                nk_layout_row_push(ctx, col_msg);
                nk_label(ctx, a->bbs_posts[i].text, NK_TEXT_LEFT);
                nk_layout_row_end(ctx);
            }
            if (a->bbs_count == 0) {
                nk_layout_row_dynamic(ctx, 30, 1);
                nk_label(ctx, "No posts yet.", NK_TEXT_CENTERED);
            }
            nk_group_end(ctx);
        }

    } else {
        a->show_bbs_table = false;
    }
    nk_end(ctx);
}

static void gui_bbs(struct nk_context *ctx, App *a) {
    if (!a->show_bbs) return;
    float bw = 720, bh = 640;
    if (nk_begin(ctx, "BBS - Rat Radio", nk_rect(80, 40, bw, bh),
                 NK_WINDOW_BORDER | NK_WINDOW_TITLE | NK_WINDOW_MOVABLE |
                 NK_WINDOW_CLOSABLE | NK_WINDOW_SCALABLE)) {

        struct nk_rect bounds = nk_window_get_content_region(ctx);
        float pw = bounds.w;

        /* ---- header: enable toggle + stats + table button ---- */
        nk_layout_row_dynamic(ctx, 24, 3);
        { nk_bool en = a->bbs_enabled ? nk_true : nk_false;
          if (nk_checkbox_label(ctx, "BBS Enabled", &en)) {
              a->bbs_enabled = en ? true : false;
              /* persist to prefs file */
              char ppath[256];
              const char *home = getenv("HOME");
              if (!home) home = "/tmp";
              snprintf(ppath, sizeof(ppath), "%s/.meshgui", home);
              mkdir(ppath, 0755);
              snprintf(ppath, sizeof(ppath), "%s/.meshgui/prefs.dat", home);
              FILE *pf = fopen(ppath, "rb");
              bool sh = false;
              if (pf) { fread(&sh, sizeof(bool), 1, pf); fclose(pf); }
              pf = fopen(ppath, "wb");
              if (pf) { fwrite(&sh, sizeof(bool), 1, pf); fwrite(&a->bbs_enabled, sizeof(bool), 1, pf); fclose(pf); }
          } }
        { char lbl[64];
          snprintf(lbl, sizeof(lbl), "%d msg | %d visitors", a->bbs_count, a->bbs_visitor_count);
          nk_label(ctx, lbl, NK_TEXT_RIGHT); }
        if (nk_button_label(ctx, "View All")) {
            a->show_bbs_table = true;
            nk_window_show(ctx, "BBS Posts", NK_SHOWN);
            nk_window_set_focus(ctx, "BBS Posts");
        }

        nk_layout_row_dynamic(ctx, 2, 1);
        nk_spacing(ctx, 1);

        /* ---- MESSAGES section ---- */
        nk_layout_row_dynamic(ctx, 20, 1);
        nk_label_colored(ctx, "Messages", NK_TEXT_LEFT, nk_rgb(140, 200, 255));

        float msg_h = bounds.h * 0.40f;
        nk_layout_row_dynamic(ctx, msg_h, 1);
        if (nk_group_begin(ctx, "bbs_posts", NK_WINDOW_BORDER)) {
            for (int i = a->bbs_count - 1; i >= 0; i--) {
                char hdr[128];
                time_t t = (time_t)a->bbs_posts[i].time;
                struct tm *tm = localtime(&t);
                char ts[32] = "?";
                if (tm)
                    snprintf(ts, sizeof(ts), "%02d-%02d %02d:%02d",
                        tm->tm_mon+1, tm->tm_mday, tm->tm_hour, tm->tm_min);
                snprintf(hdr, sizeof(hdr), "#%d [%s] %s", i + 1, ts, a->bbs_posts[i].author);

                if (a->bbs_edit_idx == i) {
                    /* --- editing this post --- */
                    nk_layout_row_dynamic(ctx, 18, 1);
                    nk_label_colored(ctx, hdr, NK_TEXT_LEFT, nk_rgb(255, 200, 100));

                    nk_layout_row_begin(ctx, NK_DYNAMIC, 26, 3);
                    nk_layout_row_push(ctx, 0.70f);
                    nk_edit_string(ctx, NK_EDIT_SIMPLE, a->bbs_edit_buf, &a->bbs_edit_len,
                                   BBS_POST_LEN - 1, nk_filter_default);
                    a->bbs_edit_buf[a->bbs_edit_len] = '\0';
                    nk_layout_row_push(ctx, 0.15f);
                    if (nk_button_label(ctx, "Save")) {
                        snprintf(a->bbs_posts[i].text, BBS_POST_LEN, "%s", a->bbs_edit_buf);
                        bbs_save(a);
                        a->bbs_edit_idx = -1;
                    }
                    nk_layout_row_push(ctx, 0.15f);
                    if (nk_button_label(ctx, "Cancel")) {
                        a->bbs_edit_idx = -1;
                    }
                    nk_layout_row_end(ctx);
                } else {
                    /* --- normal display --- */
                    nk_layout_row_begin(ctx, NK_DYNAMIC, 18, 4);
                    nk_layout_row_push(ctx, 0.55f);
                    nk_label_colored(ctx, hdr, NK_TEXT_LEFT, nk_rgb(140, 200, 255));
                    nk_layout_row_push(ctx, 0.15f);
                    if (nk_button_label(ctx, "Edit")) {
                        a->bbs_edit_idx = i;
                        snprintf(a->bbs_edit_buf, sizeof(a->bbs_edit_buf), "%s", a->bbs_posts[i].text);
                        a->bbs_edit_len = (int)strlen(a->bbs_edit_buf);
                    }
                    nk_layout_row_push(ctx, 0.15f);
                    if (i > 0 && nk_button_label(ctx, "Up")) {
                        typeof(a->bbs_posts[0]) tmp = a->bbs_posts[i];
                        a->bbs_posts[i] = a->bbs_posts[i-1];
                        a->bbs_posts[i-1] = tmp;
                        bbs_save(a);
                    }
                    nk_layout_row_push(ctx, 0.15f);
                    if (nk_button_label(ctx, "Del")) {
                        bbs_delete_post(a, i);
                        if (a->bbs_edit_idx == i) a->bbs_edit_idx = -1;
                    }
                    nk_layout_row_end(ctx);

                    nk_layout_row_dynamic(ctx, 18, 1);
                    nk_label(ctx, a->bbs_posts[i].text, NK_TEXT_LEFT);
                }

                nk_layout_row_dynamic(ctx, 3, 1);
                nk_spacing(ctx, 1);
            }
            nk_group_end(ctx);
        }

        /* ---- compose new post ---- */
        nk_layout_row_begin(ctx, NK_STATIC, 28, 3);
        nk_layout_row_push(ctx, 60);
        nk_label(ctx, "Post:", NK_TEXT_LEFT);
        nk_layout_row_push(ctx, pw - 160);
        nk_edit_string(ctx, NK_EDIT_SIMPLE, a->bbs_compose, &a->bbs_compose_len,
                       BBS_POST_LEN - 1, nk_filter_default);
        a->bbs_compose[a->bbs_compose_len] = '\0';
        nk_layout_row_push(ctx, 70);
        if (nk_button_label(ctx, "Add")) {
            if (a->bbs_compose_len > 0) {
                const char *me = node_name(a, a->my_node_num);
                bbs_add_post(a, me, a->bbs_compose);
                a->bbs_compose[0] = '\0';
                a->bbs_compose_len = 0;
            }
        }
        nk_layout_row_end(ctx);

        nk_layout_row_dynamic(ctx, 6, 1);
        nk_spacing(ctx, 1);

        /* ---- VISITORS section ---- */
        nk_layout_row_dynamic(ctx, 20, 1);
        nk_label_colored(ctx, "Recent Visitors (nodes that sent BBS commands)",
                         NK_TEXT_LEFT, nk_rgb(140, 200, 255));

        float vis_h = bounds.h * 0.25f;
        nk_layout_row_dynamic(ctx, vis_h, 1);
        if (nk_group_begin(ctx, "bbs_visitors", NK_WINDOW_BORDER)) {
            for (int i = 0; i < a->bbs_visitor_count; i++) {
                const char *vname = node_name(a, a->bbs_visitors[i].node_num);
                char vhdr[160];
                time_t vt = (time_t)a->bbs_visitors[i].last_time;
                struct tm *vtm = localtime(&vt);
                char vts[32] = "?";
                if (vtm)
                    snprintf(vts, sizeof(vts), "%02d-%02d %02d:%02d",
                        vtm->tm_mon+1, vtm->tm_mday, vtm->tm_hour, vtm->tm_min);
                snprintf(vhdr, sizeof(vhdr), "%s [%s] last: %s",
                         vname, vts, a->bbs_visitors[i].last_cmd);

                nk_layout_row_begin(ctx, NK_DYNAMIC, 20, 2);
                nk_layout_row_push(ctx, 0.80f);
                nk_label(ctx, vhdr, NK_TEXT_LEFT);
                nk_layout_row_push(ctx, 0.20f);
                { char rbtn[16];
                  snprintf(rbtn, sizeof(rbtn), "Reply##v%d", i);
                  if (nk_button_label(ctx, rbtn)) {
                      a->bbs_reply_idx = i;
                      a->bbs_reply_buf[0] = '\0';
                      a->bbs_reply_len = 0;
                  }
                }
                nk_layout_row_end(ctx);

                /* inline reply box if this visitor is selected */
                if (a->bbs_reply_idx == i) {
                    nk_layout_row_begin(ctx, NK_DYNAMIC, 26, 3);
                    nk_layout_row_push(ctx, 0.10f);
                    nk_label(ctx, "  >>", NK_TEXT_LEFT);
                    nk_layout_row_push(ctx, 0.70f);
                    nk_edit_string(ctx, NK_EDIT_SIMPLE, a->bbs_reply_buf, &a->bbs_reply_len,
                                   (int)sizeof(a->bbs_reply_buf) - 1, nk_filter_default);
                    a->bbs_reply_buf[a->bbs_reply_len] = '\0';
                    nk_layout_row_push(ctx, 0.20f);
                    if (nk_button_label(ctx, "Send")) {
                        if (a->bbs_reply_len > 0) {
                            send_text_message(a, a->bbs_reply_buf,
                                a->bbs_visitors[i].node_num,
                                a->bbs_visitors[i].channel);
                            fprintf(stderr, "bbs: admin reply to %s: %s\n", vname, a->bbs_reply_buf);
                            a->bbs_reply_idx = -1;
                        }
                    }
                    nk_layout_row_end(ctx);
                }
            }
            if (a->bbs_visitor_count == 0) {
                nk_layout_row_dynamic(ctx, 20, 1);
                nk_label(ctx, "No visitors yet.", NK_TEXT_CENTERED);
            }
            nk_group_end(ctx);
        }

        nk_layout_row_dynamic(ctx, 6, 1);
        nk_spacing(ctx, 1);

        /* ---- COMMAND SETTINGS ---- */
        nk_layout_row_dynamic(ctx, 24, 2);
        { nk_bool ss = a->bbs_show_settings;
          nk_checkbox_label(ctx, "Command Settings", &ss);
          a->bbs_show_settings = ss; }
        if (a->bbs_show_settings) {
            nk_label(ctx, "", NK_TEXT_LEFT);
        } else {
            nk_label(ctx, "(click to expand)", NK_TEXT_LEFT);
        }

        if (a->bbs_show_settings) {
            for (int i = 0; i < BBS_CMD_COUNT; i++) {
                nk_layout_row_begin(ctx, NK_STATIC, 24, 3);
                nk_layout_row_push(ctx, 60);
                nk_label(ctx, bbs_cmd_labels[i], NK_TEXT_LEFT);
                nk_layout_row_push(ctx, 140);
                nk_edit_string(ctx, NK_EDIT_SIMPLE, a->bbs_cmd[i], &a->bbs_cmd_len[i],
                               BBS_CMD_LEN - 1, nk_filter_default);
                a->bbs_cmd[i][a->bbs_cmd_len[i]] = '\0';
                nk_layout_row_push(ctx, 120);
                { char def[32];
                  snprintf(def, sizeof(def), "(default: %s)", bbs_cmd_defaults[i]);
                  nk_label_colored(ctx, def, NK_TEXT_LEFT, nk_rgb(120, 120, 120)); }
                nk_layout_row_end(ctx);
            }

            nk_layout_row_begin(ctx, NK_STATIC, 30, 3);
            nk_layout_row_push(ctx, 60);
            nk_label(ctx, "", NK_TEXT_LEFT);
            nk_layout_row_push(ctx, 100);
            if (nk_button_label(ctx, "Save")) {
                bbs_cmd_save(a);
            }
            nk_layout_row_push(ctx, 100);
            if (nk_button_label(ctx, "Defaults")) {
                bbs_cmd_init(a);
                bbs_cmd_save(a);
            }
            nk_layout_row_end(ctx);
        }

    } else {
        a->show_bbs = false;
    }
    nk_end(ctx);
}

static void gui_pkt_export(struct nk_context *ctx, App *a) {
    if (!a->show_pkt_export) return;

    struct nk_rect rect = nk_rect(200, 150, 520, 420);
    if (nk_begin(ctx, "Export Packet Data", rect,
                 NK_WINDOW_TITLE | NK_WINDOW_BORDER | NK_WINDOW_MOVABLE | NK_WINDOW_CLOSABLE)) {

        /* current path display */
        nk_layout_row_dynamic(ctx, 20, 1);
        nk_label(ctx, "Save to:", NK_TEXT_LEFT);

        nk_layout_row_begin(ctx, NK_STATIC, 28, 2);
        float pw = nk_window_get_content_region(ctx).w;
        nk_layout_row_push(ctx, pw - 50);
        nk_label_colored(ctx, a->export_dir, NK_TEXT_LEFT, nk_rgb(80, 200, 255));
        nk_layout_row_push(ctx, 40);
        if (nk_button_label(ctx, "Up")) {
            /* go to parent directory */
            char *last = strrchr(a->export_dir, '/');
            if (last && last != a->export_dir) {
                *last = '\0';
            } else if (last == a->export_dir) {
                a->export_dir[1] = '\0'; /* root */
            }
            export_scan_dir(a);
        }
        nk_layout_row_end(ctx);

        /* directory listing */
        nk_layout_row_dynamic(ctx, 220, 1);
        if (nk_group_begin(ctx, "DirList", NK_WINDOW_BORDER)) {
            for (int i = 0; i < a->export_entry_count; i++) {
                nk_layout_row_dynamic(ctx, 22, 1);
                char label[260];
                snprintf(label, sizeof(label), "[dir] %s", a->export_entries[i]);
                if (nk_select_label(ctx, label, NK_TEXT_LEFT, a->export_sel == i)) {
                    if (a->export_sel == i) {
                        /* double-click: navigate into directory */
                        char newpath[512];
                        if (strcmp(a->export_entries[i], "..") == 0) {
                            char *last2 = strrchr(a->export_dir, '/');
                            if (last2 && last2 != a->export_dir) {
                                *last2 = '\0';
                            } else if (last2 == a->export_dir) {
                                a->export_dir[1] = '\0';
                            }
                        } else if (strcmp(a->export_dir, "/") == 0) {
                            snprintf(newpath, sizeof(newpath), "/%s", a->export_entries[i]);
                            snprintf(a->export_dir, sizeof(a->export_dir), "%s", newpath);
                        } else {
                            snprintf(newpath, sizeof(newpath), "%s/%s",
                                     a->export_dir, a->export_entries[i]);
                            snprintf(a->export_dir, sizeof(a->export_dir), "%s", newpath);
                        }
                        export_scan_dir(a);
                    } else {
                        a->export_sel = i;
                    }
                }
            }
            if (a->export_entry_count == 0) {
                nk_layout_row_dynamic(ctx, 22, 1);
                nk_label_colored(ctx, "(no subdirectories)", NK_TEXT_CENTERED, nk_rgb(100, 100, 100));
            }
            nk_group_end(ctx);
        }

        /* status message */
        if (a->export_status[0]) {
            nk_layout_row_dynamic(ctx, 18, 1);
            struct nk_color sc = (strncmp(a->export_status, "Error", 5) == 0)
                                 ? nk_rgb(255, 80, 80) : nk_rgb(80, 255, 80);
            nk_label_colored(ctx, a->export_status, NK_TEXT_LEFT, sc);
        }

        /* buttons */
        nk_layout_row_dynamic(ctx, 30, 2);
        if (nk_button_label(ctx, "Export Here")) {
            export_pkt_csv(a);
        }
        if (nk_button_label(ctx, "Cancel")) {
            a->show_pkt_export = false;
            a->export_status[0] = '\0';
        }

    } else {
        /* window was closed via X button */
        a->show_pkt_export = false;
        a->export_status[0] = '\0';
    }
    nk_end(ctx);
}

/* ================================================================
 * Relay Log Dialog
 * ================================================================ */
static void gui_relay_log(struct nk_context *ctx, App *a) {
    if (!a->show_relay_log) return;

    float dw = 1100, dh = 540;
    struct nk_rect bounds = nk_rect(80, 70, dw, dh);

    if (nk_begin(ctx, "Packet Log", bounds,
                 NK_WINDOW_TITLE | NK_WINDOW_BORDER | NK_WINDOW_MOVABLE |
                 NK_WINDOW_CLOSABLE | NK_WINDOW_NO_SCROLLBAR)) {

        float iw = dw - 32;

        /* 10 columns: Relay | Enc | Time | From | To | Type | Ch | SNR | RSSI | Hops */
        float cols[] = {
            iw * 0.06f,   /* Relay   */
            iw * 0.06f,   /* Enc     */
            iw * 0.11f,   /* Time    */
            iw * 0.15f,   /* From    */
            iw * 0.15f,   /* To      */
            iw * 0.09f,   /* Type    */
            iw * 0.05f,   /* Ch      */
            iw * 0.09f,   /* SNR     */
            iw * 0.09f,   /* RSSI    */
            iw * 0.11f,   /* Hops    */
        };
        struct nk_color hdr_col = nk_rgb(200, 210, 220);

        /* summary line */
        nk_layout_row_dynamic(ctx, 24, 1);
        { char sum[128];
          snprintf(sum, sizeof(sum), "%d packets  |  %d relayed by this node",
                   a->relay_log_count, a->relay_count);
          nk_label_colored(ctx, sum, NK_TEXT_LEFT, nk_rgb(160, 180, 200)); }

        /* table header */
        nk_layout_row(ctx, NK_STATIC, 22, 10, cols);
        nk_label_colored(ctx, "Relay",  NK_TEXT_LEFT,  hdr_col);
        nk_label_colored(ctx, "Enc",    NK_TEXT_LEFT,  hdr_col);
        nk_label_colored(ctx, "Time",   NK_TEXT_LEFT,  hdr_col);
        nk_label_colored(ctx, "From",   NK_TEXT_LEFT,  hdr_col);
        nk_label_colored(ctx, "To",     NK_TEXT_LEFT,  hdr_col);
        nk_label_colored(ctx, "Type",   NK_TEXT_LEFT,  hdr_col);
        nk_label_colored(ctx, "Ch",     NK_TEXT_LEFT,  hdr_col);
        nk_label_colored(ctx, "SNR",    NK_TEXT_RIGHT, hdr_col);
        nk_label_colored(ctx, "RSSI",   NK_TEXT_RIGHT, hdr_col);
        nk_label_colored(ctx, "Hops",   NK_TEXT_RIGHT, hdr_col);

        /* scrollable table body */
        float body_h = dh - 110;
        nk_layout_row_static(ctx, body_h, (int)iw, 1);
        if (nk_group_begin(ctx, "RelayTable", NK_WINDOW_BORDER)) {
            for (int i = a->relay_log_count - 1; i >= 0; i--) {
                int ri = (a->relay_log_head - 1 - (a->relay_log_count - 1 - i) + RELAY_LOG_MAX * 2) % RELAY_LOG_MAX;
                RelayEntry *re = &a->relay_log[ri];

                /* row color: green tint for relayed, normal for received-only */
                struct nk_color row_col = re->is_relay
                    ? nk_rgb(100, 220, 100)   /* green = we relayed */
                    : nk_rgb(170, 170, 170);  /* grey  = received only */

                nk_layout_row(ctx, NK_STATIC, 20, 10, cols);

                /* relay indicator */
                nk_label_colored(ctx, re->is_relay ? "YES" : "--",
                                 NK_TEXT_LEFT, row_col);

                /* encryption indicator — clickable for all unencrypted packets */
                if (!re->encrypted) {
                    nk_style_push_color(ctx, &ctx->style.button.text_normal, nk_rgb(60, 200, 255));
                    nk_style_push_color(ctx, &ctx->style.button.text_hover, nk_rgb(120, 230, 255));
                    nk_style_push_style_item(ctx, &ctx->style.button.normal, nk_style_item_color(nk_rgba(0,0,0,0)));
                    nk_style_push_style_item(ctx, &ctx->style.button.hover, nk_style_item_color(nk_rgba(40,40,60,255)));
                    nk_style_push_style_item(ctx, &ctx->style.button.active, nk_style_item_color(nk_rgba(0,0,0,0)));
                    if (nk_button_label(ctx, "PLAIN"))
                        a->relay_payload_idx = ri;
                    nk_style_pop_style_item(ctx);
                    nk_style_pop_style_item(ctx);
                    nk_style_pop_style_item(ctx);
                    nk_style_pop_color(ctx);
                    nk_style_pop_color(ctx);
                } else {
                    nk_label_colored(ctx, "ENC", NK_TEXT_LEFT, nk_rgb(255, 100, 100));
                }

                /* time */
                char tbuf[24];
                fmt_datetime(re->time, tbuf, sizeof(tbuf));
                nk_label_colored(ctx, tbuf, NK_TEXT_LEFT, row_col);

                /* from */
                char from_name[64];
                snprintf(from_name, sizeof(from_name), "%s", node_name(a, re->from_num));
                nk_label_colored(ctx, from_name, NK_TEXT_LEFT, row_col);

                /* to */
                char to_name[64];
                if (re->to_num == 0xFFFFFFFF)
                    snprintf(to_name, sizeof(to_name), "^all");
                else
                    snprintf(to_name, sizeof(to_name), "%s", node_name(a, re->to_num));
                nk_label_colored(ctx, to_name, NK_TEXT_LEFT, row_col);

                /* type */
                const char *tname = portnum_name(re->portnum);
                nk_label_colored(ctx, re->portnum ? tname : "ENC",
                                 NK_TEXT_LEFT, row_col);

                /* channel */
                char chbuf[8];
                snprintf(chbuf, sizeof(chbuf), "%d", re->channel);
                nk_label_colored(ctx, chbuf, NK_TEXT_LEFT, row_col);

                /* snr */
                char sbuf[16];
                snprintf(sbuf, sizeof(sbuf), "%.1f", re->snr);
                nk_label_colored(ctx, sbuf, NK_TEXT_RIGHT, row_col);

                /* rssi */
                char rbuf[16];
                snprintf(rbuf, sizeof(rbuf), "%d", re->rssi);
                nk_label_colored(ctx, rbuf, NK_TEXT_RIGHT, row_col);

                /* hops used/total */
                char hbuf[24];
                if (re->hop_start > 0)
                    snprintf(hbuf, sizeof(hbuf), "%d/%d",
                             re->hop_start - re->hop_limit, re->hop_start);
                else if (re->hop_limit > 0)
                    snprintf(hbuf, sizeof(hbuf), "?/%d", re->hop_limit);
                else
                    snprintf(hbuf, sizeof(hbuf), "0");
                nk_label_colored(ctx, hbuf, NK_TEXT_RIGHT, row_col);
            }
            nk_group_end(ctx);
        }

    } else {
        a->show_relay_log = false;
    }
    nk_end(ctx);

    /* payload preview popup */
    if (a->relay_payload_idx >= 0) {
        RelayEntry *re = &a->relay_log[a->relay_payload_idx];
        struct nk_rect pbounds = nk_rect(220, 130, 500, 280);
        if (nk_begin(ctx, "Payload", pbounds,
                     NK_WINDOW_TITLE | NK_WINDOW_BORDER | NK_WINDOW_MOVABLE |
                     NK_WINDOW_CLOSABLE | NK_WINDOW_NO_SCROLLBAR)) {
            nk_layout_row_dynamic(ctx, 20, 1);
            char hdr[128];
            snprintf(hdr, sizeof(hdr), "From: %s  ->  %s",
                     node_name(a, re->from_num),
                     re->to_num == 0xFFFFFFFF ? "^all" : node_name(a, re->to_num));
            nk_label_colored(ctx, hdr, NK_TEXT_LEFT, nk_rgb(180, 200, 220));

            nk_layout_row_dynamic(ctx, 20, 1);
            nk_label(ctx, "Decoded payload (unencrypted):", NK_TEXT_LEFT);

            nk_layout_row_dynamic(ctx, 150, 1);
            nk_label_wrap(ctx, re->payload_preview);

            nk_layout_row_dynamic(ctx, 28, 2);
            if (nk_button_label(ctx, "Copy")) {
                char clipbuf[512];
                snprintf(clipbuf, sizeof(clipbuf), "From: %s -> %s\n%s",
                         node_name(a, re->from_num),
                         re->to_num == 0xFFFFFFFF ? "^all" : node_name(a, re->to_num),
                         re->payload_preview);
                SDL_SetClipboardText(clipbuf);
            }
            if (nk_button_label(ctx, "Close"))
                a->relay_payload_idx = -1;
        } else {
            a->relay_payload_idx = -1;
        }
        nk_end(ctx);
    }
}

/* ================================================================
 * Telemetry Graph Popup
 * ================================================================ */
static void gui_telem_popup(struct nk_context *ctx, App *a) {
    if (!a->show_telem) return;

    float pw = 700, ph = 520;
    struct nk_rect bounds = nk_rect(
        (WIN_W - pw) / 2, (WIN_H - ph) / 2, pw, ph);

    if (nk_begin(ctx, "Telemetry", bounds,
                 NK_WINDOW_TITLE | NK_WINDOW_BORDER | NK_WINDOW_MOVABLE |
                 NK_WINDOW_CLOSABLE | NK_WINDOW_NO_SCROLLBAR)) {

        MeshNode *n = node_find(a, a->telem_node);
        if (!n) {
            nk_layout_row_dynamic(ctx, 30, 1);
            nk_label(ctx, "Node not found", NK_TEXT_CENTERED);
            nk_end(ctx);
            return;
        }

        /* header: node name + request button */
        nk_layout_row_begin(ctx, NK_STATIC, 22, 2);
        nk_layout_row_push(ctx, pw - 160);
        {
            char hdr[128];
            char bts[16] = "never";
            if (n->metrics_time) fmt_ago(n->metrics_time, bts, sizeof(bts));
            snprintf(hdr, sizeof(hdr), "%s [%s]  (last update: %s)", n->long_name, n->short_name, bts);
            nk_label_colored(ctx, hdr, NK_TEXT_LEFT, nk_rgb(200, 220, 255));
        }
        nk_layout_row_push(ctx, 130);
        if (nk_button_label(ctx, "Request Update")) {
            send_admin_get_metrics(a, a->telem_node);
            snprintf(a->telem_status, sizeof(a->telem_status),
                     "Requesting telemetry from %s...", n->long_name);
            a->telem_req_time = (uint32_t)time(NULL);
            a->telem_req_node = a->telem_node;
        }
        nk_layout_row_end(ctx);

        /* status feedback */
        if (a->telem_status[0]) {
            uint32_t elapsed = (uint32_t)time(NULL) - a->telem_req_time;
            if (elapsed > 30) {
                snprintf(a->telem_status, sizeof(a->telem_status),
                         "No response after 30s. Node may be out of range.");
            }
            nk_layout_row_dynamic(ctx, 16, 1);
            struct nk_color sc = elapsed > 30 ? nk_rgb(220, 80, 80) : nk_rgb(255, 220, 60);
            nk_label_colored(ctx, a->telem_status, NK_TEXT_LEFT, sc);
        }

        /* metric toggle buttons + time filter */
        nk_layout_row_dynamic(ctx, 26, 6);
        {
            struct nk_style_button on = ctx->style.button;
            on.normal = nk_style_item_color(nk_rgb(60, 90, 130));
            on.hover  = nk_style_item_color(nk_rgb(70, 100, 140));
            on.text_normal = nk_rgb(255, 255, 255);

            if (nk_button_label_styled(ctx, a->telem_show_batt ? &on : &ctx->style.button, "Battery%"))
                a->telem_show_batt = !a->telem_show_batt;
            if (nk_button_label_styled(ctx, a->telem_show_volt ? &on : &ctx->style.button, "Voltage"))
                a->telem_show_volt = !a->telem_show_volt;
            if (nk_button_label_styled(ctx, a->telem_show_chan ? &on : &ctx->style.button, "ChUtil%"))
                a->telem_show_chan = !a->telem_show_chan;
            if (nk_button_label_styled(ctx, a->telem_show_air ? &on : &ctx->style.button, "AirTx%"))
                a->telem_show_air = !a->telem_show_air;

            /* spacer */
            nk_label(ctx, "", NK_TEXT_LEFT);

            /* time filter dropdown */
            static const char *tnames[] = {"5 min","30 min","1 hour","24 hours","1 week"};
            if (nk_combo_begin_label(ctx, tnames[a->telem_time_filter], nk_vec2(110, 150))) {
                nk_layout_row_dynamic(ctx, 22, 1);
                for (int i = 0; i < 5; i++) {
                    if (nk_combo_item_label(ctx, tnames[i], NK_TEXT_LEFT))
                        a->telem_time_filter = i;
                }
                nk_combo_end(ctx);
            }
        }

        /* gather data */
        TelemHistory *th = telem_find(a, a->telem_node);
        int n_active = (a->telem_show_batt?1:0) + (a->telem_show_volt?1:0) +
                       (a->telem_show_chan?1:0) + (a->telem_show_air?1:0);

        if (!th || th->count == 0) {
            nk_layout_row_dynamic(ctx, 30, 1);
            nk_label(ctx, "No telemetry data recorded yet.", NK_TEXT_CENTERED);
        } else if (n_active == 0) {
            nk_layout_row_dynamic(ctx, 30, 1);
            nk_label(ctx, "Select a metric above to graph.", NK_TEXT_CENTERED);
        } else {
            /* filter by time window */
            uint32_t now = (uint32_t)time(NULL);
            uint32_t cutoff = now - (uint32_t)sig_filter_seconds(a->telem_time_filter);

            /* collect visible samples */
            int vis_count = 0;
            int vis_idx[TELEM_MAX_SAMPLES];
            for (int i = 0; i < th->count; i++) {
                int idx = (th->head - th->count + i + TELEM_MAX_SAMPLES) % TELEM_MAX_SAMPLES;
                if (th->samples[idx].time >= cutoff) {
                    vis_idx[vis_count++] = idx;
                }
            }

            if (vis_count < 2) {
                nk_layout_row_dynamic(ctx, 30, 1);
                nk_label(ctx, "Not enough data in this time range.", NK_TEXT_CENTERED);
            } else {
                /* find min/max for each active metric for Y-axis scaling */
                float batt_min=100,batt_max=0, volt_min=10,volt_max=0;
                float chan_min=100,chan_max=0, air_min=100,air_max=0;
                uint32_t t_min = UINT32_MAX, t_max = 0;
                for (int i = 0; i < vis_count; i++) {
                    TelemSample *s = &th->samples[vis_idx[i]];
                    if (s->time < t_min) t_min = s->time;
                    if (s->time > t_max) t_max = s->time;
                    if (a->telem_show_batt) {
                        if (s->battery < batt_min) batt_min = (float)s->battery;
                        if (s->battery > batt_max) batt_max = (float)s->battery;
                    }
                    if (a->telem_show_volt) {
                        if (s->voltage < volt_min) volt_min = s->voltage;
                        if (s->voltage > volt_max) volt_max = s->voltage;
                    }
                    if (a->telem_show_chan) {
                        if (s->chan_util < chan_min) chan_min = s->chan_util;
                        if (s->chan_util > chan_max) chan_max = s->chan_util;
                    }
                    if (a->telem_show_air) {
                        if (s->air_util < air_min) air_min = s->air_util;
                        if (s->air_util > air_max) air_max = s->air_util;
                    }
                }

                /* normalize all metrics to 0-1 range for combined graph */
                /* ensure non-zero ranges */
                if (batt_max - batt_min < 1) { batt_min -= 0.5f; batt_max += 0.5f; }
                if (volt_max - volt_min < 0.01f) { volt_min -= 0.05f; volt_max += 0.05f; }
                if (chan_max - chan_min < 0.1f) { chan_min -= 0.5f; chan_max += 0.5f; }
                if (air_max - air_min < 0.1f) { air_min -= 0.5f; air_max += 0.5f; }
                float t_range = (float)(t_max - t_min);
                if (t_range < 1) t_range = 1;

                /* Y-axis labels on left */
                nk_layout_row_dynamic(ctx, 14, 1);
                {
                    char ylbl[128] = "";
                    int off = 0;
                    if (a->telem_show_batt)
                        off += snprintf(ylbl+off, sizeof(ylbl)-off, "Batt:%.0f-%.0f%%  ", batt_min, batt_max);
                    if (a->telem_show_volt)
                        off += snprintf(ylbl+off, sizeof(ylbl)-off, "Volt:%.2f-%.2fV  ", volt_min, volt_max);
                    if (a->telem_show_chan)
                        off += snprintf(ylbl+off, sizeof(ylbl)-off, "ChUtil:%.1f-%.1f%%  ", chan_min, chan_max);
                    if (a->telem_show_air)
                        off += snprintf(ylbl+off, sizeof(ylbl)-off, "AirTx:%.1f-%.1f%%", air_min, air_max);
                    (void)off;
                    nk_label_colored(ctx, ylbl, NK_TEXT_LEFT, nk_rgb(150, 150, 150));
                }

                /* graph area */
                float chart_h = 320;
                nk_layout_row_dynamic(ctx, chart_h, 1);
                struct nk_rect gbounds;
                if (nk_widget(&gbounds, ctx) != NK_WIDGET_INVALID) {
                    struct nk_command_buffer *canvas = nk_window_get_canvas(ctx);
                    nk_fill_rect(canvas, gbounds, 0, nk_rgb(20, 20, 30));

                    struct nk_color colors[4] = {
                        nk_rgb(80, 220, 80),   /* battery: green */
                        nk_rgb(255, 180, 60),  /* voltage: orange */
                        nk_rgb(60, 180, 220),  /* chan_util: blue */
                        nk_rgb(220, 80, 220),  /* air_util: magenta */
                    };

                    /* draw each active metric */
                    for (int metric = 0; metric < 4; metric++) {
                        bool active = false;
                        float m_min = 0, m_range = 1;
                        switch (metric) {
                        case 0: active = a->telem_show_batt; m_min = batt_min; m_range = batt_max - batt_min; break;
                        case 1: active = a->telem_show_volt; m_min = volt_min; m_range = volt_max - volt_min; break;
                        case 2: active = a->telem_show_chan; m_min = chan_min; m_range = chan_max - chan_min; break;
                        case 3: active = a->telem_show_air; m_min = air_min; m_range = air_max - air_min; break;
                        }
                        if (!active || m_range < 0.0001f) continue;

                        float prev_x = 0, prev_y = 0;
                        bool has_prev = false;
                        for (int i = 0; i < vis_count; i++) {
                            TelemSample *s = &th->samples[vis_idx[i]];
                            float x = gbounds.x + gbounds.w * ((float)(s->time - t_min) / t_range);
                            float val = 0;
                            switch (metric) {
                            case 0: val = (float)s->battery; break;
                            case 1: val = s->voltage; break;
                            case 2: val = s->chan_util; break;
                            case 3: val = s->air_util; break;
                            }
                            float y = gbounds.y + gbounds.h * (1.0f - (val - m_min) / m_range);
                            if (has_prev)
                                nk_stroke_line(canvas, prev_x, prev_y, x, y, 1.5f, colors[metric]);
                            prev_x = x; prev_y = y; has_prev = true;
                        }
                    }
                }

                /* X-axis time labels */
                nk_layout_row_dynamic(ctx, 14, 3);
                {
                    char t1[24], t2[24], t3[24];
                    fmt_datetime(t_min, t1, sizeof(t1));
                    fmt_datetime((t_min + t_max) / 2, t2, sizeof(t2));
                    fmt_datetime(t_max, t3, sizeof(t3));
                    nk_label_colored(ctx, t1, NK_TEXT_LEFT, nk_rgb(120, 120, 120));
                    nk_label_colored(ctx, t2, NK_TEXT_CENTERED, nk_rgb(120, 120, 120));
                    nk_label_colored(ctx, t3, NK_TEXT_RIGHT, nk_rgb(120, 120, 120));
                }

                /* legend */
                nk_layout_row_dynamic(ctx, 14, 1);
                {
                    char leg[128];
                    snprintf(leg, sizeof(leg),
                             "Batt=green  Volt=orange  ChUtil=blue  AirTx=magenta  |  %d pts",
                             vis_count);
                    nk_label_colored(ctx, leg, NK_TEXT_CENTERED, nk_rgb(100, 100, 100));
                }
            }
        }
    } else {
        a->show_telem = false;
    }
    nk_end(ctx);
}

static void gui_dm_dialog(struct nk_context *ctx, App *a) {
    if (!a->show_dm) return;

    const char *target_name = node_name(a, a->dm_target);

    char win_title[80];
    snprintf(win_title, sizeof(win_title), "DM to %s", target_name);

    struct nk_rect dm_rect = nk_rect(300, 250, 400, 190);
    if (nk_begin(ctx, "DM", dm_rect,
                 NK_WINDOW_TITLE | NK_WINDOW_BORDER | NK_WINDOW_MOVABLE | NK_WINDOW_CLOSABLE)) {

        /* target label */
        nk_layout_row_dynamic(ctx, 22, 1);
        nk_label_colored(ctx, win_title, NK_TEXT_CENTERED, nk_rgb(255, 180, 255));

        /* text input */
        nk_layout_row_dynamic(ctx, 30, 1);
        nk_edit_string(ctx, NK_EDIT_FIELD | NK_EDIT_SIG_ENTER,
                       a->dm_buf, &a->dm_len,
                       (int)sizeof(a->dm_buf) - 1, nk_filter_default);

        /* channel + buttons */
        nk_layout_row_dynamic(ctx, 8, 1);
        nk_spacing(ctx, 1);

        {
            nk_layout_row_begin(ctx, NK_STATIC, 30, 3);

            /* channel dropdown */
            nk_layout_row_push(ctx, 120);
            {
                const char *cur = (a->chan_count > 0 && a->dm_chan < a->chan_count)
                    ? a->channels[a->dm_chan].name : "Ch 0";
                if (nk_combo_begin_label(ctx, cur, nk_vec2(120, 200))) {
                    nk_layout_row_dynamic(ctx, 22, 1);
                    if (a->chan_count > 0) {
                        for (int i = 0; i < a->chan_count; i++) {
                            if (nk_combo_item_label(ctx, a->channels[i].name, NK_TEXT_LEFT))
                                a->dm_chan = i;
                        }
                    } else {
                        if (nk_combo_item_label(ctx, "Ch 0", NK_TEXT_LEFT))
                            a->dm_chan = 0;
                    }
                    nk_combo_end(ctx);
                }
            }

            nk_layout_row_push(ctx, 120);
            if (nk_button_label(ctx, "Send") && a->dm_len > 0) {
                a->dm_buf[a->dm_len] = '\0';
                send_text_message(a, a->dm_buf, a->dm_target, a->dm_chan);
                a->dm_buf[0] = '\0';
                a->dm_len = 0;
                a->show_dm = false;
            }

            nk_layout_row_push(ctx, 120);
            if (nk_button_label(ctx, "Cancel"))
                a->show_dm = false;

            nk_layout_row_end(ctx);
        }
    } else {
        /* closed via X */
        a->show_dm = false;
    }
    nk_end(ctx);
}

static void gui_preferences(struct nk_context *ctx, App *a) {
    if (!a->show_prefs) return;

    float pw = 740, ph = 720;
    struct nk_rect pref_rect = nk_rect((WIN_W - pw) / 2, (WIN_H - ph) / 2, pw, ph);
    if (nk_begin(ctx, "Radio Settings", pref_rect,
                 NK_WINDOW_TITLE | NK_WINDOW_BORDER | NK_WINDOW_MOVABLE |
                 NK_WINDOW_CLOSABLE | NK_WINDOW_SCALABLE)) {
        char buf[128];
        float lw = 160;  /* label column width */
        float vw = pw - lw - 40; /* value column width */

        /* ============ DEVICE CONFIG ============ */
        nk_layout_row_dynamic(ctx, 22, 1);
        nk_label_colored(ctx, "Device", NK_TEXT_CENTERED, nk_rgb(140, 200, 255));

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Role:", NK_TEXT_RIGHT);
        nk_layout_row_push(ctx, vw);
        nk_label_colored(ctx, device_role_name(a->dev_role), NK_TEXT_LEFT, nk_rgb(200, 220, 200));
        nk_layout_row_end(ctx);

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Rebroadcast:", NK_TEXT_RIGHT);
        nk_layout_row_push(ctx, vw);
        nk_label_colored(ctx, rebroadcast_mode_name(a->dev_rebroadcast_mode), NK_TEXT_LEFT, nk_rgb(200, 220, 200));
        nk_layout_row_end(ctx);

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Buzzer:", NK_TEXT_RIGHT);
        nk_layout_row_push(ctx, vw);
        nk_label_colored(ctx, buzzer_mode_name(a->dev_buzzer_mode), NK_TEXT_LEFT, nk_rgb(200, 220, 200));
        nk_layout_row_end(ctx);

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "NodeInfo Interval:", NK_TEXT_RIGHT);
        nk_layout_row_push(ctx, vw);
        snprintf(buf, sizeof(buf), "%u sec", a->dev_node_info_broadcast_secs);
        nk_label_colored(ctx, buf, NK_TEXT_LEFT, nk_rgb(200, 220, 200));
        nk_layout_row_end(ctx);

        /* ============ DIVIDER ============ */
        nk_layout_row_dynamic(ctx, 8, 1);
        nk_spacing(ctx, 1);

        /* ============ LORA ============ */
        nk_layout_row_dynamic(ctx, 22, 1);
        nk_label_colored(ctx, "LoRa Radio", NK_TEXT_CENTERED, nk_rgb(140, 200, 255));

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Modem Preset:", NK_TEXT_RIGHT);
        nk_layout_row_push(ctx, vw);
        nk_label_colored(ctx, modem_preset_name(a->lora_preset), NK_TEXT_LEFT, nk_rgb(200, 220, 200));
        nk_layout_row_end(ctx);

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Region:", NK_TEXT_RIGHT);
        nk_layout_row_push(ctx, vw);
        nk_label_colored(ctx, region_name(a->lora_region), NK_TEXT_LEFT, nk_rgb(200, 220, 200));
        nk_layout_row_end(ctx);

        nk_layout_row_begin(ctx, NK_STATIC, 18, 4);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Hop Limit:", NK_TEXT_RIGHT);
        nk_layout_row_push(ctx, 80);
        snprintf(buf, sizeof(buf), "%d", a->lora_hop_limit);
        nk_label_colored(ctx, buf, NK_TEXT_LEFT, nk_rgb(200, 220, 200));
        nk_layout_row_push(ctx, 80);
        nk_label(ctx, "TX Power:", NK_TEXT_RIGHT);
        nk_layout_row_push(ctx, 80);
        snprintf(buf, sizeof(buf), "%d dBm", a->lora_tx_power);
        nk_label_colored(ctx, buf, NK_TEXT_LEFT, nk_rgb(200, 220, 200));
        nk_layout_row_end(ctx);

        nk_layout_row_begin(ctx, NK_STATIC, 18, 4);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "TX Enabled:", NK_TEXT_RIGHT);
        nk_layout_row_push(ctx, 80);
        nk_label_colored(ctx, a->lora_tx_enabled ? "Yes" : "No", NK_TEXT_LEFT, nk_rgb(200, 220, 200));
        nk_layout_row_push(ctx, 80);
        nk_label(ctx, "Freq Slot:", NK_TEXT_RIGHT);
        nk_layout_row_push(ctx, 80);
        snprintf(buf, sizeof(buf), "%d", a->lora_freq_slot);
        nk_label_colored(ctx, buf, NK_TEXT_LEFT, nk_rgb(200, 220, 200));
        nk_layout_row_end(ctx);

        nk_layout_row_begin(ctx, NK_STATIC, 18, 4);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Ignore MQTT:", NK_TEXT_RIGHT);
        nk_layout_row_push(ctx, 80);
        nk_label_colored(ctx, a->lora_ignore_mqtt ? "Yes" : "No", NK_TEXT_LEFT, nk_rgb(200, 220, 200));
        nk_layout_row_push(ctx, 80);
        nk_label(ctx, "OK to MQTT:", NK_TEXT_RIGHT);
        nk_layout_row_push(ctx, 80);
        nk_label_colored(ctx, a->lora_ok_to_mqtt ? "Yes" : "No", NK_TEXT_LEFT, nk_rgb(200, 220, 200));
        nk_layout_row_end(ctx);

        if (a->lora_bw || a->lora_sf || a->lora_cr) {
            nk_layout_row_dynamic(ctx, 16, 1);
            snprintf(buf, sizeof(buf), "BW: %u   SF: %u   CR: 4/%u", a->lora_bw, a->lora_sf, a->lora_cr);
            nk_label_colored(ctx, buf, NK_TEXT_CENTERED, nk_rgb(140, 140, 140));
        }

        /* ============ DIVIDER ============ */
        nk_layout_row_dynamic(ctx, 8, 1);
        nk_spacing(ctx, 1);

        /* ============ BLUETOOTH ============ */
        nk_layout_row_dynamic(ctx, 22, 1);
        nk_label_colored(ctx, "Bluetooth", NK_TEXT_CENTERED, nk_rgb(140, 200, 255));

        nk_layout_row_begin(ctx, NK_STATIC, 18, 4);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Enabled:", NK_TEXT_RIGHT);
        nk_layout_row_push(ctx, 80);
        nk_label_colored(ctx, a->bt_enabled ? "Yes" : "No", NK_TEXT_LEFT, nk_rgb(200, 220, 200));
        nk_layout_row_push(ctx, 80);
        nk_label(ctx, "Mode:", NK_TEXT_RIGHT);
        nk_layout_row_push(ctx, 120);
        nk_label_colored(ctx, bt_mode_name(a->bt_mode), NK_TEXT_LEFT, nk_rgb(200, 220, 200));
        nk_layout_row_end(ctx);

        if (a->bt_mode == 1) {
            nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
            nk_layout_row_push(ctx, lw);
            nk_label(ctx, "Fixed PIN:", NK_TEXT_RIGHT);
            nk_layout_row_push(ctx, 120);
            snprintf(buf, sizeof(buf), "%u", a->bt_pin);
            nk_label_colored(ctx, buf, NK_TEXT_LEFT, nk_rgb(200, 220, 200));
            nk_layout_row_end(ctx);
        }

        /* ============ DIVIDER ============ */
        nk_layout_row_dynamic(ctx, 8, 1);
        nk_spacing(ctx, 1);

        /* Channels */
        nk_layout_row_dynamic(ctx, 22, 1);
        nk_label_colored(ctx, "Channels", NK_TEXT_CENTERED, nk_rgb(140, 200, 255));

        for (int i = 0; i < a->chan_count; i++) {
            if (a->channels[i].role == 0) continue;
            nk_layout_row_begin(ctx, NK_STATIC, 16, 3);
            nk_layout_row_push(ctx, 40);
            snprintf(buf, sizeof(buf), "[%d]", i);
            nk_label(ctx, buf, NK_TEXT_RIGHT);
            nk_layout_row_push(ctx, 200);
            nk_label_colored(ctx, a->channels[i].name, NK_TEXT_LEFT,
                             a->channels[i].role == 1 ? nk_rgb(100, 220, 100) : nk_rgb(180, 180, 220));
            nk_layout_row_push(ctx, 100);
            nk_label_colored(ctx, a->channels[i].role == 1 ? "PRIMARY" : "SECONDARY",
                             NK_TEXT_LEFT, nk_rgb(120, 120, 120));
            nk_layout_row_end(ctx);
        }

        /* ============ DIVIDER ============ */
        nk_layout_row_dynamic(ctx, 8, 1);
        nk_spacing(ctx, 1);

        /* ============ SECURITY ============ */
        nk_layout_row_dynamic(ctx, 22, 1);
        nk_label_colored(ctx, "Security / Admin Keys", NK_TEXT_CENTERED, nk_rgb(140, 200, 255));

        /* My public key */
        nk_layout_row_begin(ctx, NK_STATIC, 22, 3);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "My Public Key:", NK_TEXT_RIGHT);
        if (a->has_my_pubkey) {
            char myhex[65];
            key_to_hex(a->my_public_key, myhex, 32);
            nk_layout_row_push(ctx, vw - 90);
            { char klbl[80];
              snprintf(klbl, sizeof(klbl), "%.40s...", myhex);
              nk_label_colored(ctx, klbl, NK_TEXT_LEFT, nk_rgb(150, 200, 150)); }
            nk_layout_row_push(ctx, 80);
            if (nk_button_label(ctx, "Copy"))
                SDL_SetClipboardText(myhex);
        } else {
            nk_layout_row_push(ctx, vw);
            nk_label_colored(ctx, "not available (firmware < 2.3)", NK_TEXT_LEFT, nk_rgb(120, 120, 120));
        }
        nk_layout_row_end(ctx);

        /* Admin channel */
        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Admin Channel:", NK_TEXT_RIGHT);
        nk_layout_row_push(ctx, vw);
        nk_label_colored(ctx, a->admin_channel_enabled ? "Enabled" : "Disabled",
                         NK_TEXT_LEFT, nk_rgb(200, 220, 200));
        nk_layout_row_end(ctx);

        /* Admin keys list */
        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        { char klbl[48];
          snprintf(klbl, sizeof(klbl), "Admin Keys (%d/4):", a->admin_key_count);
          nk_label(ctx, klbl, NK_TEXT_RIGHT); }
        nk_layout_row_push(ctx, vw);
        nk_label_colored(ctx, "Nodes authorized to remotely admin this device",
                         NK_TEXT_LEFT, nk_rgb(120, 120, 120));
        nk_layout_row_end(ctx);

        for (int i = 0; i < a->admin_key_count; i++) {
            char khex[65];
            key_to_hex(a->admin_keys[i], khex, 32);
            const char *kname = NULL;
            for (int j = 0; j < a->node_count; j++) {
                if (a->nodes[j].has_pubkey &&
                    memcmp(a->nodes[j].public_key, a->admin_keys[i], 32) == 0) {
                    kname = a->nodes[j].long_name;
                    break;
                }
            }
            nk_layout_row_begin(ctx, NK_STATIC, 22, 3);
            nk_layout_row_push(ctx, lw);
            { char ilbl[16]; snprintf(ilbl, sizeof(ilbl), "#%d:", i + 1);
              nk_label(ctx, ilbl, NK_TEXT_RIGHT); }
            nk_layout_row_push(ctx, vw - 80);
            { char klbl[128];
              if (kname)
                  snprintf(klbl, sizeof(klbl), "%.28s... (%s)", khex, kname);
              else
                  snprintf(klbl, sizeof(klbl), "%.40s...", khex);
              nk_label(ctx, klbl, NK_TEXT_LEFT); }
            nk_layout_row_push(ctx, 70);
            if (nk_button_label(ctx, "Copy"))
                SDL_SetClipboardText(khex);
            nk_layout_row_end(ctx);
        }

        /* ============ DIVIDER ============ */
        nk_layout_row_dynamic(ctx, 8, 1);
        nk_spacing(ctx, 1);

        /* ============ HISTORY ============ */
        nk_layout_row_dynamic(ctx, 22, 1);
        nk_label_colored(ctx, "History", NK_TEXT_CENTERED, nk_rgb(140, 200, 255));

        nk_layout_row_begin(ctx, NK_STATIC, 28, 3);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "", NK_TEXT_RIGHT);
        nk_layout_row_push(ctx, 260);
        { nk_bool sh = a->save_history;
          nk_checkbox_label(ctx, "Save messages & nodes to disk", &sh);
          if (sh != (nk_bool)a->save_history) {
              a->save_history = sh;
              char ppath[256];
              const char *home = getenv("HOME");
              if (!home) home = "/tmp";
              snprintf(ppath, sizeof(ppath), "%s/.meshgui", home);
              mkdir(ppath, 0755);
              snprintf(ppath, sizeof(ppath), "%s/.meshgui/prefs.dat", home);
              FILE *pf = fopen(ppath, "wb");
              if (pf) { fwrite(&a->save_history, sizeof(bool), 1, pf); fwrite(&a->bbs_enabled, sizeof(bool), 1, pf); fclose(pf); }
          }
        }
        nk_layout_row_push(ctx, 200);
        if (nk_button_label(ctx, "Clear Chat History")) {
            a->msg_count = 0;
            if (a->my_node_num) {
                char hp[256];
                history_path(a, hp, sizeof(hp));
                remove(hp);
            }
        }
        nk_layout_row_end(ctx);

        nk_layout_row_begin(ctx, NK_STATIC, 14, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "", NK_TEXT_RIGHT);
        nk_layout_row_push(ctx, vw);
        nk_label_colored(ctx, "History saved per device in ~/.meshgui/",
                         NK_TEXT_LEFT, nk_rgb(100, 100, 100));
        nk_layout_row_end(ctx);

        /* ============ CLOSE ============ */
        nk_layout_row_dynamic(ctx, 14, 1);
        nk_spacing(ctx, 1);

        nk_layout_row_begin(ctx, NK_STATIC, 38, 3);
        nk_layout_row_push(ctx, pw / 2 - 80);
        nk_label(ctx, "", NK_TEXT_LEFT);
        nk_layout_row_push(ctx, 120);
        if (nk_button_label(ctx, "Close")) {
            a->show_prefs = false;
        }
        nk_layout_row_push(ctx, pw / 2 - 80);
        nk_label(ctx, "", NK_TEXT_LEFT);
        nk_layout_row_end(ctx);
    } else {
        a->show_prefs = false;
    }
    nk_end(ctx);
}

static void gui_device_info(struct nk_context *ctx, App *a) {
    if (!a->show_device_info) return;
    float dw = 520, dh = 580;
    float cx = 200, cy = 40;
    if (nk_begin(ctx, "Device Info", nk_rect(cx, cy, dw, dh),
                 NK_WINDOW_BORDER | NK_WINDOW_TITLE | NK_WINDOW_MOVABLE |
                 NK_WINDOW_CLOSABLE | NK_WINDOW_SCALABLE)) {
        float lw = 160, vw = 320;
        MeshNode *me = node_find(a, a->my_node_num);

        /* ---- Identity ---- */
        nk_layout_row_dynamic(ctx, 20, 1);
        nk_label_colored(ctx, "-- Identity --", NK_TEXT_LEFT, nk_rgb(180, 180, 180));

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Node Name:", NK_TEXT_LEFT);
        nk_layout_row_push(ctx, vw);
        nk_label(ctx, me ? me->long_name : "--", NK_TEXT_LEFT);
        nk_layout_row_end(ctx);

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Short Name:", NK_TEXT_LEFT);
        nk_layout_row_push(ctx, vw);
        nk_label(ctx, me ? me->short_name : "--", NK_TEXT_LEFT);
        nk_layout_row_end(ctx);

        { char tmp[32];
          snprintf(tmp, sizeof(tmp), "!%08x", a->my_node_num);
          nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
          nk_layout_row_push(ctx, lw);
          nk_label(ctx, "Node Number:", NK_TEXT_LEFT);
          nk_layout_row_push(ctx, vw);
          nk_label(ctx, tmp, NK_TEXT_LEFT);
          nk_layout_row_end(ctx);
        }

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Hardware:", NK_TEXT_LEFT);
        nk_layout_row_push(ctx, vw);
        nk_label(ctx, hw_model_name(me ? me->hw_model : 0), NK_TEXT_LEFT);
        nk_layout_row_end(ctx);

        { int hwm = a->has_device_metadata ? a->meta_hw_model : (me ? me->hw_model : 0);
          nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
          nk_layout_row_push(ctx, lw);
          nk_label(ctx, "CPU / Board:", NK_TEXT_LEFT);
          nk_layout_row_push(ctx, vw);
          nk_label(ctx, hw_cpu_name(hwm), NK_TEXT_LEFT);
          nk_layout_row_end(ctx);
        }

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Firmware:", NK_TEXT_LEFT);
        nk_layout_row_push(ctx, vw);
        nk_label(ctx, a->fw_version[0] ? a->fw_version : "--", NK_TEXT_LEFT);
        nk_layout_row_end(ctx);

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Role:", NK_TEXT_LEFT);
        nk_layout_row_push(ctx, vw);
        nk_label(ctx, device_role_name(a->dev_role), NK_TEXT_LEFT);
        nk_layout_row_end(ctx);

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Platform:", NK_TEXT_LEFT);
        nk_layout_row_push(ctx, vw);
        nk_label(ctx, a->pio_env[0] ? a->pio_env : "--", NK_TEXT_LEFT);
        nk_layout_row_end(ctx);

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "FW Edition:", NK_TEXT_LEFT);
        nk_layout_row_push(ctx, vw);
        nk_label(ctx, firmware_edition_name(a->firmware_edition), NK_TEXT_LEFT);
        nk_layout_row_end(ctx);

        { char tmp[32];
          snprintf(tmp, sizeof(tmp), "%u", a->reboot_count);
          nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
          nk_layout_row_push(ctx, lw);
          nk_label(ctx, "Reboot Count:", NK_TEXT_LEFT);
          nk_layout_row_push(ctx, vw);
          nk_label(ctx, tmp, NK_TEXT_LEFT);
          nk_layout_row_end(ctx);
        }

        { char tmp[32];
          snprintf(tmp, sizeof(tmp), "%u", a->min_app_version);
          nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
          nk_layout_row_push(ctx, lw);
          nk_label(ctx, "Min App Version:", NK_TEXT_LEFT);
          nk_layout_row_push(ctx, vw);
          nk_label(ctx, tmp, NK_TEXT_LEFT);
          nk_layout_row_end(ctx);
        }

        { char tmp[32];
          snprintf(tmp, sizeof(tmp), "%u", a->nodedb_count);
          nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
          nk_layout_row_push(ctx, lw);
          nk_label(ctx, "Node DB Count:", NK_TEXT_LEFT);
          nk_layout_row_push(ctx, vw);
          nk_label(ctx, tmp, NK_TEXT_LEFT);
          nk_layout_row_end(ctx);
        }

        /* ---- Capabilities ---- */
        if (a->has_device_metadata) {
            nk_layout_row_dynamic(ctx, 8, 1);
            nk_spacing(ctx, 1);
            nk_layout_row_dynamic(ctx, 20, 1);
            nk_label_colored(ctx, "-- Capabilities --", NK_TEXT_LEFT, nk_rgb(180, 180, 180));

            nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
            nk_layout_row_push(ctx, lw);
            nk_label(ctx, "WiFi:", NK_TEXT_LEFT);
            nk_layout_row_push(ctx, vw);
            nk_label(ctx, a->meta_has_wifi ? "Yes" : "No", NK_TEXT_LEFT);
            nk_layout_row_end(ctx);

            nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
            nk_layout_row_push(ctx, lw);
            nk_label(ctx, "Bluetooth:", NK_TEXT_LEFT);
            nk_layout_row_push(ctx, vw);
            nk_label(ctx, a->meta_has_bluetooth ? "Yes" : "No", NK_TEXT_LEFT);
            nk_layout_row_end(ctx);

            nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
            nk_layout_row_push(ctx, lw);
            nk_label(ctx, "Ethernet:", NK_TEXT_LEFT);
            nk_layout_row_push(ctx, vw);
            nk_label(ctx, a->meta_has_ethernet ? "Yes" : "No", NK_TEXT_LEFT);
            nk_layout_row_end(ctx);

            nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
            nk_layout_row_push(ctx, lw);
            nk_label(ctx, "Can Shutdown:", NK_TEXT_LEFT);
            nk_layout_row_push(ctx, vw);
            nk_label(ctx, a->meta_can_shutdown ? "Yes" : "No", NK_TEXT_LEFT);
            nk_layout_row_end(ctx);

            { char tmp[32];
              snprintf(tmp, sizeof(tmp), "%u", a->meta_device_state_version);
              nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
              nk_layout_row_push(ctx, lw);
              nk_label(ctx, "State Version:", NK_TEXT_LEFT);
              nk_layout_row_push(ctx, vw);
              nk_label(ctx, tmp, NK_TEXT_LEFT);
              nk_layout_row_end(ctx);
            }

            nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
            nk_layout_row_push(ctx, lw);
            nk_label(ctx, "Has PKC:", NK_TEXT_LEFT);
            nk_layout_row_push(ctx, vw);
            nk_label(ctx, a->meta_has_pkc ? "Yes" : "No", NK_TEXT_LEFT);
            nk_layout_row_end(ctx);

            nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
            nk_layout_row_push(ctx, lw);
            nk_label(ctx, "Remote HW:", NK_TEXT_LEFT);
            nk_layout_row_push(ctx, vw);
            nk_label(ctx, a->meta_has_remote_hardware ? "Yes" : "No", NK_TEXT_LEFT);
            nk_layout_row_end(ctx);

            { char tmp2[32];
              snprintf(tmp2, sizeof(tmp2), "%u", a->meta_position_flags);
              nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
              nk_layout_row_push(ctx, lw);
              nk_label(ctx, "Position Flags:", NK_TEXT_LEFT);
              nk_layout_row_push(ctx, vw);
              nk_label(ctx, tmp2, NK_TEXT_LEFT);
              nk_layout_row_end(ctx);
            }
        }

        /* ---- LoRa Radio ---- */
        nk_layout_row_dynamic(ctx, 8, 1);
        nk_spacing(ctx, 1);
        nk_layout_row_dynamic(ctx, 20, 1);
        nk_label_colored(ctx, "-- LoRa Radio --", NK_TEXT_LEFT, nk_rgb(180, 180, 180));

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Modem Preset:", NK_TEXT_LEFT);
        nk_layout_row_push(ctx, vw);
        nk_label(ctx, modem_preset_name(a->lora_preset), NK_TEXT_LEFT);
        nk_layout_row_end(ctx);

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Region:", NK_TEXT_LEFT);
        nk_layout_row_push(ctx, vw);
        nk_label(ctx, region_name(a->lora_region), NK_TEXT_LEFT);
        nk_layout_row_end(ctx);

        { char tmp[32];
          snprintf(tmp, sizeof(tmp), "%d", a->lora_hop_limit);
          nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
          nk_layout_row_push(ctx, lw);
          nk_label(ctx, "Hop Limit:", NK_TEXT_LEFT);
          nk_layout_row_push(ctx, vw);
          nk_label(ctx, tmp, NK_TEXT_LEFT);
          nk_layout_row_end(ctx);
        }

        { char tmp[32];
          snprintf(tmp, sizeof(tmp), "%d dBm", a->lora_tx_power);
          nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
          nk_layout_row_push(ctx, lw);
          nk_label(ctx, "TX Power:", NK_TEXT_LEFT);
          nk_layout_row_push(ctx, vw);
          nk_label(ctx, tmp, NK_TEXT_LEFT);
          nk_layout_row_end(ctx);
        }

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "TX Enabled:", NK_TEXT_LEFT);
        nk_layout_row_push(ctx, vw);
        nk_label(ctx, a->lora_tx_enabled ? "Yes" : "No", NK_TEXT_LEFT);
        nk_layout_row_end(ctx);

        { char tmp[32];
          snprintf(tmp, sizeof(tmp), "%d", a->lora_freq_slot);
          nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
          nk_layout_row_push(ctx, lw);
          nk_label(ctx, "Freq Slot:", NK_TEXT_LEFT);
          nk_layout_row_push(ctx, vw);
          nk_label(ctx, tmp, NK_TEXT_LEFT);
          nk_layout_row_end(ctx);
        }

        /* ---- Bluetooth ---- */
        nk_layout_row_dynamic(ctx, 8, 1);
        nk_spacing(ctx, 1);
        nk_layout_row_dynamic(ctx, 20, 1);
        nk_label_colored(ctx, "-- Bluetooth --", NK_TEXT_LEFT, nk_rgb(180, 180, 180));

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Enabled:", NK_TEXT_LEFT);
        nk_layout_row_push(ctx, vw);
        nk_label(ctx, a->bt_enabled ? "Yes" : "No", NK_TEXT_LEFT);
        nk_layout_row_end(ctx);

        nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
        nk_layout_row_push(ctx, lw);
        nk_label(ctx, "Mode:", NK_TEXT_LEFT);
        nk_layout_row_push(ctx, vw);
        nk_label(ctx, bt_mode_name(a->bt_mode), NK_TEXT_LEFT);
        nk_layout_row_end(ctx);

        { char tmp[32];
          snprintf(tmp, sizeof(tmp), "%u", a->bt_pin);
          nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
          nk_layout_row_push(ctx, lw);
          nk_label(ctx, "PIN:", NK_TEXT_LEFT);
          nk_layout_row_push(ctx, vw);
          nk_label(ctx, tmp, NK_TEXT_LEFT);
          nk_layout_row_end(ctx);
        }

        /* ---- Telemetry ---- */
        if (me) {
            nk_layout_row_dynamic(ctx, 8, 1);
            nk_spacing(ctx, 1);
            nk_layout_row_dynamic(ctx, 20, 1);
            nk_label_colored(ctx, "-- Telemetry --", NK_TEXT_LEFT, nk_rgb(180, 180, 180));

            { char tmp[32];
              snprintf(tmp, sizeof(tmp), "%d%%", me->battery_level);
              nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
              nk_layout_row_push(ctx, lw);
              nk_label(ctx, "Battery:", NK_TEXT_LEFT);
              nk_layout_row_push(ctx, vw);
              nk_label(ctx, tmp, NK_TEXT_LEFT);
              nk_layout_row_end(ctx);
            }

            { char tmp[32];
              snprintf(tmp, sizeof(tmp), "%.2f V", me->voltage);
              nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
              nk_layout_row_push(ctx, lw);
              nk_label(ctx, "Voltage:", NK_TEXT_LEFT);
              nk_layout_row_push(ctx, vw);
              nk_label(ctx, tmp, NK_TEXT_LEFT);
              nk_layout_row_end(ctx);
            }

            { char tmp[32];
              snprintf(tmp, sizeof(tmp), "%.1f%%", me->channel_util);
              nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
              nk_layout_row_push(ctx, lw);
              nk_label(ctx, "Channel Util:", NK_TEXT_LEFT);
              nk_layout_row_push(ctx, vw);
              nk_label(ctx, tmp, NK_TEXT_LEFT);
              nk_layout_row_end(ctx);
            }

            { char tmp[32];
              snprintf(tmp, sizeof(tmp), "%.1f%%", me->air_util_tx);
              nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
              nk_layout_row_push(ctx, lw);
              nk_label(ctx, "Air TX Util:", NK_TEXT_LEFT);
              nk_layout_row_push(ctx, vw);
              nk_label(ctx, tmp, NK_TEXT_LEFT);
              nk_layout_row_end(ctx);
            }

            { char tmp[32];
              fmt_uptime(me->uptime, tmp, sizeof(tmp));
              nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
              nk_layout_row_push(ctx, lw);
              nk_label(ctx, "Uptime:", NK_TEXT_LEFT);
              nk_layout_row_push(ctx, vw);
              nk_label(ctx, tmp, NK_TEXT_LEFT);
              nk_layout_row_end(ctx);
            }
        }

        /* ---- Session Stats ---- */
        nk_layout_row_dynamic(ctx, 8, 1);
        nk_spacing(ctx, 1);
        nk_layout_row_dynamic(ctx, 20, 1);
        nk_label_colored(ctx, "-- Session Stats --", NK_TEXT_LEFT, nk_rgb(180, 180, 180));

        { char tmp[64];
          snprintf(tmp, sizeof(tmp), "%d pkts / %d bytes", a->rx_count, a->rx_bytes);
          nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
          nk_layout_row_push(ctx, lw);
          nk_label(ctx, "RX:", NK_TEXT_LEFT);
          nk_layout_row_push(ctx, vw);
          nk_label(ctx, tmp, NK_TEXT_LEFT);
          nk_layout_row_end(ctx);
        }

        { char tmp[64];
          snprintf(tmp, sizeof(tmp), "%d pkts / %d bytes", a->tx_count, a->tx_bytes);
          nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
          nk_layout_row_push(ctx, lw);
          nk_label(ctx, "TX:", NK_TEXT_LEFT);
          nk_layout_row_push(ctx, vw);
          nk_label(ctx, tmp, NK_TEXT_LEFT);
          nk_layout_row_end(ctx);
        }

        { char tmp[64];
          snprintf(tmp, sizeof(tmp), "%d pkts / %d bytes", a->relay_count, a->relay_bytes);
          nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
          nk_layout_row_push(ctx, lw);
          nk_label(ctx, "Relayed:", NK_TEXT_LEFT);
          nk_layout_row_push(ctx, vw);
          nk_label(ctx, tmp, NK_TEXT_LEFT);
          nk_layout_row_end(ctx);
        }

        /* ---- Channels ---- */
        if (a->chan_count > 0) {
            nk_layout_row_dynamic(ctx, 8, 1);
            nk_spacing(ctx, 1);
            nk_layout_row_dynamic(ctx, 20, 1);
            nk_label_colored(ctx, "-- Channels --", NK_TEXT_LEFT, nk_rgb(180, 180, 180));

            for (int i = 0; i < a->chan_count; i++) {
                if (a->channels[i].role <= 0) continue;
                char tmp[64];
                snprintf(tmp, sizeof(tmp), "Ch %d: %s (%s)", i, a->channels[i].name,
                         a->channels[i].role == 1 ? "PRIMARY" : "SECONDARY");
                nk_layout_row_dynamic(ctx, 18, 1);
                nk_label(ctx, tmp, NK_TEXT_LEFT);
            }
        }

        /* ---- Security ---- */
        nk_layout_row_dynamic(ctx, 8, 1);
        nk_spacing(ctx, 1);
        nk_layout_row_dynamic(ctx, 20, 1);
        nk_label_colored(ctx, "-- Security --", NK_TEXT_LEFT, nk_rgb(180, 180, 180));

        { char hex[20];
          if (a->has_my_pubkey) {
              snprintf(hex, sizeof(hex), "%02x%02x%02x%02x...%02x%02x%02x%02x",
                       a->my_public_key[0], a->my_public_key[1],
                       a->my_public_key[2], a->my_public_key[3],
                       a->my_public_key[28], a->my_public_key[29],
                       a->my_public_key[30], a->my_public_key[31]);
          } else {
              snprintf(hex, sizeof(hex), "(none)");
          }
          nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
          nk_layout_row_push(ctx, lw);
          nk_label(ctx, "Public Key:", NK_TEXT_LEFT);
          nk_layout_row_push(ctx, vw);
          nk_label(ctx, hex, NK_TEXT_LEFT);
          nk_layout_row_end(ctx);
        }

        { char tmp[32];
          snprintf(tmp, sizeof(tmp), "%d", a->admin_key_count);
          nk_layout_row_begin(ctx, NK_STATIC, 18, 2);
          nk_layout_row_push(ctx, lw);
          nk_label(ctx, "Admin Keys:", NK_TEXT_LEFT);
          nk_layout_row_push(ctx, vw);
          nk_label(ctx, tmp, NK_TEXT_LEFT);
          nk_layout_row_end(ctx);
        }

        /* ---- Refresh button ---- */
        nk_layout_row_dynamic(ctx, 12, 1);
        nk_spacing(ctx, 1);
        nk_layout_row_dynamic(ctx, 30, 1);
        if (nk_button_label(ctx, "Refresh Metadata")) {
            a->has_device_metadata = false;
            send_admin_get_metadata(a);
        }
    } else {
        a->show_device_info = false;
    }
    nk_end(ctx);
}

static void pkt_coarse_record(App *a, uint32_t now) {
    PacketCoarse *pc = &a->pkt_coarse[a->pkt_coarse_head];
    pc->time             = now;
    pc->rx_total         = a->rx_count;
    pc->tx_total         = a->tx_count;
    pc->relay_total      = a->relay_count;
    pc->rx_bytes_total   = a->rx_bytes;
    pc->tx_bytes_total   = a->tx_bytes;
    pc->relay_bytes_total= a->relay_bytes;
    a->pkt_coarse_head = (a->pkt_coarse_head + 1) % PKT_COARSE_MAX;
    if (a->pkt_coarse_count < PKT_COARSE_MAX) a->pkt_coarse_count++;
    a->pkt_coarse_tick = now;
}

static void pkt_graph_sample(App *a) {
    uint32_t now = get_ticks();

    /* fine: 1 sample/sec */
    if (now - a->pkt_fine_tick >= 1000) {
        a->pkt_fine_tick = now;
        PacketSample *ps = &a->pkt_fine[a->pkt_fine_head];
        ps->time        = now;
        ps->rx_delta    = a->rx_count    - a->pkt_prev_rx;
        ps->tx_delta    = a->tx_count    - a->pkt_prev_tx;
        ps->relay_delta = a->relay_count - a->pkt_prev_relay;
        ps->rx_bytes    = a->rx_bytes    - a->pkt_prev_rx_bytes;
        ps->tx_bytes    = a->tx_bytes    - a->pkt_prev_tx_bytes;
        ps->relay_bytes = a->relay_bytes - a->pkt_prev_relay_bytes;
        a->pkt_prev_rx    = a->rx_count;
        a->pkt_prev_tx    = a->tx_count;
        a->pkt_prev_relay = a->relay_count;
        a->pkt_prev_rx_bytes    = a->rx_bytes;
        a->pkt_prev_tx_bytes    = a->tx_bytes;
        a->pkt_prev_relay_bytes = a->relay_bytes;
        a->pkt_fine_head = (a->pkt_fine_head + 1) % PKT_FINE_MAX;
        if (a->pkt_fine_count < PKT_FINE_MAX) a->pkt_fine_count++;
    }

    /* coarse: record immediately on first call, then every 30sec */
    if (a->pkt_coarse_count == 0 || now - a->pkt_coarse_tick >= 30000)
        pkt_coarse_record(a, now);
}

/* How many ms of history each filter covers, and how many bars to aggregate into */
static void pkt_filter_params(int filter, uint32_t *window_ms, int *num_bars) {
    switch (filter) {
    case 0:  *window_ms = 5 * 60 * 1000;       *num_bars = 30;  break; /* live: 5m, 10s bars */
    case 1:  *window_ms = 30 * 60 * 1000;      *num_bars = 30;  break; /* 30m, 1m bars */
    case 2:  *window_ms = 60 * 60 * 1000;      *num_bars = 30;  break; /* 1h, 2m bars */
    case 3:  *window_ms = 24 * 60 * 60 * 1000u; *num_bars = 24;  break; /* day, 1h bars */
    default: *window_ms = 7 * 24 * 60 * 60 * 1000u; *num_bars = 28; break; /* week, 6h bars */
    }
}

/* Aggregate coarse samples into bar buckets. Returns max bar value. */
static int pkt_aggregate_bars(App *a, uint32_t window_ms, int num_bars,
                              int *rx_bars, int *tx_bars, int *relay_bars) {
    memset(rx_bars, 0, num_bars * sizeof(int));
    memset(tx_bars, 0, num_bars * sizeof(int));
    memset(relay_bars, 0, num_bars * sizeof(int));

    uint32_t now = get_ticks();
    uint32_t cutoff = (now > window_ms) ? now - window_ms : 0;
    uint32_t bucket_ms = window_ms / (uint32_t)num_bars;
    if (bucket_ms == 0) bucket_ms = 1;

    int n = a->pkt_coarse_count;
    int start = (n < PKT_COARSE_MAX) ? 0 : a->pkt_coarse_head;

    /* We need deltas between consecutive coarse samples */
    int prev_rx = -1, prev_tx = -1, prev_relay = -1;
    uint32_t prev_time = 0;

    for (int j = 0; j < n; j++) {
        int idx = (start + j) % PKT_COARSE_MAX;
        PacketCoarse *c = &a->pkt_coarse[idx];
        if (c->time < cutoff) {
            prev_rx = c->rx_total;
            prev_tx = c->tx_total;
            prev_relay = c->relay_total;
            prev_time = c->time;
            continue;
        }

        if (prev_rx >= 0 && c->time >= cutoff) {
            int drx = c->rx_total - prev_rx;
            int dtx = c->tx_total - prev_tx;
            int drl = c->relay_total - prev_relay;
            /* which bucket? */
            int bi = (int)((c->time - cutoff) / bucket_ms);
            if (bi >= num_bars) bi = num_bars - 1;
            rx_bars[bi]    += drx;
            tx_bars[bi]    += dtx;
            relay_bars[bi] += drl;
        }

        prev_rx = c->rx_total;
        prev_tx = c->tx_total;
        prev_relay = c->relay_total;
        prev_time = c->time;
    }
    (void)prev_time;

    int y_max = 1;
    for (int i = 0; i < num_bars; i++) {
        if (rx_bars[i]    > y_max) y_max = rx_bars[i];
        if (tx_bars[i]    > y_max) y_max = tx_bars[i];
        if (relay_bars[i] > y_max) y_max = relay_bars[i];
    }
    return y_max;
}

/* Aggregate fine (1s) samples into bar buckets for the live view */
static int pkt_aggregate_fine_bars(App *a, int num_bars,
                                   int *rx_bars, int *tx_bars, int *relay_bars) {
    memset(rx_bars, 0, num_bars * sizeof(int));
    memset(tx_bars, 0, num_bars * sizeof(int));
    memset(relay_bars, 0, num_bars * sizeof(int));

    uint32_t now = get_ticks();
    uint32_t window_ms = 5 * 60 * 1000;
    uint32_t cutoff = (now > window_ms) ? now - window_ms : 0;
    uint32_t bucket_ms = window_ms / (uint32_t)num_bars;
    if (bucket_ms == 0) bucket_ms = 1;

    int n = a->pkt_fine_count;
    int start = (n < PKT_FINE_MAX) ? 0 : a->pkt_fine_head;

    for (int j = 0; j < n; j++) {
        int idx = (start + j) % PKT_FINE_MAX;
        PacketSample *s = &a->pkt_fine[idx];
        if (s->time < cutoff) continue;
        int bi = (int)((s->time - cutoff) / bucket_ms);
        if (bi >= num_bars) bi = num_bars - 1;
        rx_bars[bi]    += s->rx_delta;
        tx_bars[bi]    += s->tx_delta;
        relay_bars[bi] += s->relay_delta;
    }

    int y_max = 1;
    for (int i = 0; i < num_bars; i++) {
        if (rx_bars[i]    > y_max) y_max = rx_bars[i];
        if (tx_bars[i]    > y_max) y_max = tx_bars[i];
        if (relay_bars[i] > y_max) y_max = relay_bars[i];
    }
    return y_max;
}

static void gui_packet_graph(struct nk_context *ctx, App *a, float graph_h) {
    nk_layout_row_dynamic(ctx, graph_h, 1);
    if (nk_group_begin(ctx, "Packet Activity", NK_WINDOW_TITLE | NK_WINDOW_BORDER | NK_WINDOW_NO_SCROLLBAR)) {

        /* time range + line chart mode selectors */
        static const char *ranges[] = { "Live", "30 min", "1 hour", "1 day", "1 week" };
        static const char *line_modes[] = { "Bytes/interval", "Avg bytes/pkt" };
        nk_layout_row_begin(ctx, NK_STATIC, 22, 5);
        nk_layout_row_push(ctx, 50);
        nk_label(ctx, "Range:", NK_TEXT_LEFT);
        nk_layout_row_push(ctx, 90);
        a->pkt_time_filter = nk_combo(ctx, ranges, 5, a->pkt_time_filter, 18, nk_vec2(90, 130));
        nk_layout_row_push(ctx, 20);
        nk_label(ctx, "", NK_TEXT_LEFT);  /* spacer */
        nk_layout_row_push(ctx, 40);
        nk_label(ctx, "Line:", NK_TEXT_LEFT);
        nk_layout_row_push(ctx, 120);
        a->pkt_line_mode = nk_combo(ctx, line_modes, 2, a->pkt_line_mode, 18, nk_vec2(120, 80));
        nk_layout_row_end(ctx);

        /* split remaining height: bar chart (60%) + line chart (40%) */
        /* overhead: title(20) + dropdown(22) + legends(14*2) + spacing(~16) = ~86 */
        float avail = graph_h - 108;
        if (avail < 80) avail = 80;
        float bar_h = avail * 0.55f;
        float line_h = avail * 0.45f;

        /* ---- aggregate data ---- */
        uint32_t window_ms;
        int num_bars;
        pkt_filter_params(a->pkt_time_filter, &window_ms, &num_bars);

        int rx_bars[30], tx_bars[30], relay_bars[30];
        int y_max;
        if (a->pkt_time_filter == 0) {
            y_max = pkt_aggregate_fine_bars(a, num_bars, rx_bars, tx_bars, relay_bars);
        } else {
            y_max = pkt_aggregate_bars(a, window_ms, num_bars, rx_bars, tx_bars, relay_bars);
        }
        y_max += 1;

        struct nk_color rx_col    = nk_rgb(60, 180, 220);   /* cyan */
        struct nk_color tx_col    = nk_rgb(60, 220, 60);    /* green */
        struct nk_color relay_col = nk_rgb(255, 200, 60);   /* yellow */

        /* ================================================================
         * BAR CHART — packet rates per interval
         * ================================================================ */
        nk_layout_row_dynamic(ctx, bar_h, 1);
        {
            struct nk_rect bounds;
            enum nk_widget_layout_states wstate = nk_widget(&bounds, ctx);
            if (wstate != NK_WIDGET_INVALID) {
                struct nk_command_buffer *canvas = nk_window_get_canvas(ctx);
                const struct nk_user_font *font = ctx->style.font;
                struct nk_color label_col = nk_rgb(160, 160, 160);
                struct nk_color bg = nk_rgb(20, 20, 20);
                float margin_l = 48;  /* space for Y-axis labels */

                /* fill entire widget area black so labels stay in the dark */
                nk_fill_rect(canvas, bounds, 0, bg);

                struct nk_rect chart = nk_rect(bounds.x + margin_l, bounds.y,
                                               bounds.w - margin_l, bounds.h);

                /* Y-axis grid lines + right-aligned labels at 0%, 25%, 50%, 75%, 100% */
                for (int g = 0; g <= 4; g++) {
                    float frac = g * 0.25f;
                    float gy = chart.y + chart.h * (1.0f - frac);
                    nk_stroke_line(canvas, chart.x, gy, chart.x + chart.w, gy,
                                   1.0f, nk_rgba(255, 255, 255, 20));
                    char ylbl[16];
                    int val = (int)(y_max * frac);
                    snprintf(ylbl, sizeof(ylbl), "%d", val);
                    int slen = (int)strlen(ylbl);
                    float tw = font->width(font->userdata, font->height, ylbl, slen);
                    float lx = bounds.x + margin_l - 6 - tw;
                    if (lx < bounds.x) lx = bounds.x;
                    struct nk_rect lr = nk_rect(lx, gy - 6, tw + 2, 12);
                    nk_draw_text(canvas, lr, ylbl, slen, font, nk_rgba(0,0,0,0), label_col);
                }

                /* draw bars inside chart area */
                float group_w = chart.w / (float)num_bars;
                float bw = (group_w - 2) / 3.0f;
                if (bw < 1) bw = 1;
                float range = (float)y_max;

                for (int i = 0; i < num_bars; i++) {
                    float gx = chart.x + i * group_w + 1;

                    float rxh = (rx_bars[i] / range) * chart.h;
                    nk_fill_rect(canvas,
                        nk_rect(gx, chart.y + chart.h - rxh, bw, rxh),
                        0, rx_col);

                    float txh = (tx_bars[i] / range) * chart.h;
                    nk_fill_rect(canvas,
                        nk_rect(gx + bw, chart.y + chart.h - txh, bw, txh),
                        0, tx_col);

                    float rlh = (relay_bars[i] / range) * chart.h;
                    nk_fill_rect(canvas,
                        nk_rect(gx + bw * 2, chart.y + chart.h - rlh, bw, rlh),
                        0, relay_col);
                }

                /* Y-axis line */
                nk_stroke_line(canvas, chart.x, chart.y, chart.x, chart.y + chart.h,
                               1.0f, nk_rgba(255, 255, 255, 60));
            }
        }

        /* bar chart legend */
        {
            char legend[128];
            snprintf(legend, sizeof(legend),
                     "RX (cyan)  |  TX (green)  |  Relayed (yellow)");
            nk_layout_row_dynamic(ctx, 14, 1);
            nk_label_colored(ctx, legend, NK_TEXT_CENTERED, nk_rgb(150, 150, 150));
        }

        /* ================================================================
         * LINE CHART — data throughput (bytes) over time
         * ================================================================ */
        nk_layout_row_dynamic(ctx, line_h - 14, 1);
        {
            struct nk_rect bounds;
            enum nk_widget_layout_states wstate = nk_widget(&bounds, ctx);
            if (wstate != NK_WIDGET_INVALID) {
                struct nk_command_buffer *canvas = nk_window_get_canvas(ctx);
                const struct nk_user_font *font = ctx->style.font;
                struct nk_color label_col = nk_rgb(160, 160, 160);
                struct nk_color bg = nk_rgb(20, 20, 20);
                float margin_l = 48;

                /* fill entire widget dark */
                nk_fill_rect(canvas, bounds, 0, bg);

                struct nk_rect chart = nk_rect(bounds.x + margin_l, bounds.y,
                                               bounds.w - margin_l, bounds.h);

                uint32_t now = get_ticks();
                uint32_t cutoff = (now > window_ms) ? now - window_ms : 0;

                /* Collect byte throughput into temp arrays.
                 * Live: use fine (1s) byte deltas directly.
                 * Other: compute deltas between consecutive coarse snapshots. */
                static int      lp_rx[PKT_FINE_MAX > PKT_COARSE_MAX ? PKT_FINE_MAX : PKT_COARSE_MAX];
                static int      lp_tx[PKT_FINE_MAX > PKT_COARSE_MAX ? PKT_FINE_MAX : PKT_COARSE_MAX];
                static int      lp_rl[PKT_FINE_MAX > PKT_COARSE_MAX ? PKT_FINE_MAX : PKT_COARSE_MAX];
                static uint32_t lp_t[PKT_FINE_MAX > PKT_COARSE_MAX ? PKT_FINE_MAX : PKT_COARSE_MAX];
                int vis = 0;

                bool avg_mode = (a->pkt_line_mode == 1);

                if (!avg_mode) {
                    /* --- Bytes/interval: raw byte deltas per sample --- */
                    if (a->pkt_time_filter == 0 && a->pkt_fine_count > 0) {
                        int fn = a->pkt_fine_count;
                        int fstart = (fn < PKT_FINE_MAX) ? 0 : a->pkt_fine_head;
                        for (int j = 0; j < fn; j++) {
                            int idx = (fstart + j) % PKT_FINE_MAX;
                            PacketSample *s = &a->pkt_fine[idx];
                            if (s->time < cutoff) continue;
                            lp_rx[vis] = s->rx_bytes;
                            lp_tx[vis] = s->tx_bytes;
                            lp_rl[vis] = s->relay_bytes;
                            lp_t[vis]  = s->time;
                            vis++;
                        }
                    } else {
                        int cn = a->pkt_coarse_count;
                        int cstart = (cn < PKT_COARSE_MAX) ? 0 : a->pkt_coarse_head;
                        int prb_rx = -1, prb_tx = 0, prb_rl = 0;
                        for (int j = 0; j < cn; j++) {
                            int idx = (cstart + j) % PKT_COARSE_MAX;
                            PacketCoarse *c = &a->pkt_coarse[idx];
                            if (c->time < cutoff) {
                                prb_rx = c->rx_bytes_total;
                                prb_tx = c->tx_bytes_total;
                                prb_rl = c->relay_bytes_total;
                                continue;
                            }
                            if (prb_rx >= 0) {
                                lp_rx[vis] = c->rx_bytes_total - prb_rx;
                                lp_tx[vis] = c->tx_bytes_total - prb_tx;
                                lp_rl[vis] = c->relay_bytes_total - prb_rl;
                                lp_t[vis]  = c->time;
                                vis++;
                            }
                            prb_rx = c->rx_bytes_total;
                            prb_tx = c->tx_bytes_total;
                            prb_rl = c->relay_bytes_total;
                        }
                    }
                } else {
                    /* --- Avg bytes/pkt: aggregate into same buckets as bar chart ---
                     * Sum bytes and packets per bucket, then divide.
                     * One point per bucket, placed at bucket midpoint. */
                    uint32_t bucket_ms = window_ms / (uint32_t)num_bars;
                    if (bucket_ms == 0) bucket_ms = 1;

                    /* accumulators per bucket: bytes and packets */
                    int bkt_bytes_rx[30] = {0}, bkt_bytes_tx[30] = {0}, bkt_bytes_rl[30] = {0};
                    int bkt_pkts_rx[30]  = {0}, bkt_pkts_tx[30]  = {0}, bkt_pkts_rl[30]  = {0};

                    if (a->pkt_time_filter == 0 && a->pkt_fine_count > 0) {
                        int fn = a->pkt_fine_count;
                        int fstart = (fn < PKT_FINE_MAX) ? 0 : a->pkt_fine_head;
                        for (int j = 0; j < fn; j++) {
                            int idx = (fstart + j) % PKT_FINE_MAX;
                            PacketSample *s = &a->pkt_fine[idx];
                            if (s->time < cutoff) continue;
                            int bi = (int)((s->time - cutoff) / bucket_ms);
                            if (bi >= num_bars) bi = num_bars - 1;
                            bkt_bytes_rx[bi] += s->rx_bytes;
                            bkt_bytes_tx[bi] += s->tx_bytes;
                            bkt_bytes_rl[bi] += s->relay_bytes;
                            bkt_pkts_rx[bi]  += s->rx_delta;
                            bkt_pkts_tx[bi]  += s->tx_delta;
                            bkt_pkts_rl[bi]  += s->relay_delta;
                        }
                    } else {
                        int cn = a->pkt_coarse_count;
                        int cstart = (cn < PKT_COARSE_MAX) ? 0 : a->pkt_coarse_head;
                        int prb_rx = -1, prb_tx = 0, prb_rl = 0;
                        int prp_rx = 0, prp_tx = 0, prp_rl = 0;
                        for (int j = 0; j < cn; j++) {
                            int idx = (cstart + j) % PKT_COARSE_MAX;
                            PacketCoarse *c = &a->pkt_coarse[idx];
                            if (c->time < cutoff) {
                                prb_rx = c->rx_bytes_total; prb_tx = c->tx_bytes_total; prb_rl = c->relay_bytes_total;
                                prp_rx = c->rx_total; prp_tx = c->tx_total; prp_rl = c->relay_total;
                                continue;
                            }
                            if (prb_rx >= 0) {
                                int bi = (int)((c->time - cutoff) / bucket_ms);
                                if (bi >= num_bars) bi = num_bars - 1;
                                bkt_bytes_rx[bi] += c->rx_bytes_total - prb_rx;
                                bkt_bytes_tx[bi] += c->tx_bytes_total - prb_tx;
                                bkt_bytes_rl[bi] += c->relay_bytes_total - prb_rl;
                                bkt_pkts_rx[bi]  += c->rx_total - prp_rx;
                                bkt_pkts_tx[bi]  += c->tx_total - prp_tx;
                                bkt_pkts_rl[bi]  += c->relay_total - prp_rl;
                            }
                            prb_rx = c->rx_bytes_total; prb_tx = c->tx_bytes_total; prb_rl = c->relay_bytes_total;
                            prp_rx = c->rx_total; prp_tx = c->tx_total; prp_rl = c->relay_total;
                        }
                    }

                    /* convert to avg bytes/pkt per bucket */
                    for (int i = 0; i < num_bars; i++) {
                        lp_rx[vis] = bkt_pkts_rx[i] > 0 ? bkt_bytes_rx[i] / bkt_pkts_rx[i] : 0;
                        lp_tx[vis] = bkt_pkts_tx[i] > 0 ? bkt_bytes_tx[i] / bkt_pkts_tx[i] : 0;
                        lp_rl[vis] = bkt_pkts_rl[i] > 0 ? bkt_bytes_rl[i] / bkt_pkts_rl[i] : 0;
                        lp_t[vis]  = cutoff + bucket_ms * (uint32_t)i + bucket_ms / 2;
                        vis++;
                    }
                }

                if (vis >= 2) {
                    /* find max across all 3 series (min is always 0) */
                    int vmax = 1;
                    for (int j = 0; j < vis; j++) {
                        if (lp_rx[j] > vmax) vmax = lp_rx[j];
                        if (lp_tx[j] > vmax) vmax = lp_tx[j];
                        if (lp_rl[j] > vmax) vmax = lp_rl[j];
                    }
                    float vrange = (float)vmax;

                    /* Y-axis grid lines + right-aligned byte labels */
                    for (int g = 0; g <= 4; g++) {
                        float frac = g * 0.25f;
                        float gy = chart.y + chart.h * (1.0f - frac);
                        nk_stroke_line(canvas, chart.x, gy, chart.x + chart.w, gy,
                                       1.0f, nk_rgba(255, 255, 255, 20));
                        char ylbl[16];
                        int val = (int)(vmax * frac);
                        if (val >= 1024)
                            snprintf(ylbl, sizeof(ylbl), "%.1fK", val / 1024.0f);
                        else
                            snprintf(ylbl, sizeof(ylbl), "%d", val);
                        int slen = (int)strlen(ylbl);
                        float tw = font->width(font->userdata, font->height, ylbl, slen);
                        float lx = bounds.x + margin_l - 6 - tw;
                        if (lx < bounds.x) lx = bounds.x;
                        struct nk_rect lr = nk_rect(lx, gy - 6, tw + 2, 12);
                        nk_draw_text(canvas, lr, ylbl, slen, font, nk_rgba(0,0,0,0), label_col);
                    }

                    /* Y-axis line */
                    nk_stroke_line(canvas, chart.x, chart.y, chart.x, chart.y + chart.h,
                                   1.0f, nk_rgba(255, 255, 255, 60));

                    /* draw lines */
                    float prev_rx_x = 0, prev_rx_y = 0;
                    float prev_tx_x = 0, prev_tx_y = 0;
                    float prev_rl_x = 0, prev_rl_y = 0;

                    for (int j = 0; j < vis; j++) {
                        float t_frac = (float)(lp_t[j] - cutoff) / (float)window_ms;
                        float x   = chart.x + t_frac * chart.w;
                        float ry  = chart.y + chart.h * (1.0f - lp_rx[j] / vrange);
                        float ty  = chart.y + chart.h * (1.0f - lp_tx[j] / vrange);
                        float rly = chart.y + chart.h * (1.0f - lp_rl[j] / vrange);

                        if (j > 0) {
                            nk_stroke_line(canvas, prev_rx_x, prev_rx_y, x, ry,  1.5f, rx_col);
                            nk_stroke_line(canvas, prev_tx_x, prev_tx_y, x, ty,  1.5f, tx_col);
                            nk_stroke_line(canvas, prev_rl_x, prev_rl_y, x, rly, 1.5f, relay_col);
                        }

                        prev_rx_x = x; prev_rx_y = ry;
                        prev_tx_x = x; prev_tx_y = ty;
                        prev_rl_x = x; prev_rl_y = rly;
                    }
                } else {
                    /* no data yet — draw empty axis */
                    nk_stroke_line(canvas, chart.x, chart.y, chart.x, chart.y + chart.h,
                                   1.0f, nk_rgba(255, 255, 255, 60));
                    for (int g = 0; g <= 4; g++) {
                        float frac = g * 0.25f;
                        float gy = chart.y + chart.h * (1.0f - frac);
                        nk_stroke_line(canvas, chart.x, gy, chart.x + chart.w, gy,
                                       1.0f, nk_rgba(255, 255, 255, 20));
                        char ylbl[4] = "0B";
                        float tw = font->width(font->userdata, font->height, ylbl, 2);
                        float lx = bounds.x + margin_l - 6 - tw;
                        if (lx < bounds.x) lx = bounds.x;
                        struct nk_rect lr = nk_rect(lx, gy - 6, tw + 2, 12);
                        nk_draw_text(canvas, lr, ylbl, 2, font, nk_rgba(0,0,0,0), label_col);
                    }
                }
            }
        }

        /* line chart legend */
        {
            char legend[160];
            if (a->pkt_line_mode == 1) {
                /* avg mode: show overall averages */
                int avg_rx = a->rx_count  > 0 ? a->rx_bytes    / a->rx_count    : 0;
                int avg_tx = a->tx_count  > 0 ? a->tx_bytes    / a->tx_count    : 0;
                int avg_rl = a->relay_count > 0 ? a->relay_bytes / a->relay_count : 0;
                snprintf(legend, sizeof(legend),
                         "Avg bytes/pkt — RX:%dB  TX:%dB  Relay:%dB",
                         avg_rx, avg_tx, avg_rl);
            } else {
                char rx_s[16], tx_s[16], rl_s[16];
                if (a->rx_bytes >= 1048576) snprintf(rx_s, sizeof(rx_s), "%.1fMB", a->rx_bytes / 1048576.0f);
                else if (a->rx_bytes >= 1024) snprintf(rx_s, sizeof(rx_s), "%.1fKB", a->rx_bytes / 1024.0f);
                else snprintf(rx_s, sizeof(rx_s), "%dB", a->rx_bytes);
                if (a->tx_bytes >= 1048576) snprintf(tx_s, sizeof(tx_s), "%.1fMB", a->tx_bytes / 1048576.0f);
                else if (a->tx_bytes >= 1024) snprintf(tx_s, sizeof(tx_s), "%.1fKB", a->tx_bytes / 1024.0f);
                else snprintf(tx_s, sizeof(tx_s), "%dB", a->tx_bytes);
                if (a->relay_bytes >= 1048576) snprintf(rl_s, sizeof(rl_s), "%.1fMB", a->relay_bytes / 1048576.0f);
                else if (a->relay_bytes >= 1024) snprintf(rl_s, sizeof(rl_s), "%.1fKB", a->relay_bytes / 1024.0f);
                else snprintf(rl_s, sizeof(rl_s), "%dB", a->relay_bytes);
                snprintf(legend, sizeof(legend),
                         "Bytes per interval — Total: RX:%s  TX:%s  Relay:%s",
                         rx_s, tx_s, rl_s);
            }
            nk_layout_row_dynamic(ctx, 14, 1);
            nk_label_colored(ctx, legend, NK_TEXT_CENTERED, nk_rgb(150, 150, 150));
        }

        nk_group_end(ctx);
    }
}

/* ================================================================
 * OSM Tile Map
 * ================================================================ */

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* coordinate <-> tile math (standard Web Mercator) */
static double lon_to_tilex(double lon, int z) {
    return (lon + 180.0) / 360.0 * (1 << z);
}
static double lat_to_tiley(double lat, int z) {
    double r = lat * M_PI / 180.0;
    return (1.0 - log(tan(r) + 1.0/cos(r)) / M_PI) / 2.0 * (1 << z);
}
static double tilex_to_lon(double x, int z) {
    return x / (1 << z) * 360.0 - 180.0;
}
static double tiley_to_lat(double y, int z) {
    double n = M_PI - 2.0 * M_PI * y / (1 << z);
    return 180.0 / M_PI * atan(0.5 * (exp(n) - exp(-n)));
}

/* curl write callback — appends to a dynamic buffer */
typedef struct { uint8_t *data; size_t len, cap; } CurlBuf;

static size_t curl_write_cb(void *ptr, size_t size, size_t nmemb, void *userdata) {
    CurlBuf *buf = (CurlBuf *)userdata;
    size_t total = size * nmemb;
    if (buf->len + total > buf->cap) {
        size_t newcap = (buf->cap == 0) ? 4096 : buf->cap * 2;
        while (newcap < buf->len + total) newcap *= 2;
        uint8_t *tmp = (uint8_t *)realloc(buf->data, newcap);
        if (!tmp) return 0;
        buf->data = tmp;
        buf->cap = newcap;
    }
    memcpy(buf->data + buf->len, ptr, total);
    buf->len += total;
    return total;
}

/* ensure cache directory exists */
static void map_ensure_dir(const char *path) {
    char tmp[512];
    snprintf(tmp, sizeof(tmp), "%s", path);
    for (char *p = tmp + 1; *p; p++) {
        if (*p == '/') {
            *p = '\0';
            mkdir(tmp, 0755);
            *p = '/';
        }
    }
    mkdir(tmp, 0755);
}

/* ---- async tile fetcher (worker thread) ---- */

/* worker: fetch one tile to pixels (disk cache + HTTP). called on worker thread. */
static uint8_t *tile_fetch_pixels(CURL *curl, int z, int x, int y, int *ow, int *oh) {
    const char *home = getenv("HOME");
    if (!home) home = "/tmp";
    char dir[512], path[512];
    snprintf(dir, sizeof(dir), "%s/.cache/meshgui/tiles/%d/%d", home, z, x);
    snprintf(path, sizeof(path), "%s/%d.png", dir, y);

    /* try disk cache */
    int ic;
    uint8_t *pixels = stbi_load(path, ow, oh, &ic, 4);
    if (pixels) return pixels;

    /* download */
    char url[256];
    snprintf(url, sizeof(url), "https://tile.openstreetmap.org/%d/%d/%d.png", z, x, y);

    CurlBuf buf = {0};
    curl_easy_reset(curl);
    curl_easy_setopt(curl, CURLOPT_URL, url);
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, curl_write_cb);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, &buf);
    curl_easy_setopt(curl, CURLOPT_USERAGENT, "MeshGUI/0.1 (meshtastic node map)");
    curl_easy_setopt(curl, CURLOPT_TIMEOUT, 10L);
    curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 1L);

    CURLcode res = curl_easy_perform(curl);
    long http_code = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &http_code);

    if (res != CURLE_OK || http_code != 200 || buf.len == 0) {
        free(buf.data);
        return NULL;
    }

    /* save to disk cache */
    map_ensure_dir(dir);
    FILE *f = fopen(path, "wb");
    if (f) { fwrite(buf.data, 1, buf.len, f); fclose(f); }

    pixels = stbi_load_from_memory(buf.data, (int)buf.len, ow, oh, &ic, 4);
    free(buf.data);
    return pixels;
}

static void *tile_worker(void *arg) {
    TileFetcher *tf = (TileFetcher *)arg;

    while (1) {
        TileRequest req;

        pthread_mutex_lock(&tf->mutex);
        while (tf->req_count == 0 && tf->running)
            pthread_cond_wait(&tf->cond, &tf->mutex);
        if (!tf->running) { pthread_mutex_unlock(&tf->mutex); break; }

        /* dequeue request */
        req = tf->req_queue[tf->req_head];
        tf->req_head = (tf->req_head + 1) % TILE_QUEUE_MAX;
        tf->req_count--;
        pthread_mutex_unlock(&tf->mutex);

        /* fetch (blocking I/O, but off main thread) */
        int w = 0, h = 0;
        uint8_t *pixels = tile_fetch_pixels(tf->curl, req.zoom, req.tx, req.ty, &w, &h);

        /* enqueue result */
        pthread_mutex_lock(&tf->mutex);
        /* remove from pending list */
        for (int i = 0; i < tf->pending_count; i++) {
            if (tf->pending[i].zoom == req.zoom && tf->pending[i].tx == req.tx && tf->pending[i].ty == req.ty) {
                tf->pending[i] = tf->pending[--tf->pending_count];
                break;
            }
        }
        if (pixels && tf->res_count < TILE_QUEUE_MAX) {
            TileResult *r = &tf->res_queue[tf->res_count++];
            r->zoom = req.zoom;
            r->tx = req.tx;
            r->ty = req.ty;
            r->pixels = pixels;
            r->w = w;
            r->h = h;
        } else {
            stbi_image_free(pixels);
        }
        pthread_mutex_unlock(&tf->mutex);
    }
    return NULL;
}

static TileFetcher *tile_fetcher_start(void) {
    TileFetcher *tf = (TileFetcher *)calloc(1, sizeof(TileFetcher));
    if (!tf) return NULL;
    tf->running = true;
    tf->curl = curl_easy_init();
    pthread_mutex_init(&tf->mutex, NULL);
    pthread_cond_init(&tf->cond, NULL);
    pthread_create(&tf->thread, NULL, tile_worker, tf);
    return tf;
}

static void tile_fetcher_stop(TileFetcher *tf) {
    if (!tf) return;
    pthread_mutex_lock(&tf->mutex);
    tf->running = false;
    tf->req_count = 0;  /* drain pending requests so worker exits after current fetch */
    pthread_cond_signal(&tf->cond);
    pthread_mutex_unlock(&tf->mutex);
    pthread_join(tf->thread, NULL);
    /* free any unprocessed results */
    for (int i = 0; i < tf->res_count; i++)
        stbi_image_free(tf->res_queue[i].pixels);
    curl_easy_cleanup(tf->curl);
    pthread_mutex_destroy(&tf->mutex);
    pthread_cond_destroy(&tf->cond);
    free(tf);
}

/* request a tile fetch (non-blocking, deduplicates) */
static void tile_fetcher_request(TileFetcher *tf, int z, int x, int y) {
    pthread_mutex_lock(&tf->mutex);
    /* already pending? */
    for (int i = 0; i < tf->pending_count; i++) {
        if (tf->pending[i].zoom == z && tf->pending[i].tx == x && tf->pending[i].ty == y) {
            pthread_mutex_unlock(&tf->mutex);
            return;
        }
    }
    /* queue full? */
    if (tf->req_count >= TILE_QUEUE_MAX || tf->pending_count >= TILE_QUEUE_MAX) {
        pthread_mutex_unlock(&tf->mutex);
        return;
    }
    int tail = (tf->req_head + tf->req_count) % TILE_QUEUE_MAX;
    tf->req_queue[tail] = (TileRequest){z, x, y};
    tf->req_count++;
    tf->pending[tf->pending_count++] = (TileRequest){z, x, y};
    pthread_cond_signal(&tf->cond);
    pthread_mutex_unlock(&tf->mutex);
}

/* main thread: collect completed tiles into SDL textures. call once per frame. */
static void map_process_results(App *a) {
    TileFetcher *tf = a->fetcher;
    if (!tf) return;

    pthread_mutex_lock(&tf->mutex);
    int n = tf->res_count;
    /* copy results out so we can unlock quickly */
    TileResult results[TILE_QUEUE_MAX];
    if (n > 0) {
        memcpy(results, tf->res_queue, n * sizeof(TileResult));
        tf->res_count = 0;
    }
    pthread_mutex_unlock(&tf->mutex);

    uint32_t now = get_ticks();
    for (int i = 0; i < n; i++) {
        TileResult *r = &results[i];
        SDL_Texture *tex = SDL_CreateTexture(a->renderer,
            SDL_PIXELFORMAT_ABGR8888, SDL_TEXTUREACCESS_STATIC, r->w, r->h);
        if (tex) {
            SDL_UpdateTexture(tex, NULL, r->pixels, r->w * 4);
            SDL_SetTextureBlendMode(tex, SDL_BLENDMODE_BLEND);

            /* insert into cache */
            int slot = -1;
            if (a->map_tile_count < MAP_TILE_MAX) {
                slot = a->map_tile_count++;
            } else {
                uint32_t oldest = UINT32_MAX;
                for (int j = 0; j < MAP_TILE_MAX; j++) {
                    if (a->map_tiles[j].last_use < oldest) {
                        oldest = a->map_tiles[j].last_use;
                        slot = j;
                    }
                }
                if (a->map_tiles[slot].tex)
                    SDL_DestroyTexture(a->map_tiles[slot].tex);
            }
            a->map_tiles[slot].zoom = r->zoom;
            a->map_tiles[slot].tx = r->tx;
            a->map_tiles[slot].ty = r->ty;
            a->map_tiles[slot].tex = tex;
            a->map_tiles[slot].last_use = now;
        }
        stbi_image_free(r->pixels);
    }
}

/* look up a tile in memory cache; if missing, queue async fetch and return NULL */
static MapTile *map_get_tile(App *a, int z, int x, int y) {
    uint32_t now = get_ticks();

    /* wrap tile x coordinate */
    int max_tile = 1 << z;
    x = ((x % max_tile) + max_tile) % max_tile;

    /* search cache */
    for (int i = 0; i < a->map_tile_count; i++) {
        if (a->map_tiles[i].zoom == z && a->map_tiles[i].tx == x && a->map_tiles[i].ty == y) {
            a->map_tiles[i].last_use = now;
            return &a->map_tiles[i];
        }
    }

    /* not cached — request async fetch, return NULL for now */
    if (a->fetcher)
        tile_fetcher_request(a->fetcher, z, x, y);
    return NULL;
}

/* cache-only lookup — no fetch triggered, for fallback drawing */
static MapTile *map_cache_lookup(App *a, int z, int x, int y) {
    int max_tile = 1 << z;
    x = ((x % max_tile) + max_tile) % max_tile;
    for (int i = 0; i < a->map_tile_count; i++) {
        if (a->map_tiles[i].zoom == z && a->map_tiles[i].tx == x && a->map_tiles[i].ty == y)
            return &a->map_tiles[i];
    }
    return NULL;
}

static void map_free_tiles(App *a) {
    for (int i = 0; i < a->map_tile_count; i++) {
        if (a->map_tiles[i].tex)
            SDL_DestroyTexture(a->map_tiles[i].tex);
    }
    a->map_tile_count = 0;
}

/* ================================================================
 * Map Node Packet Detail Popup
 * ================================================================ */
static void gui_map_node_pkts(struct nk_context *ctx, App *a) {
    if (!a->show_map_node_pkts) return;

    /* find node name */
    const char *nname = node_name(a, a->map_pkt_node);
    char title[128];
    snprintf(title, sizeof(title), "Packets - %s (!%08x)", nname, a->map_pkt_node);

    float dw = 900, dh = 480;
    struct nk_rect bounds = nk_rect(120, 100, dw, dh);

    if (nk_begin(ctx, "NodePkts", bounds,
                 NK_WINDOW_TITLE | NK_WINDOW_BORDER | NK_WINDOW_MOVABLE |
                 NK_WINDOW_CLOSABLE | NK_WINDOW_SCALABLE | NK_WINDOW_NO_SCROLLBAR)) {

        /* set window title via label since nk_begin title is static */
        nk_layout_row_dynamic(ctx, 22, 1);
        nk_label_colored(ctx, title, NK_TEXT_LEFT, nk_rgb(160, 200, 240));

        float iw = nk_window_get_content_region(ctx).w - 16;

        /* count matching packets */
        int match_count = 0;
        for (int i = 0; i < a->relay_log_count; i++) {
            int ri = (a->relay_log_head - 1 - (a->relay_log_count - 1 - i) + RELAY_LOG_MAX * 2) % RELAY_LOG_MAX;
            if (a->relay_log[ri].from_num == a->map_pkt_node)
                match_count++;
        }

        char sum[64];
        snprintf(sum, sizeof(sum), "%d packets from this node", match_count);
        nk_layout_row_dynamic(ctx, 18, 1);
        nk_label_colored(ctx, sum, NK_TEXT_LEFT, nk_rgb(140, 160, 180));

        /* column widths: Time | Type | Ch | SNR | RSSI | Hops | Payload */
        float cols[] = {
            iw * 0.12f,   /* Time    */
            iw * 0.10f,   /* Type    */
            iw * 0.05f,   /* Ch      */
            iw * 0.08f,   /* SNR     */
            iw * 0.08f,   /* RSSI    */
            iw * 0.08f,   /* Hops    */
            iw * 0.49f,   /* Payload */
        };
        struct nk_color hdr_col = nk_rgb(200, 210, 220);

        /* header */
        nk_layout_row(ctx, NK_STATIC, 20, 7, cols);
        nk_label_colored(ctx, "Time",    NK_TEXT_LEFT,  hdr_col);
        nk_label_colored(ctx, "Type",    NK_TEXT_LEFT,  hdr_col);
        nk_label_colored(ctx, "Ch",      NK_TEXT_LEFT,  hdr_col);
        nk_label_colored(ctx, "SNR",     NK_TEXT_RIGHT, hdr_col);
        nk_label_colored(ctx, "RSSI",    NK_TEXT_RIGHT, hdr_col);
        nk_label_colored(ctx, "Hops",    NK_TEXT_RIGHT, hdr_col);
        nk_label_colored(ctx, "Payload", NK_TEXT_LEFT,  hdr_col);

        /* scrollable body */
        float body_h = dh - 130;
        if (body_h < 60) body_h = 60;
        nk_layout_row_static(ctx, body_h, (int)iw, 1);
        if (nk_group_begin(ctx, "NodePktTable", NK_WINDOW_BORDER)) {
            for (int i = a->relay_log_count - 1; i >= 0; i--) {
                int ri = (a->relay_log_head - 1 - (a->relay_log_count - 1 - i) + RELAY_LOG_MAX * 2) % RELAY_LOG_MAX;
                RelayEntry *re = &a->relay_log[ri];
                if (re->from_num != a->map_pkt_node) continue;

                struct nk_color row_col = re->encrypted
                    ? nk_rgb(255, 140, 140)   /* red tint for encrypted */
                    : nk_rgb(180, 200, 180);  /* green tint for decoded */

                nk_layout_row(ctx, NK_STATIC, 18, 7, cols);

                /* time */
                char tbuf[24];
                fmt_datetime(re->time, tbuf, sizeof(tbuf));
                nk_label_colored(ctx, tbuf, NK_TEXT_LEFT, row_col);

                /* type */
                nk_label_colored(ctx, re->portnum ? portnum_name(re->portnum) : "ENC",
                                 NK_TEXT_LEFT, row_col);

                /* channel */
                char chbuf[8];
                snprintf(chbuf, sizeof(chbuf), "%d", re->channel);
                nk_label_colored(ctx, chbuf, NK_TEXT_LEFT, row_col);

                /* snr */
                char sbuf[16];
                snprintf(sbuf, sizeof(sbuf), "%.1f", re->snr);
                nk_label_colored(ctx, sbuf, NK_TEXT_RIGHT, row_col);

                /* rssi */
                char rbuf[16];
                snprintf(rbuf, sizeof(rbuf), "%d", re->rssi);
                nk_label_colored(ctx, rbuf, NK_TEXT_RIGHT, row_col);

                /* hops */
                char hbuf[24];
                if (re->hop_start > 0)
                    snprintf(hbuf, sizeof(hbuf), "%d/%d",
                             re->hop_start - re->hop_limit, re->hop_start);
                else if (re->hop_limit > 0)
                    snprintf(hbuf, sizeof(hbuf), "?/%d", re->hop_limit);
                else
                    snprintf(hbuf, sizeof(hbuf), "0");
                nk_label_colored(ctx, hbuf, NK_TEXT_RIGHT, row_col);

                /* payload preview */
                nk_label_colored(ctx,
                    re->payload_preview[0] ? re->payload_preview : (re->encrypted ? "(encrypted)" : "--"),
                    NK_TEXT_LEFT, row_col);
            }
            nk_group_end(ctx);
        }
    } else {
        a->show_map_node_pkts = false;
    }
    nk_end(ctx);
}

static void gui_map(struct nk_context *ctx, App *a) {
    if (!a->show_map) return;

    /* auto-center on first open: prefer own node, else centroid of all nodes */
    if (!a->map_centered) {
        float sum_lat = 0, sum_lon = 0;
        int cnt = 0;
        bool found_me = false;
        for (int i = 0; i < a->node_count; i++) {
            MeshNode *n = &a->nodes[i];
            if (!n->has_position) continue;
            float lat = (float)(n->latitude_i / 1e7);
            float lon = (float)(n->longitude_i / 1e7);
            sum_lat += lat;
            sum_lon += lon;
            cnt++;
            if (n->num == a->my_node_num) {
                a->map_center_lat = lat;
                a->map_center_lon = lon;
                found_me = true;
            }
        }
        if (!found_me && cnt > 0) {
            a->map_center_lat = sum_lat / cnt;
            a->map_center_lon = sum_lon / cnt;
        }
        if (cnt > 0) {
            a->map_centered = true;
            /* pick a reasonable zoom based on node spread */
            if (cnt == 1) {
                a->map_zoom = 14;
            } else {
                float min_lat = 90, max_lat = -90, min_lon = 180, max_lon = -180;
                for (int i = 0; i < a->node_count; i++) {
                    if (!a->nodes[i].has_position) continue;
                    float lat = (float)(a->nodes[i].latitude_i / 1e7);
                    float lon = (float)(a->nodes[i].longitude_i / 1e7);
                    if (lat < min_lat) min_lat = lat;
                    if (lat > max_lat) max_lat = lat;
                    if (lon < min_lon) min_lon = lon;
                    if (lon > max_lon) max_lon = lon;
                }
                float span = (max_lat - min_lat);
                float dlon = max_lon - min_lon;
                if (dlon > span) span = dlon;
                int z = 16;
                while (z > MAP_ZOOM_MIN && span > 180.0f / (1 << z)) z--;
                a->map_zoom = z;
            }
        }
    }

    if (nk_begin(ctx, "Node Map", nk_rect(50, 50, 900, 700),
                 NK_WINDOW_MOVABLE | NK_WINDOW_SCALABLE | NK_WINDOW_CLOSABLE |
                 NK_WINDOW_TITLE | NK_WINDOW_BORDER | NK_WINDOW_NO_SCROLLBAR)) {

        float spacing_y = ctx->style.window.spacing.y;
        float toolbar_h = 28;
        float legend_h = 16;
        float canvas_h = 100;

        /* toolbar */
        nk_layout_row_dynamic(ctx, toolbar_h, 7);
        if (nk_button_label(ctx, "Zoom +") && a->map_zoom < MAP_ZOOM_MAX)
            a->map_zoom++;
        if (nk_button_label(ctx, "Zoom -") && a->map_zoom > MAP_ZOOM_MIN)
            a->map_zoom--;
        {
            char zl[16];
            snprintf(zl, sizeof(zl), "Z: %d", a->map_zoom);
            nk_label(ctx, zl, NK_TEXT_CENTERED);
        }
        if (nk_button_label(ctx, "Center on me")) {
            /* find own node */
            for (int i = 0; i < a->node_count; i++) {
                if (a->nodes[i].num == a->my_node_num && a->nodes[i].has_position) {
                    a->map_center_lat = (float)(a->nodes[i].latitude_i / 1e7);
                    a->map_center_lon = (float)(a->nodes[i].longitude_i / 1e7);
                    break;
                }
            }
        }
        if (nk_button_label(ctx, "Fit all")) {
            /* fit all nodes with positions */
            float min_lat = 90, max_lat = -90, min_lon = 180, max_lon = -180;
            int cnt = 0;
            for (int i = 0; i < a->node_count; i++) {
                if (!a->nodes[i].has_position) continue;
                float lat = (float)(a->nodes[i].latitude_i / 1e7);
                float lon = (float)(a->nodes[i].longitude_i / 1e7);
                if (lat < min_lat) min_lat = lat;
                if (lat > max_lat) max_lat = lat;
                if (lon < min_lon) min_lon = lon;
                if (lon > max_lon) max_lon = lon;
                cnt++;
            }
            if (cnt > 0) {
                a->map_center_lat = (min_lat + max_lat) / 2;
                a->map_center_lon = (min_lon + max_lon) / 2;
                if (cnt == 1) { a->map_zoom = 14; }
                else {
                    /* rough zoom to fit bounding box */
                    float dlat = max_lat - min_lat;
                    float dlon = max_lon - min_lon;
                    float span = dlat > dlon ? dlat : dlon;
                    int z = 16;
                    while (z > MAP_ZOOM_MIN && span > 180.0f / (1 << z)) z--;
                    a->map_zoom = z;
                }
            }
        }
        {
            char pos[48];
            snprintf(pos, sizeof(pos), "%.4f, %.4f", a->map_center_lat, a->map_center_lon);
            nk_label(ctx, pos, NK_TEXT_CENTERED);
        }
        /* map canvas — fills remaining space between toolbar and legend.
         * at_y is the cursor after the toolbar row. row.height already includes spacing_y.
         * Remaining = content bottom - at_y - (legend_h + spacing_y for legend row) */
        {
            struct nk_rect content = nk_window_get_content_region(ctx);
            struct nk_window *win = ctx->current;
            float bottom = content.y + content.h;
            float remaining = bottom - win->layout->at_y;
            canvas_h = remaining - legend_h - spacing_y;
            if (canvas_h < 100) canvas_h = 100;
        }
        nk_layout_row_dynamic(ctx, canvas_h, 1);
        struct nk_rect bounds;
        enum nk_widget_layout_states wstate = nk_widget(&bounds, ctx);
        struct nk_command_buffer *canvas = nk_window_get_canvas(ctx);
        if (wstate == NK_WIDGET_INVALID) goto map_end;

        /* clip all map drawing to the widget bounds so tiles don't bleed outside */
        struct nk_rect prev_clip = canvas->clip;
        nk_push_scissor(canvas, bounds);

        /* fill background */
        nk_fill_rect(canvas, bounds, 0, nk_rgb(30, 30, 40));

        /* handle mouse input for pan/zoom */
        struct nk_input *input = &ctx->input;
        bool mouse_in = nk_input_is_mouse_hovering_rect(input, bounds);

        if (mouse_in) {
            /* scroll to zoom */
            float scroll = input->mouse.scroll_delta.y;
            if (scroll > 0 && a->map_zoom < MAP_ZOOM_MAX) {
                a->map_zoom++;
            } else if (scroll < 0 && a->map_zoom > MAP_ZOOM_MIN) {
                a->map_zoom--;
            }

            /* drag to pan */
            if (nk_input_is_mouse_pressed(input, NK_BUTTON_LEFT)) {
                a->map_dragging = true;
                a->map_drag_x = (int)input->mouse.pos.x;
                a->map_drag_y = (int)input->mouse.pos.y;
                a->map_drag_start_lat = a->map_center_lat;
                a->map_drag_start_lon = a->map_center_lon;
            }
        }
        if (a->map_dragging) {
            if (nk_input_is_mouse_down(input, NK_BUTTON_LEFT)) {
                int dx = (int)input->mouse.pos.x - a->map_drag_x;
                int dy = (int)input->mouse.pos.y - a->map_drag_y;
                /* convert pixel delta to lat/lon delta */
                double tiles_wide = bounds.w / (double)MAP_TILE_SIZE;
                double lon_span = 360.0 / (1 << a->map_zoom) * tiles_wide;
                double lon_per_px = lon_span / bounds.w;
                double lat_per_px = lon_per_px; /* approximate for Mercator near center */
                a->map_center_lon = a->map_drag_start_lon - (float)(dx * lon_per_px);
                a->map_center_lat = a->map_drag_start_lat + (float)(dy * lat_per_px);
                /* clamp */
                if (a->map_center_lat > 85.0f) a->map_center_lat = 85.0f;
                if (a->map_center_lat < -85.0f) a->map_center_lat = -85.0f;
                while (a->map_center_lon > 180.0f) a->map_center_lon -= 360.0f;
                while (a->map_center_lon < -180.0f) a->map_center_lon += 360.0f;
            } else {
                a->map_dragging = false;
            }
        }

        /* compute visible tile range */
        int z = a->map_zoom;
        double center_tx = lon_to_tilex(a->map_center_lon, z);
        double center_ty = lat_to_tiley(a->map_center_lat, z);

        /* pixel offset of center tile within the widget */
        double px_off_x = bounds.x + bounds.w / 2.0 - (center_tx - floor(center_tx)) * MAP_TILE_SIZE;
        double px_off_y = bounds.y + bounds.h / 2.0 - (center_ty - floor(center_ty)) * MAP_TILE_SIZE;
        int base_tx = (int)floor(center_tx);
        int base_ty = (int)floor(center_ty);

        /* how many tiles needed each direction */
        int tiles_left  = (int)ceil((px_off_x - bounds.x) / MAP_TILE_SIZE) + 1;
        int tiles_right = (int)ceil((bounds.x + bounds.w - px_off_x) / MAP_TILE_SIZE) + 1;
        int tiles_up    = (int)ceil((px_off_y - bounds.y) / MAP_TILE_SIZE) + 1;
        int tiles_down  = (int)ceil((bounds.y + bounds.h - px_off_y) / MAP_TILE_SIZE) + 1;
        int max_tile = 1 << z;

        /* draw tiles */
        for (int dy = -tiles_up; dy <= tiles_down; dy++) {
            for (int dx = -tiles_left; dx <= tiles_right; dx++) {
                int tx = base_tx + dx;
                int ty = base_ty + dy;
                if (ty < 0 || ty >= max_tile) continue;

                float draw_x = (float)(px_off_x + dx * MAP_TILE_SIZE);
                float draw_y = (float)(px_off_y + dy * MAP_TILE_SIZE);

                /* clip check */
                if (draw_x + MAP_TILE_SIZE < bounds.x || draw_x > bounds.x + bounds.w) continue;
                if (draw_y + MAP_TILE_SIZE < bounds.y || draw_y > bounds.y + bounds.h) continue;

                MapTile *mt = map_get_tile(a, z, tx, ty);
                if (mt && mt->tex) {
                    struct nk_image img = nk_image_ptr(mt->tex);
                    nk_draw_image(canvas, nk_rect(draw_x, draw_y, MAP_TILE_SIZE, MAP_TILE_SIZE),
                                  &img, nk_rgb(255, 255, 255));
                } else {
                    /* fallback: draw scaled parent tile to avoid blink */
                    bool drew_fallback = false;
                    int pz = z, px = tx, py = ty;
                    for (int up = 0; up < 4 && pz > MAP_ZOOM_MIN; up++) {
                        int qx = px & 1, qy = py & 1;  /* quadrant within parent */
                        pz--; px >>= 1; py >>= 1;
                        MapTile *parent = map_cache_lookup(a, pz, px, py);
                        if (parent && parent->tex) {
                            /* compute sub-region of parent tile to show */
                            int scale = 1 << (z - pz);
                            int sub_size = MAP_TILE_SIZE / scale;
                            /* tile coords relative to parent */
                            int rel_x = ((((tx % (1 << z)) + (1 << z)) % (1 << z)) - (px * scale));
                            int rel_y = ty - (py * scale);
                            int src_x = rel_x * sub_size;
                            int src_y = rel_y * sub_size;
                            struct nk_image img = nk_subimage_ptr(parent->tex,
                                MAP_TILE_SIZE, MAP_TILE_SIZE,
                                nk_rect((float)src_x, (float)src_y,
                                        (float)sub_size, (float)sub_size));
                            nk_draw_image(canvas,
                                nk_rect(draw_x, draw_y, MAP_TILE_SIZE, MAP_TILE_SIZE),
                                &img, nk_rgb(255, 255, 255));
                            drew_fallback = true;
                            break;
                        }
                    }
                    if (!drew_fallback) {
                        /* also try children (zoomed out): draw 4 cached children scaled down */
                        int cz = z + 1;
                        if (cz <= MAP_ZOOM_MAX) {
                            int cx0 = tx * 2, cy0 = ty * 2;
                            int have = 0;
                            for (int cy = cy0; cy < cy0 + 2; cy++)
                                for (int cx = cx0; cx < cx0 + 2; cx++)
                                    if (map_cache_lookup(a, cz, cx, cy)) have++;
                            if (have == 4) {
                                float half = MAP_TILE_SIZE / 2.0f;
                                for (int cy = 0; cy < 2; cy++) {
                                    for (int cx = 0; cx < 2; cx++) {
                                        MapTile *child = map_cache_lookup(a, cz, cx0+cx, cy0+cy);
                                        if (child && child->tex) {
                                            struct nk_image cimg = nk_image_ptr(child->tex);
                                            nk_draw_image(canvas,
                                                nk_rect(draw_x + cx*half, draw_y + cy*half, half, half),
                                                &cimg, nk_rgb(255, 255, 255));
                                        }
                                    }
                                }
                                drew_fallback = true;
                            }
                        }
                    }
                    if (!drew_fallback) {
                        nk_fill_rect(canvas, nk_rect(draw_x, draw_y, MAP_TILE_SIZE, MAP_TILE_SIZE),
                                     0, nk_rgb(40, 40, 50));
                    }
                }
            }
        }

        /* draw node markers */
        int node_num_label = 0;
        for (int i = 0; i < a->node_count; i++) {
            MeshNode *n = &a->nodes[i];
            if (!n->has_position) continue;
            node_num_label++;
            double lat = n->latitude_i / 1e7;
            double lon = n->longitude_i / 1e7;
            double ntx = lon_to_tilex(lon, z);
            double nty = lat_to_tiley(lat, z);

            float nx = (float)(px_off_x + (ntx - base_tx) * MAP_TILE_SIZE);
            float ny = (float)(px_off_y + (nty - base_ty) * MAP_TILE_SIZE);

            /* skip if outside bounds */
            if (nx < bounds.x - 10 || nx > bounds.x + bounds.w + 10) continue;
            if (ny < bounds.y - 10 || ny > bounds.y + bounds.h + 10) continue;

            /* pick color by hop count */
            struct nk_color col;
            if (n->num == a->my_node_num)
                col = nk_rgb(80, 255, 80);    /* green = self */
            else switch (n->hops_away) {
                case 0:  col = nk_rgb(255, 255, 80);  break; /* yellow = direct */
                case 1:  col = nk_rgb(255, 180, 40);  break; /* orange = 1 hop */
                case 2:  col = nk_rgb(255, 100, 60);  break; /* red-orange = 2 hops */
                case 3:  col = nk_rgb(200, 80, 200);  break; /* purple = 3 hops */
                default: col = nk_rgb(140, 140, 160);  break; /* gray = 4+ hops */
            }

            /* dot */
            float dot_r = (n->num == a->sel_node) ? 7.0f : 5.0f;
            nk_fill_circle(canvas, nk_rect(nx - dot_r, ny - dot_r, dot_r*2, dot_r*2), col);
            nk_stroke_circle(canvas, nk_rect(nx - dot_r, ny - dot_r, dot_r*2, dot_r*2),
                             1, nk_rgb(0, 0, 0));

            /* numbered label */
            const char *name = n->long_name[0] ? n->long_name : n->short_name;
            char label[80];
            if (name[0])
                snprintf(label, sizeof(label), "%d. %s", node_num_label, name);
            else
                snprintf(label, sizeof(label), "%d", node_num_label);
            {
                struct nk_rect lr = nk_rect(nx + dot_r + 2, ny - 7, 140, 14);
                nk_draw_text(canvas, lr, label, (int)strlen(label),
                             ctx->style.font, nk_rgb(0, 0, 0), col);
            }

            /* click to select, double-click for packet detail */
            if (mouse_in && nk_input_is_mouse_click_in_rect(input, NK_BUTTON_LEFT,
                    nk_rect(nx - 10, ny - 10, 20, 20))) {
                uint32_t now = get_ticks();
                if (a->map_last_click_node == n->num &&
                    now - a->map_last_click_time < 400) {
                    /* double-click: open packet detail */
                    a->show_map_node_pkts = true;
                    a->map_pkt_node = n->num;
                    a->map_last_click_time = 0;
                } else {
                    a->sel_node = n->num;
                    a->scroll_to_sel = true;
                    a->map_last_click_time = now;
                    a->map_last_click_node = n->num;
                }
            }
        }

        /* info box for selected node */
        if (a->sel_node) {
            for (int i = 0; i < a->node_count; i++) {
                MeshNode *n = &a->nodes[i];
                if (n->num != a->sel_node || !n->has_position) continue;
                double lat = n->latitude_i / 1e7;
                double lon = n->longitude_i / 1e7;
                double ntx = lon_to_tilex(lon, z);
                double nty = lat_to_tiley(lat, z);
                float nx = (float)(px_off_x + (ntx - base_tx) * MAP_TILE_SIZE);
                float ny = (float)(px_off_y + (nty - base_ty) * MAP_TILE_SIZE);
                if (nx < bounds.x || nx > bounds.x + bounds.w) break;
                if (ny < bounds.y || ny > bounds.y + bounds.h) break;

                /* build info lines */
                char line1[80], line2[80], line3[80], line4[80];
                snprintf(line1, sizeof(line1), "%s [%s]",
                         n->long_name[0] ? n->long_name : "?", n->short_name);
                snprintf(line2, sizeof(line2), "%s  Hops:%d  SNR:%.1f",
                         hw_model_name(n->hw_model), n->hops_away, n->snr);
                snprintf(line3, sizeof(line3), "%.5f, %.5f  Alt:%dm",
                         lat, lon, n->altitude);
                char ts[16];
                fmt_ago(n->last_heard, ts, sizeof(ts));
                if (n->battery_level > 0)
                    snprintf(line4, sizeof(line4), "Seen:%s  Batt:%d%%  %.1fV",
                             ts, n->battery_level, n->voltage);
                else
                    snprintf(line4, sizeof(line4), "Seen:%s", ts);

                float box_w = 240, box_h = 68, pad = 4;
                float bx = nx + 10, by = ny - box_h - 5;
                /* keep box inside bounds */
                if (bx + box_w > bounds.x + bounds.w) bx = nx - box_w - 10;
                if (by < bounds.y) by = ny + 10;
                if (bx < bounds.x) bx = bounds.x + 2;

                nk_fill_rect(canvas, nk_rect(bx, by, box_w, box_h), 4, nk_rgba(20, 20, 30, 220));
                nk_stroke_rect(canvas, nk_rect(bx, by, box_w, box_h), 4, 1, nk_rgb(100, 100, 120));

                const struct nk_user_font *font = ctx->style.font;
                struct nk_color white = nk_rgb(240, 240, 240);
                struct nk_color dim = nk_rgb(160, 160, 170);
                float lh = 15;
                nk_draw_text(canvas, nk_rect(bx+pad, by+pad, box_w-2*pad, lh),
                             line1, (int)strlen(line1), font, nk_rgba(0,0,0,0), white);
                nk_draw_text(canvas, nk_rect(bx+pad, by+pad+lh, box_w-2*pad, lh),
                             line2, (int)strlen(line2), font, nk_rgba(0,0,0,0), dim);
                nk_draw_text(canvas, nk_rect(bx+pad, by+pad+lh*2, box_w-2*pad, lh),
                             line3, (int)strlen(line3), font, nk_rgba(0,0,0,0), dim);
                nk_draw_text(canvas, nk_rect(bx+pad, by+pad+lh*3, box_w-2*pad, lh),
                             line4, (int)strlen(line4), font, nk_rgba(0,0,0,0), dim);
                break;
            }
        }

        /* restore clip rect so subsequent widgets aren't clipped to the map area */
        nk_push_scissor(canvas, prev_clip);

map_end:
        /* legend */
        nk_layout_row_dynamic(ctx, legend_h, 7);
        nk_label_colored(ctx, "You", NK_TEXT_CENTERED, nk_rgb(80, 255, 80));
        nk_label_colored(ctx, "Direct", NK_TEXT_CENTERED, nk_rgb(255, 255, 80));
        nk_label_colored(ctx, "1 hop", NK_TEXT_CENTERED, nk_rgb(255, 180, 40));
        nk_label_colored(ctx, "2 hops", NK_TEXT_CENTERED, nk_rgb(255, 100, 60));
        nk_label_colored(ctx, "3 hops", NK_TEXT_CENTERED, nk_rgb(200, 80, 200));
        nk_label_colored(ctx, "4+", NK_TEXT_CENTERED, nk_rgb(140, 140, 160));
        {
            char nc[32];
            int cnt = 0;
            for (int i = 0; i < a->node_count; i++)
                if (a->nodes[i].has_position) cnt++;
            snprintf(nc, sizeof(nc), "%d nodes", cnt);
            nk_label(ctx, nc, NK_TEXT_CENTERED);
        }

    } else {
        a->show_map = false;
    }
    nk_end(ctx);
}

static void gui_connected(struct nk_context *ctx, App *a) {
    /* menu bar */
    nk_menubar_begin(ctx);
    nk_layout_row_begin(ctx, NK_STATIC, 25, 4);

    /* File */
    nk_layout_row_push(ctx, 45);
    if (nk_menu_begin_label(ctx, "File", NK_TEXT_LEFT, nk_vec2(180, 160))) {
        nk_layout_row_dynamic(ctx, 25, 1);
        if (nk_menu_item_label(ctx, "Export Messages...", NK_TEXT_LEFT))
            export_messages_csv(a);
        if (nk_menu_item_label(ctx, "Export Packet Data...", NK_TEXT_LEFT)) {
            a->show_pkt_export = true;
            const char *home = getenv("HOME");
            snprintf(a->export_dir, sizeof(a->export_dir), "%s", home ? home : "/tmp");
            export_scan_dir(a);
        }
        if (nk_menu_item_label(ctx, "Disconnect", NK_TEXT_LEFT))
            disconnect(a);
        if (nk_menu_item_label(ctx, "Quit", NK_TEXT_LEFT))
            a->running = false;
        nk_menu_end(ctx);
    }

    /* Settings */
    nk_layout_row_push(ctx, 70);
    if (nk_menu_begin_label(ctx, "Settings", NK_TEXT_LEFT, nk_vec2(200, 60))) {
        nk_layout_row_dynamic(ctx, 25, 1);
        if (nk_menu_item_label(ctx, "Radio Settings...", NK_TEXT_LEFT)) {
            a->show_prefs = true;
        }
        nk_menu_end(ctx);
    }

    /* View */
    nk_layout_row_push(ctx, 45);
    if (nk_menu_begin_label(ctx, "View", NK_TEXT_LEFT, nk_vec2(160, 90))) {
        nk_layout_row_dynamic(ctx, 25, 1);
        if (nk_menu_item_label(ctx, "Node Map...", NK_TEXT_LEFT)) {
            a->show_map = true;
            nk_window_show(ctx, "Node Map", NK_SHOWN);
            nk_window_set_focus(ctx, "Node Map");
        }
        if (nk_menu_item_label(ctx, a->bbs_enabled ? "BBS (ON)..." : "BBS...", NK_TEXT_LEFT)) {
            a->show_bbs = true;
            nk_window_show(ctx, "BBS - Rat Radio", NK_SHOWN);
            nk_window_set_focus(ctx, "BBS - Rat Radio");
        }
        if (nk_menu_item_label(ctx, "Device Info...", NK_TEXT_LEFT)) {
            a->show_device_info = true;
            if (!a->has_device_metadata)
                send_admin_get_metadata(a);
        }
        nk_menu_end(ctx);
    }

    /* Help */
    nk_layout_row_push(ctx, 45);
    if (nk_menu_begin_label(ctx, "Help", NK_TEXT_LEFT, nk_vec2(230, 180))) {
        nk_layout_row_dynamic(ctx, 18, 1);
        nk_label_colored(ctx, "-- Node Colors --", NK_TEXT_CENTERED, nk_rgb(180, 180, 180));
        nk_layout_row_dynamic(ctx, 16, 1);
        nk_label_colored(ctx, "  Green  = You", NK_TEXT_LEFT, nk_rgb(80, 255, 80));
        nk_layout_row_dynamic(ctx, 16, 1);
        nk_label_colored(ctx, "  Yellow = Direct (0 hops)", NK_TEXT_LEFT, nk_rgb(255, 255, 80));
        nk_layout_row_dynamic(ctx, 16, 1);
        nk_label_colored(ctx, "  Gray   = Multi-hop", NK_TEXT_LEFT, nk_rgb(210, 210, 210));
        nk_layout_row_dynamic(ctx, 8, 1);
        nk_spacing(ctx, 1);
        nk_layout_row_dynamic(ctx, 18, 1);
        nk_label(ctx, "MeshGUI v0.1", NK_TEXT_CENTERED);
        nk_menu_end(ctx);
    }

    nk_layout_row_end(ctx);
    nk_menubar_end(ctx);

    /* status bar: channel name prominent, then connection info */
    float ww = nk_window_get_content_region(ctx).w;

    /* find primary channel name */
    const char *pri_chan = "Primary";
    for (int i = 0; i < a->chan_count; i++) {
        if (a->channels[i].role == 1 && a->channels[i].name[0]) {
            pri_chan = a->channels[i].name;
            break;
        }
    }

    char top_status[320];
    snprintf(top_status, sizeof(top_status), "[%s]  %s", pri_chan, a->status);

    nk_layout_row_dynamic(ctx, 22, 1);
    nk_label_colored(ctx, top_status, NK_TEXT_LEFT, nk_rgb(80, 255, 80));

    /* layout: top row = messages + (node table + signal graph), bottom = node detail + footer */
    float footer_h = 16;
    float total_h = nk_window_get_content_region(ctx).h - 54 - footer_h;
    float detail_h = 160;
    float top_h = total_h - detail_h - 8;
    if (top_h < 100) top_h = 100;

    /* top: messages (left) | node table + signal graph (right) */
    float graph_h = 320;
    nk_layout_row_begin(ctx, NK_STATIC, top_h, 2);
    nk_layout_row_push(ctx, ww * 0.42f);
    if (nk_group_begin(ctx, "MsgCol", 0)) {
        gui_messages(ctx, a, top_h - 8);
        nk_group_end(ctx);
    }
    nk_layout_row_push(ctx, ww * 0.58f - 12);
    if (nk_group_begin(ctx, "NodeCol", 0)) {
        float right_h = top_h - 8;
        float node_table_h = right_h - graph_h - 4;
        if (node_table_h < 100) { node_table_h = 100; graph_h = right_h - node_table_h - 4; }
        gui_nodes(ctx, a, node_table_h);
        gui_packet_graph(ctx, a, graph_h);
        nk_group_end(ctx);
    }
    nk_layout_row_end(ctx);

    /* bottom: node detail (always visible) */
    gui_node_detail(ctx, a, detail_h);

    /* footer: fw version | packet stats | detail btn | refresh status | refresh button */
    nk_layout_row_begin(ctx, NK_STATIC, footer_h, 6);
    {
        /* firmware version */
        float fw_w = 160;
        nk_layout_row_push(ctx, fw_w);
        if (a->fw_version[0]) {
            char fwbuf[48];
            snprintf(fwbuf, sizeof(fwbuf), "FW: %s", a->fw_version);
            nk_label_colored(ctx, fwbuf, NK_TEXT_LEFT, nk_rgb(120, 180, 255));
        } else {
            nk_label_colored(ctx, "FW: --", NK_TEXT_LEFT, nk_rgb(100, 100, 100));
        }

        /* spacer */
        nk_layout_row_push(ctx, 16);
        nk_spacing(ctx, 1);

        /* packet stats */
        char stats[96];
        snprintf(stats, sizeof(stats), "RX:%d  TX:%d  Relayed:%d",
                 a->rx_count, a->tx_count, a->relay_count);
        nk_layout_row_push(ctx, 220);
        nk_label_colored(ctx, stats, NK_TEXT_LEFT, nk_rgb(140, 160, 180));

        /* relay log button */
        nk_layout_row_push(ctx, 60);
        if (nk_button_label(ctx, "Details"))
            a->show_relay_log = !a->show_relay_log;

        /* refresh status */
        nk_layout_row_push(ctx, ww - 220 - 60 - 70 - fw_w - 16 - 10);
        if (a->refreshing) {
            nk_label_colored(ctx, "Refreshing nodes...", NK_TEXT_RIGHT, nk_rgb(255, 220, 60));
        } else {
            char ago[64];
            uint32_t elapsed = (get_ticks() - a->refresh_time) / 1000;
            if (elapsed < 60)
                snprintf(ago, sizeof(ago), "Updated %us ago", elapsed);
            else
                snprintf(ago, sizeof(ago), "Updated %um ago", elapsed / 60);
            nk_label_colored(ctx, ago, NK_TEXT_RIGHT, nk_rgb(100, 100, 100));
        }

        nk_layout_row_push(ctx, 60);
        if (nk_button_label(ctx, "Refresh")) {
            a->config_id = (uint32_t)(get_ticks() * 1000u + (unsigned)rand());
            if (a->config_id == 0) a->config_id = 42;
            serial_want_config(a->serial_fd, a->config_id);
            a->refresh_time = get_ticks();
            a->refreshing = true;
        }
    }
    nk_layout_row_end(ctx);
}

/* ================================================================
 * Main
 * ================================================================ */

int main(int argc, char **argv) {
    srand((unsigned)time(NULL));

    /* CLI argument parsing */
    bool opt_headless = false;
    bool opt_bbs = false;
    const char *opt_device = NULL;
    const char *opt_json_dir = NULL;
    int opt_interval = 10;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--headless") == 0) {
            opt_headless = true;
        } else if (strcmp(argv[i], "--bbs") == 0) {
            opt_bbs = true;
        } else if (strcmp(argv[i], "--device") == 0 && i + 1 < argc) {
            opt_device = argv[++i];
        } else if (strcmp(argv[i], "--json-dir") == 0 && i + 1 < argc) {
            opt_json_dir = argv[++i];
        } else if (strcmp(argv[i], "--interval") == 0 && i + 1 < argc) {
            opt_interval = atoi(argv[++i]);
            if (opt_interval < 1) opt_interval = 1;
        } else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            printf("Usage: meshgui [OPTIONS]\n\n"
                   "Options:\n"
                   "  --headless        Run without GUI, export JSON data files\n"
                   "  --bbs             Enable BBS (responds to !bbs commands over mesh)\n"
                   "  --device PATH     Serial device (e.g. /dev/ttyACM0)\n"
                   "  --json-dir DIR    JSON output directory (default: ~/.meshgui/json/)\n"
                   "  --interval SECS   JSON write interval in seconds (default: 10)\n"
                   "  -h, --help        Show this help message\n");
            return 0;
        } else {
            fprintf(stderr, "Unknown option: %s (use --help)\n", argv[i]);
            return 1;
        }
    }

    if (opt_headless) {
        g_headless = true;

        App app;
        memset(&app, 0, sizeof(app));
        app.serial_fd = -1;
        app.headless = true;
        app.json_interval = opt_interval;
        app.state = ST_DEVICE_SELECT;
        app.running = true;
        app.sort_col = 5;
        app.sort_asc = false;
        app.msg_chan_filter = -1;
        app.save_history = true;
        app.sig_pool = (SignalHistory*)calloc(SIG_MAX_NODES, sizeof(SignalHistory));
        app.telem_pool = (TelemHistory*)calloc(TELEM_MAX_NODES, sizeof(TelemHistory));
        app.pkt_coarse = (PacketCoarse*)calloc(PKT_COARSE_MAX, sizeof(PacketCoarse));

        /* set JSON output directory — default is ./json/ next to the executable */
        if (opt_json_dir) {
            snprintf(app.json_dir, sizeof(app.json_dir), "%s", opt_json_dir);
        } else {
            char exe[256] = ".";
            ssize_t len = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
            if (len > 0) {
                exe[len] = '\0';
                char *slash = strrchr(exe, '/');
                if (slash) *slash = '\0';
            }
            snprintf(app.json_dir, sizeof(app.json_dir), "%s/json", exe);
        }

        /* BBS setup */
        app.bbs_enabled = opt_bbs;
        app.bbs_edit_idx = -1;
        app.bbs_reply_idx = -1;
        snprintf(app.bbs_file, sizeof(app.bbs_file), "%s/bbs_posts.txt", app.json_dir);
        snprintf(app.bbs_cmd_file, sizeof(app.bbs_cmd_file), "%s/bbs_cmds.txt", app.json_dir);
        mkdir(app.json_dir, 0755);
        bbs_cmd_load(&app);
        bbs_load(&app);
        if (opt_bbs)
            fprintf(stderr, "headless: BBS enabled (%d posts loaded)\n", app.bbs_count);

        int ret = headless_main(&app, opt_device);
        free(app.sig_pool);
        free(app.telem_pool);
        free(app.pkt_coarse);
        return ret;
    }

    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        fprintf(stderr, "SDL_Init: %s\n", SDL_GetError());
        return 1;
    }

    SDL_Window *win = SDL_CreateWindow("MeshGUI",
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        WIN_W, WIN_H,
        SDL_WINDOW_SHOWN | SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI);
    if (!win) {
        fprintf(stderr, "SDL_CreateWindow: %s\n", SDL_GetError());
        SDL_Quit(); return 1;
    }

    SDL_Renderer *rend = SDL_CreateRenderer(win, -1,
        SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    if (!rend) {
        fprintf(stderr, "SDL_CreateRenderer: %s\n", SDL_GetError());
        SDL_DestroyWindow(win); SDL_Quit(); return 1;
    }

    /* Nuklear init */
    struct nk_context *ctx = nk_sdl_init(win, rend);
    {
        struct nk_font_atlas *atlas;
        nk_sdl_font_stash_begin(&atlas);
        struct nk_font *font = nk_font_atlas_add_default(atlas, 15, NULL);
        nk_sdl_font_stash_end();
        nk_style_set_font(ctx, &font->handle);
    }

    /* App init */
    App app;
    memset(&app, 0, sizeof(app));
    app.serial_fd = -1;
    app.relay_payload_idx = -1;
    app.state = ST_DEVICE_SELECT;
    app.running = true;
    app.dm_target = 0xFFFFFFFF;
    app.sort_col = 5;       /* default sort: last heard */
    app.sort_asc = false;   /* newest first */
    app.sig_time_filter = 2; /* default: 1 hour */
    app.msg_chan_filter = -1; /* show all channels */
    app.map_zoom = 10;
    app.renderer = rend;
    curl_global_init(CURL_GLOBAL_DEFAULT);
    app.fetcher = tile_fetcher_start();
    /* allocate history pools */
    app.sig_pool = (SignalHistory*)calloc(SIG_MAX_NODES, sizeof(SignalHistory));
    app.telem_pool = (TelemHistory*)calloc(TELEM_MAX_NODES, sizeof(TelemHistory));
    app.pkt_coarse = (PacketCoarse*)calloc(PKT_COARSE_MAX, sizeof(PacketCoarse));
    app.telem_show_batt = true; /* default: show battery */
    app.telem_time_filter = 2;  /* default: 1 hour */
    /* load preferences */
    { const char *home = getenv("HOME");
      if (!home) home = "/tmp";
      char pp[256];
      snprintf(pp, sizeof(pp), "%s/.meshgui/prefs.dat", home);
      FILE *pf = fopen(pp, "rb");
      if (pf) {
          fread(&app.save_history, sizeof(bool), 1, pf);
          fread(&app.bbs_enabled, sizeof(bool), 1, pf);
          fclose(pf);
      }
    }
    /* --bbs flag forces enable (but saved pref is used otherwise) */
    if (opt_bbs) app.bbs_enabled = true;
    app.bbs_edit_idx = -1;
    app.bbs_reply_idx = -1;
    { char exe[256] = ".";
      ssize_t elen = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
      if (elen > 0) { exe[elen] = '\0'; char *sl = strrchr(exe, '/'); if (sl) *sl = '\0'; }
      snprintf(app.bbs_file, sizeof(app.bbs_file), "%s/bbs_posts.txt", exe);
      snprintf(app.bbs_cmd_file, sizeof(app.bbs_cmd_file), "%s/bbs_cmds.txt", exe);
    }
    bbs_cmd_load(&app);
    bbs_load(&app);

    scan_devices(&app);

    /* Main loop */
    while (app.running) {
        SDL_Event evt;
        nk_input_begin(ctx);
        while (SDL_PollEvent(&evt)) {
            if (evt.type == SDL_QUIT) app.running = false;
            /* arrow keys to navigate node list */
            {
                bool arrow_handled = false;
                if (evt.type == SDL_KEYDOWN && app.state == ST_CONNECTED &&
                    !app.show_prefs && !app.show_dm && !app.show_telem &&
                    !app.show_map) {
                    if (evt.key.keysym.sym == SDLK_DOWN || evt.key.keysym.sym == SDLK_UP) {
                        /* build sorted+filtered node list to find current index */
                        static MeshNode ksorted[MAX_NODES];
                        int kcnt = app.node_count;
                        if (kcnt > MAX_NODES) kcnt = MAX_NODES;
                        memcpy(ksorted, app.nodes, kcnt * sizeof(MeshNode));
                        g_sort_col = app.sort_col;
                        g_sort_dir = app.sort_asc ? 1 : -1;
                        qsort(ksorted, kcnt, sizeof(MeshNode), node_cmp);
                        /* apply same search filter */
                        if (app.search_len > 0) {
                            int j = 0;
                            for (int i = 0; i < kcnt; i++) {
                                if (isubstr(ksorted[i].long_name, app.search) ||
                                    isubstr(ksorted[i].short_name, app.search) ||
                                    isubstr(ksorted[i].id, app.search))
                                    ksorted[j++] = ksorted[i];
                            }
                            kcnt = j;
                        }
                        int cur = -1;
                        for (int i = 0; i < kcnt; i++) {
                            if (ksorted[i].num == app.sel_node) { cur = i; break; }
                        }
                        if (evt.key.keysym.sym == SDLK_DOWN) {
                            if (cur < 0) cur = 0;
                            else if (cur < kcnt - 1) cur++;
                        } else {
                            if (cur < 0) cur = 0;
                            else if (cur > 0) cur--;
                        }
                        if (cur >= 0 && cur < kcnt) {
                            app.sel_node = ksorted[cur].num;
                            app.scroll_to_sel = true;
                        }
                        arrow_handled = true;
                    }
                }
                /* don't pass arrow keys to Nuklear so text fields don't steal them */
                if (!arrow_handled)
                    nk_sdl_handle_event(&evt);
            }
        }
        nk_input_end(ctx);

        /* serial I/O */
        if (app.serial_fd >= 0) {
            serial_read(&app);
            serial_process(&app);
        }
        if (app.state == ST_CONNECTING || app.state == ST_CONNECTED)
            tick_connection(&app);

        /* sample packet rates for graph (every 1 sec) */
        if (app.state == ST_CONNECTED)
            pkt_graph_sample(&app);

        /* GUI */
        int ww, wh;
        SDL_GetWindowSize(win, &ww, &wh);

        if (nk_begin(ctx, "MeshGUI", nk_rect(0, 0, (float)ww, (float)wh),
                     NK_WINDOW_NO_SCROLLBAR)) {
            switch (app.state) {
            case ST_DEVICE_SELECT: gui_device_select(ctx, &app); break;
            case ST_SUDO_DIALOG:   gui_sudo(ctx, &app); break;
            case ST_CONNECTING:    gui_connecting(ctx, &app); break;
            case ST_CONNECTED:     gui_connected(ctx, &app); break;
            }
        }
        nk_end(ctx);

        /* Floating windows (drawn after main window) */
        if (app.show_prefs && app.state == ST_CONNECTED)
            gui_preferences(ctx, &app);
        if (app.show_dm && app.state == ST_CONNECTED)
            gui_dm_dialog(ctx, &app);
        if (app.show_telem && app.state == ST_CONNECTED)
            gui_telem_popup(ctx, &app);
        if (app.show_relay_log && app.state == ST_CONNECTED)
            gui_relay_log(ctx, &app);
        if (app.show_pkt_export && app.state == ST_CONNECTED)
            gui_pkt_export(ctx, &app);
        if (app.show_map && app.state == ST_CONNECTED) {
            map_process_results(&app);
            gui_map(ctx, &app);
        }
        if (app.show_map_node_pkts && app.state == ST_CONNECTED)
            gui_map_node_pkts(ctx, &app);
        if (app.show_device_info && app.state == ST_CONNECTED)
            gui_device_info(ctx, &app);
        if (app.show_bbs)
            gui_bbs(ctx, &app);
        if (app.show_bbs_table)
            gui_bbs_table(ctx, &app);

        /* render */
        SDL_SetRenderDrawColor(rend, 28, 28, 28, 255);
        SDL_RenderClear(rend);
        nk_sdl_render(NK_ANTI_ALIASING_ON);
        SDL_RenderPresent(rend);
    }

    /* cleanup */
    history_save(&app);
    sig_save(&app);
    tile_fetcher_stop(app.fetcher);
    map_free_tiles(&app);
    curl_global_cleanup();
    if (app.serial_fd >= 0) close(app.serial_fd);
    free(app.sig_pool);
    free(app.telem_pool);
    free(app.pkt_coarse);
    nk_sdl_shutdown();
    SDL_DestroyRenderer(rend);
    SDL_DestroyWindow(win);
    SDL_Quit();
    return 0;
}
