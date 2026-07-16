//=============================================================================
//  comm_wifi.cpp — Raw LwIP socket TCP server (绕过 WiFiServer 的 bug)
//
//  接口向前兼容, 内部用 socket/bind/listen/accept/recv/send
//  不做线程, 用 O_NONBLOCK + poll()
//=============================================================================
#include "comm_wifi.h"
#include <lwip/sockets.h>
#include <lwip/netdb.h>

// ── 状态 ───────────────────────────────────────────────────────────────
static int  cmd_listen = -1;
static int  aud_listen = -1;
static SubStarInfo subs[2];
static wifi_json_cb_t  on_json  = nullptr;
static wifi_audio_cb_t on_audio = nullptr;

static char  jbuf[512];
static size_t jpos = 0;

// ── JSON ──────────────────────────────────────────────────────────────
static bool json_eq(const char *s, const char *k, const char *v) {
  char p[128]; snprintf(p, sizeof(p), "\"%s\":\"%s\"", k, v);
  return strstr(s, p) != nullptr;
}
static int json_int(const char *s, const char *k, int d) {
  char p[64]; snprintf(p, sizeof(p), "\"%s\":", k);
  const char *x = strstr(s, p); if (!x) return d;
  x += strlen(p); while (*x == ' ') x++; return atoi(x);
}
static float json_float(const char *s, const char *k, float d) {
  char p[64]; snprintf(p, sizeof(p), "\"%s\":", k);
  const char *x = strstr(s, p); if (!x) return d;
  x += strlen(p); while (*x == ' ') x++; return atof(x);
}

// ── Socket helpers ─────────────────────────────────────────────────────
static int create_listen_socket(uint16_t port) {
  int fd = socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) { DEBUG_PRINTF("[SOCK] create err=%d\n", errno); return -1; }

  int opt = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

  struct sockaddr_in a;
  memset(&a, 0, sizeof(a));
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  a.sin_addr.s_addr = htonl(INADDR_ANY);

  if (bind(fd, (struct sockaddr*)&a, sizeof(a)) < 0) {
    DEBUG_PRINTF("[SOCK] bind:%d err=%d\n", port, errno);
    close(fd); return -1;
  }
  if (listen(fd, 2) < 0) {
    DEBUG_PRINTF("[SOCK] listen:%d err=%d\n", port, errno);
    close(fd); return -1;
  }
  fcntl(fd, F_SETFL, O_NONBLOCK);
  return fd;
}

static SubStarInfo* slot_for(bool is_audio) {
  for (int i = 0; i < 2; i++) {
    int fd = is_audio ? subs[i].aud_fd : subs[i].cmd_fd;
    if (fd < 0) return &subs[i];
  }
  return nullptr;
}

static void close_client(int &fd) {
  if (fd >= 0) { close(fd); fd = -1; }
}

static bool client_ok(int fd) {
  if (fd < 0) return false;
  // check if still connected via poll
  struct pollfd pfd = { .fd = fd, .events = 0, .revents = 0 };
  int r = poll(&pfd, 1, 0);
  return (r >= 0 && !(pfd.revents & (POLLHUP | POLLERR)));
}

// ── JSON handler ───────────────────────────────────────────────────────
static void handle_json(SubStarInfo *s, const char *j) {
  if (!s || !j || j[0] == 0) return;
  if (json_eq(j, "type", "hello")) {
    s->identified = true;
    s->id   = (uint8_t)json_int(j, "id", s->id);
    s->rssi = (int8_t)json_int(j, "rssi", s->rssi);
    const char *cp = strstr(j, "\"camera\":\"");
    if (cp) { cp += 10; size_t n = 0; while (cp[n] && cp[n]!='"' && n<15) { s->camera[n]=cp[n]; n++; } s->camera[n]=0; }
    DEBUG_PRINTF("[WiFi] Sub-%d HELLO %s RSSI=%d\n", s->id, s->camera, s->rssi);
  } else if (json_eq(j, "type", "hb")) {
    s->rssi    = (int8_t)json_int(j, "rssi", s->rssi);
    s->voltage = json_float(j, "voltage", s->voltage);
    s->last_hb_ms = millis();
  } else {
    if (on_json) on_json(s->id, j, strlen(j));
  }
}

// ── Public API ─────────────────────────────────────────────────────────

bool wifi_init() {
  memset(subs, 0, sizeof(subs));
  subs[0].id = 0x01; subs[0].cmd_fd = -1; subs[0].aud_fd = -1;
  subs[1].id = 0x02; subs[1].cmd_fd = -1; subs[1].aud_fd = -1;

  DEBUG_PRINTF("[WiFi] AP... ");
  if (!WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD, WIFI_AP_CHANNEL, 0, WIFI_AP_MAX_CLI)) {
    DEBUG_PRINTLN("FAIL"); return false;
  }
  DEBUG_PRINTF("OK IP=%s\n", WiFi.softAPIP().toString().c_str());

  delay(200);

  cmd_listen = create_listen_socket(WIFI_TCP_CMD_PORT);
  aud_listen = create_listen_socket(WIFI_TCP_AUD_PORT);
  if (cmd_listen < 0 || aud_listen < 0) {
    DEBUG_PRINTLN("[SOCK] FAIL"); return false;
  }
  DEBUG_PRINTF("[WiFi] TCP %d+%d OK\n", WIFI_TCP_CMD_PORT, WIFI_TCP_AUD_PORT);
  return true;
}

void wifi_update() {
  unsigned long now = millis();

  // ── Accept cmd ──────────────────────────────────────────────────────
  if (cmd_listen >= 0) {
    int fd = accept(cmd_listen, NULL, NULL);
    if (fd >= 0) {
      SubStarInfo *s = slot_for(false);
      if (s) {
        close_client(s->cmd_fd);
        s->cmd_fd = fd;
        fcntl(fd, F_SETFL, O_NONBLOCK);
        s->online = true;
        s->last_hb_ms = now;
        DEBUG_PRINTF("[WiFi] Sub-%d CMD connected fd=%d\n", s->id, fd);
      } else {
        close(fd);
      }
    }
  }

  // ── Accept aud ──────────────────────────────────────────────────────
  if (aud_listen >= 0) {
    int fd = accept(aud_listen, NULL, NULL);
    if (fd >= 0) {
      SubStarInfo *s = slot_for(true);
      if (s) {
        close_client(s->aud_fd);
        s->aud_fd = fd;
        fcntl(fd, F_SETFL, O_NONBLOCK);
        DEBUG_PRINTF("[WiFi] Sub-%d AUD connected fd=%d\n", s->id, fd);
      } else {
        close(fd);
      }
    }
  }

  // ── Read cmd clients ────────────────────────────────────────────────
  for (int i = 0; i < 2; i++) {
    if (subs[i].cmd_fd < 0) continue;
    char c;
    while (recv(subs[i].cmd_fd, &c, 1, 0) == 1) {
      if (c == '\n') {
        if (jpos > 0) { jbuf[jpos] = 0; handle_json(&subs[i], jbuf); jpos = 0; }
      } else if (jpos < sizeof(jbuf) - 1) {
        jbuf[jpos++] = c;
      }
    }
  }

  // ── Read aud clients ────────────────────────────────────────────────
  for (int i = 0; i < 2; i++) {
    if (subs[i].aud_fd < 0) continue;
    uint8_t buf[512];
    int n = recv(subs[i].aud_fd, buf, sizeof(buf), 0);
    while (n > 0) {
      subs[i].aud_bytes += n;
      if (on_audio) on_audio(subs[i].id, buf, (size_t)n);
      n = recv(subs[i].aud_fd, buf, sizeof(buf), 0);
    }
  }

  // ── Heartbeat timeout ───────────────────────────────────────────────
  for (int i = 0; i < 2; i++) {
    if (subs[i].online && subs[i].identified) {
      if ((now - subs[i].last_hb_ms) > HEARTBEAT_TIMEOUT_S * 1000UL) {
        DEBUG_PRINTF("[WiFi] Sub-%d timeout\n", subs[i].id);
        close_client(subs[i].cmd_fd);
        close_client(subs[i].aud_fd);
        subs[i].online = false;
        subs[i].identified = false;
      }
    }
  }
}

bool wifi_send_json(uint8_t sub_id, const char *json) {
  for (int i = 0; i < 2; i++) {
    if (subs[i].id == sub_id && subs[i].cmd_fd >= 0) {
      size_t len = strlen(json);
      if (send(subs[i].cmd_fd, json, len, 0) != (ssize_t)len) return false;
      // send \n
      char nl = '\n';
      send(subs[i].cmd_fd, &nl, 1, 0);
      subs[i].cmd_bytes += len + 1;
      return true;
    }
  }
  return false;
}

void wifi_broadcast_json(const char *json) {
  for (int i = 0; i < 2; i++) {
    if (subs[i].cmd_fd >= 0) {
      size_t len = strlen(json);
      send(subs[i].cmd_fd, json, len, 0);
      char nl = '\n'; send(subs[i].cmd_fd, &nl, 1, 0);
      subs[i].cmd_bytes += len + 1;
    }
  }
}

SubStarInfo* wifi_get_substar(uint8_t sub_id) {
  for (int i = 0; i < 2; i++) if (subs[i].id == sub_id) return &subs[i];
  return nullptr;
}

int wifi_client_count() {
  int n = 0; for (int i = 0; i < 2; i++) if (subs[i].online) n++; return n;
}

void wifi_on_json(wifi_json_cb_t cb)  { on_json  = cb; }
void wifi_on_audio(wifi_audio_cb_t cb) { on_audio = cb; }
