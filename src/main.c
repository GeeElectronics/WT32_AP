#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_event.h"
#include "esp_eth.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_netif_br_glue.h"
#include "esp_ota_ops.h"
#include "esp_wifi.h"
#include "esp_wifi_ap_get_sta_list.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mbedtls/base64.h"
#include "nvs_flash.h"

// WT32-ETH01 LAN8720 pinout
#define ETH_MDC_GPIO 23
#define ETH_MDIO_GPIO 18
#define ETH_POWER_GPIO 16
#define ETH_PHY_ADDR 1
#define ETH_CLK_MODE ETH_CLOCK_GPIO0_IN // external 50 MHz on GPIO0

#define WIFI_NS "wifi_cfg"
#define LOGIN_NS "login_cfg"
#define DEFAULT_ADMIN_USER "admin"
#define DEFAULT_ADMIN_PASS "4711"
#define DEFAULT_WIFI_SSID "WT32-Bridge"
#define DEFAULT_WIFI_PASS "bridge123"
#define DEFAULT_WIFI_CHANNEL 1
#define DEFAULT_WIFI_MAX_STA 8
#define LOG_MAX_LINES 128
#define LOG_LINE_LEN 256

static const char *TAG = "bridge";
static wifi_config_t s_ap_cfg;
typedef struct {
    char user[32];
    char pass[64];
} auth_cfg_t;
static auth_cfg_t s_auth_cfg;
static char s_logs[LOG_MAX_LINES][LOG_LINE_LEN];
static int s_log_head = 0;
static int s_log_count = 0;
static portMUX_TYPE s_log_mux = portMUX_INITIALIZER_UNLOCKED;
static int (*s_orig_vprintf)(const char *, va_list) = NULL;

static void log_line(const char *fmt, ...);
static void schedule_restart(const char *reason);

typedef struct {
    char ssid[32];
    char pass[64];
    uint8_t channel;
    uint8_t max_sta;
} wifi_cfg_t;

static void load_wifi_cfg(wifi_cfg_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    strncpy(cfg->ssid, DEFAULT_WIFI_SSID, sizeof(cfg->ssid) - 1);
    strncpy(cfg->pass, DEFAULT_WIFI_PASS, sizeof(cfg->pass) - 1);
    cfg->channel = DEFAULT_WIFI_CHANNEL;
    cfg->max_sta = DEFAULT_WIFI_MAX_STA;

    nvs_handle_t nvh;
    if (nvs_open(WIFI_NS, NVS_READONLY, &nvh) == ESP_OK) {
        size_t len = sizeof(cfg->ssid);
        nvs_get_str(nvh, "ssid", cfg->ssid, &len);
        len = sizeof(cfg->pass);
        nvs_get_str(nvh, "pass", cfg->pass, &len);
        uint8_t ch = 0, maxs = 0;
        if (nvs_get_u8(nvh, "chan", &ch) == ESP_OK && ch >= 1 && ch <= 13) {
            cfg->channel = ch;
        }
        if (nvs_get_u8(nvh, "maxs", &maxs) == ESP_OK && maxs > 0 && maxs <= 10) {
            cfg->max_sta = maxs;
        }
        nvs_close(nvh);
    }
}

static void save_wifi_cfg(const wifi_cfg_t *cfg)
{
    nvs_handle_t nvh;
    if (nvs_open(WIFI_NS, NVS_READWRITE, &nvh) == ESP_OK) {
        nvs_set_str(nvh, "ssid", cfg->ssid);
        nvs_set_str(nvh, "pass", cfg->pass);
        nvs_set_u8(nvh, "chan", cfg->channel);
        nvs_set_u8(nvh, "maxs", cfg->max_sta);
        nvs_commit(nvh);
        nvs_close(nvh);
    }
}

static void load_auth_cfg(auth_cfg_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    strncpy(cfg->user, DEFAULT_ADMIN_USER, sizeof(cfg->user) - 1);
    strncpy(cfg->pass, DEFAULT_ADMIN_PASS, sizeof(cfg->pass) - 1);

    nvs_handle_t nvh;
    if (nvs_open(LOGIN_NS, NVS_READONLY, &nvh) == ESP_OK) {
        size_t len = sizeof(cfg->user);
        nvs_get_str(nvh, "user", cfg->user, &len);
        len = sizeof(cfg->pass);
        nvs_get_str(nvh, "pass", cfg->pass, &len);
        nvs_close(nvh);
    }
}

static void save_auth_cfg(const auth_cfg_t *cfg)
{
    nvs_handle_t nvh;
    if (nvs_open(LOGIN_NS, NVS_READWRITE, &nvh) == ESP_OK) {
        nvs_set_str(nvh, "user", cfg->user);
        nvs_set_str(nvh, "pass", cfg->pass);
        nvs_commit(nvh);
        nvs_close(nvh);
    }
}

static void init_nvs(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    } else {
        ESP_ERROR_CHECK(ret);
    }
}

static void eth_power_on(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << ETH_POWER_GPIO,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io_conf);
    gpio_set_level(ETH_POWER_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
}

static esp_eth_handle_t init_ethernet(esp_netif_t **out_netif)
{
    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    eth_esp32_emac_config_t esp32_emac_config = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    esp32_emac_config.smi_gpio.mdc_num = ETH_MDC_GPIO;
    esp32_emac_config.smi_gpio.mdio_num = ETH_MDIO_GPIO;
    esp32_emac_config.clock_config.rmii.clock_mode = EMAC_CLK_EXT_IN;
    esp32_emac_config.clock_config.rmii.clock_gpio = (emac_rmii_clock_gpio_t)0;

    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
    phy_config.phy_addr = ETH_PHY_ADDR;
    phy_config.reset_gpio_num = -1;

    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&esp32_emac_config, &mac_config);
    esp_eth_phy_t *phy = esp_eth_phy_new_lan87xx(&phy_config);
    esp_eth_config_t eth_config = ETH_DEFAULT_CONFIG(mac, phy);

    esp_eth_handle_t eth_handle = NULL;
    ESP_ERROR_CHECK(esp_eth_driver_install(&eth_config, &eth_handle));

    esp_netif_inherent_config_t base_cfg = ESP_NETIF_INHERENT_DEFAULT_ETH();
    base_cfg.flags = 0;     // ports in the bridge must not auto bring-up
    base_cfg.ip_info = NULL;
    base_cfg.get_ip_event = 0;
    base_cfg.lost_ip_event = 0;
    base_cfg.route_prio = 10;

    esp_netif_config_t netif_cfg = {
        .base = &base_cfg,
        .stack = ESP_NETIF_NETSTACK_DEFAULT_ETH,
    };
    esp_netif_t *eth_netif = esp_netif_new(&netif_cfg);
    ESP_ERROR_CHECK(esp_netif_attach(eth_netif, esp_eth_new_netif_glue(eth_handle)));

    *out_netif = eth_netif;
    return eth_handle;
}

static esp_netif_t *init_wifi_ap(void)
{
    wifi_cfg_t cfg;
    load_wifi_cfg(&cfg);
    load_auth_cfg(&s_auth_cfg);
    load_auth_cfg(&s_auth_cfg);

    wifi_init_config_t wifi_init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wifi_init_cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));

    memset(&s_ap_cfg, 0, sizeof(s_ap_cfg));
    strncpy((char *)s_ap_cfg.ap.ssid, cfg.ssid, sizeof(s_ap_cfg.ap.ssid) - 1);
    strncpy((char *)s_ap_cfg.ap.password, cfg.pass, sizeof(s_ap_cfg.ap.password) - 1);
    s_ap_cfg.ap.ssid_len = strlen((char *)s_ap_cfg.ap.ssid);
    s_ap_cfg.ap.channel = cfg.channel;
    s_ap_cfg.ap.max_connection = cfg.max_sta;
    s_ap_cfg.ap.authmode = strlen(cfg.pass) ? WIFI_AUTH_WPA_WPA2_PSK : WIFI_AUTH_OPEN;

    esp_netif_inherent_config_t ap_base = ESP_NETIF_INHERENT_DEFAULT_WIFI_AP();
    ap_base.flags = ESP_NETIF_FLAG_AUTOUP; // allow AP to start up
    ap_base.ip_info = NULL;               // no IP on the physical AP netif

    esp_netif_t *ap_netif = esp_netif_create_wifi(WIFI_IF_AP, &ap_base);
    ESP_ERROR_CHECK(esp_wifi_set_default_wifi_ap_handlers());
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &s_ap_cfg));

    return ap_netif;
}

static void eth_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    uint8_t mac_addr[6] = {0};
    esp_eth_handle_t eth_handle = *(esp_eth_handle_t *)event_data;

    switch (event_id) {
    case ETHERNET_EVENT_CONNECTED:
        esp_eth_ioctl(eth_handle, ETH_CMD_G_MAC_ADDR, mac_addr);
        ESP_LOGI(TAG, "Ethernet Link Up, MAC %02x:%02x:%02x:%02x:%02x:%02x",
                 mac_addr[0], mac_addr[1], mac_addr[2], mac_addr[3], mac_addr[4], mac_addr[5]);
        break;
    case ETHERNET_EVENT_DISCONNECTED:
        ESP_LOGI(TAG, "Ethernet Link Down");
        break;
    case ETHERNET_EVENT_START:
        ESP_LOGI(TAG, "Ethernet Started");
        break;
    case ETHERNET_EVENT_STOP:
        ESP_LOGI(TAG, "Ethernet Stopped");
        break;
    default:
        break;
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    if (event_base != WIFI_EVENT) return;
    if (event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t *e = (wifi_event_ap_staconnected_t *)event_data;
        log_line("STA connected: %02x:%02x:%02x:%02x:%02x:%02x aid=%d",
                 e->mac[0], e->mac[1], e->mac[2], e->mac[3], e->mac[4], e->mac[5], e->aid);
    } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *e = (wifi_event_ap_stadisconnected_t *)event_data;
        log_line("STA disconnected: %02x:%02x:%02x:%02x:%02x:%02x aid=%d",
                 e->mac[0], e->mac[1], e->mac[2], e->mac[3], e->mac[4], e->mac[5], e->aid);
    }
}

static esp_err_t send_html(httpd_req_t *req, const char *content)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, content, HTTPD_RESP_USE_STRLEN);
}

static int log_capture_vprintf(const char *fmt, va_list args)
{
    char buf[LOG_LINE_LEN];
    int len = vsnprintf(buf, sizeof(buf), fmt, args);
    uint32_t ts = esp_log_timestamp();

    taskENTER_CRITICAL(&s_log_mux);
    int avail = LOG_LINE_LEN - 12;
    if (avail < 0) avail = 0;
    snprintf(s_logs[s_log_head], LOG_LINE_LEN, "[%08u] %.*s", (unsigned)ts, avail, buf);
    s_log_head = (s_log_head + 1) % LOG_MAX_LINES;
    if (s_log_count < LOG_MAX_LINES) {
        s_log_count++;
    }
    taskEXIT_CRITICAL(&s_log_mux);

    if (s_orig_vprintf) {
        va_list cpy;
        va_copy(cpy, args);
        int r = s_orig_vprintf(fmt, cpy);
        va_end(cpy);
        return r;
    }
    return len;
}

static void log_line(const char *fmt, ...)
{
    char buf[LOG_LINE_LEN];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    ESP_LOGI(TAG, "%s", buf);
}

static void restart_task(void *arg)
{
    const char *reason = (const char *)arg;
    vTaskDelay(pdMS_TO_TICKS(500));
    if (reason) {
        log_line("Rebooting (%s)", reason);
    } else {
        log_line("Rebooting");
    }
    esp_restart();
}

static void schedule_restart(const char *reason)
{
    xTaskCreate(restart_task, "reboot", 2048, (void *)reason, 5, NULL);
}

static bool check_auth(httpd_req_t *req)
{
    char auth[128];
    if (httpd_req_get_hdr_value_str(req, "Authorization", auth, sizeof(auth)) == ESP_OK) {
        const char prefix[] = "Basic ";
        if (strncmp(auth, prefix, strlen(prefix)) == 0) {
            unsigned char decoded[96] = {0};
            size_t olen = 0;
            if (mbedtls_base64_decode(decoded, sizeof(decoded) - 1, &olen,
                                      (const unsigned char *)auth + strlen(prefix),
                                      strlen(auth) - strlen(prefix)) == 0) {
                decoded[olen] = 0;
                char expect[96];
                snprintf(expect, sizeof(expect), "%s:%s", s_auth_cfg.user, s_auth_cfg.pass);
                if (strcmp((char *)decoded, expect) == 0) {
                    return true;
                }
            }
        }
        log_line("Auth failed (wrong credentials)");
    }
    // missing header: don't spam logs, just challenge
    httpd_resp_set_status(req, "401 Unauthorized");
    httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"WT32 Bridge\"");
    httpd_resp_send(req, "Auth required", HTTPD_RESP_USE_STRLEN);
    return false;
}

static void html_escape(const char *in, char *out, size_t out_len)
{
    size_t j = 0;
    for (size_t i = 0; in[i] && j + 1 < out_len; i++) {
        char c = in[i];
        const char *rep = NULL;
        switch (c) {
        case '&': rep = "&amp;"; break;
        case '<': rep = "&lt;"; break;
        case '>': rep = "&gt;"; break;
        case '"': rep = "&quot;"; break;
        case '\'': rep = "&#39;"; break;
        default: break;
        }
        if (rep) {
            size_t rlen = strlen(rep);
            if (j + rlen < out_len) {
                memcpy(out + j, rep, rlen);
                j += rlen;
            } else {
                break;
            }
        } else {
            out[j++] = c;
        }
    }
    out[j] = 0;
}

static void rebuild_ap_config(const wifi_cfg_t *cfg)
{
    memset(&s_ap_cfg, 0, sizeof(s_ap_cfg));
    strncpy((char *)s_ap_cfg.ap.ssid, cfg->ssid, sizeof(s_ap_cfg.ap.ssid) - 1);
    strncpy((char *)s_ap_cfg.ap.password, cfg->pass, sizeof(s_ap_cfg.ap.password) - 1);
    s_ap_cfg.ap.ssid_len = strlen((char *)s_ap_cfg.ap.ssid);
    s_ap_cfg.ap.channel = cfg->channel;
    s_ap_cfg.ap.max_connection = cfg->max_sta;
    s_ap_cfg.ap.authmode = strlen(cfg->pass) ? WIFI_AUTH_WPA_WPA2_PSK : WIFI_AUTH_OPEN;
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &s_ap_cfg));
    ESP_ERROR_CHECK(esp_wifi_stop());
    ESP_ERROR_CHECK(esp_wifi_start());
}

static esp_err_t handle_root(httpd_req_t *req)
{
    if (!check_auth(req)) {
        return ESP_OK;
    }
    wifi_cfg_t cfg;
    load_wifi_cfg(&cfg);

    wifi_sta_list_t wifi_list = {0};
    esp_wifi_ap_get_sta_list(&wifi_list);

    char ssid_esc[160];
    char pass_esc[256];
    html_escape(cfg.ssid, ssid_esc, sizeof(ssid_esc));
    html_escape(cfg.pass, pass_esc, sizeof(pass_esc));

    bool ota_available = false;
    const esp_partition_t *ota_part = esp_ota_get_next_update_partition(NULL);
    if (!ota_part) {
        // Fallback: check if any OTA partition exists
        ota_part = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_MIN, NULL);
    }
    if (ota_part) {
        ota_available = true;
    }

    const size_t html_size = 8192;
    char *html = calloc(1, html_size);
    if (!html) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");
    }

    int len = snprintf(html, html_size,
        "<!DOCTYPE html><html><head><title>IOT Bridge</title>"
        "<meta charset='UTF-8'><meta name='viewport' content='width=device-width, initial-scale=1'>"
        "<style>"
        ":root{--bg:#0f172a;--card:#0b1220;--accent:#14b8a6;--text:#e5e7eb;--muted:#9ca3af;--border:#1f2937;--danger:#ef4444;}"
        "body{margin:0;font-family:'Inter','Segoe UI',sans-serif;background:linear-gradient(135deg,#0b1220 0%%,#060b16 100%%);color:var(--text);}"
        ".shell{max-width:960px;margin:16px auto;padding:12px;position:relative;}"
        ".card{background:var(--card);border:1px solid var(--border);border-radius:16px;padding:24px;box-shadow:0 10px 40px rgba(0,0,0,0.4);}"
        ".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:16px;}"
        "h1{margin:0 0 8px;font-weight:800;}"
        ".subtitle{color:var(--muted);margin-bottom:16px;}"
        "form{display:grid;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));grid-gap:12px;}"
        "label{display:flex;flex-direction:column;font-size:13px;color:var(--muted);gap:6px;}"
        "input{padding:10px 12px;border-radius:10px;border:1px solid var(--border);background:#0b1220;color:var(--text);outline:none;}input:focus{border-color:var(--accent);box-shadow:0 0 0 2px rgba(20,184,166,0.2);}"
        ".actions{grid-column:1/-1;display:flex;gap:12px;align-items:center;flex-wrap:wrap;}"
        "button{background:var(--accent);color:#04141c;border:none;border-radius:10px;padding:12px 18px;font-weight:700;cursor:pointer;box-shadow:0 6px 20px rgba(20,184,166,0.35);}button:hover{filter:brightness(1.05);}button.danger{background:var(--danger);color:white;box-shadow:0 6px 20px rgba(239,68,68,0.5);}"
        "table{width:100%%;border-collapse:collapse;margin-top:12px;font-size:14px;}"
        "th,td{padding:10px;border-bottom:1px solid var(--border);text-align:left;word-break:break-word;}"
        "th{color:var(--muted);text-transform:uppercase;font-size:12px;letter-spacing:0.05em;}"
        ".chip{display:inline-flex;align-items:center;gap:6px;padding:6px 10px;border-radius:999px;background:#0f172a;border:1px solid var(--border);font-size:12px;color:var(--muted);}"
        ".progress{position:relative;width:100%%;height:10px;background:#1f2937;border-radius:8px;overflow:hidden;}"
        ".progress span{position:absolute;left:0;top:0;bottom:0;background:linear-gradient(90deg,#14b8a6,#22d3ee);width:0%%;}"
        "@media(max-width:640px){.card{padding:18px;}button{width:100%%;justify-content:center;}.actions{flex-direction:column;align-items:stretch;}}"
        "</style>"
        "</head><body><div class='shell'><div class='card'><h1>WT32 Bridge</h1><div class='subtitle'>Ethernet &rarr; Wi‑Fi AP (Bridge)</div>"
        "<div class='grid'>"
        "<div><h3>Wi‑Fi AP</h3><form method='POST' action='/wifi'>"
        "<label>SSID<input name='ssid' value='%s' maxlength='31' required></label>"
        "<label>Passwort<input name='pass' value='%s' maxlength='63' type='password'></label>"
        "<label>Kanal<input name='channel' value='%u' type='number' min='1' max='13' required></label>"
        "<label>Max Clients<input name='max' value='%u' type='number' min='1' max='10' required></label>"
        "<div class='actions'><button type='submit'>Speichern &amp; neu starten</button></div>"
        "</form></div>"
        "<div><h3>Login ändern</h3><form method='POST' action='/auth'>"
        "<label>Neuer Benutzer<input name='user' value='' maxlength='31' autocomplete='off'></label>"
        "<label>Neues Passwort<input name='pass1' value='' maxlength='63' type='password' autocomplete='new-password'></label>"
        "<label>Passwort bestätigen<input name='pass2' value='' maxlength='63' type='password' autocomplete='new-password'></label>"
        "<div class='actions'><button type='submit' class='danger'>Zugangsdaten speichern</button>"
        "<span class='chip'>Ohne Eingabe bleiben die alten Daten aktiv</span></div>"
        "</form></div>"
        "<div><h3>OTA Update</h3>"
        "<form onsubmit='return false;'>"
        "<label>Firmware Datei<input type='file' id='fwfile' accept='.bin'></label>"
        "<div class='actions'><button type='button' onclick='doOta()' %s>Upload &amp; Flash</button>"
        "<span class='chip' id='otastatus'>%s</span></div>"
        "<div class='progress'><span id='otabar'></span></div>"
        "</form>"
        "</div>"
        "</div>"
        "<h3>Verbunden (%d)</h3><table><tr><th>MAC</th><th>RSSI</th></tr>",
        cfg.ssid, cfg.pass, cfg.channel, cfg.max_sta,
        ota_available ? "" : "disabled",
        ota_available ? "Bereit" : "OTA nicht konfiguriert",
        wifi_list.num);

    for (int i = 0; i < wifi_list.num && len < (int)html_size - 120; i++) {
        wifi_sta_info_t *si = &wifi_list.sta[i];
        len += snprintf(html + len, html_size - len,
                        "<tr><td>%02x:%02x:%02x:%02x:%02x:%02x</td><td>%d</td></tr>",
                        si->mac[0], si->mac[1], si->mac[2], si->mac[3], si->mac[4], si->mac[5],
                        si->rssi);
    }
    len += snprintf(html + len, html_size - len,
        "</table>"
        "<h3>Log</h3><div class='card' style='padding:12px;'><pre id='logbox' style='white-space:pre-wrap;max-height:240px;overflow:auto;background:#050a12;border-radius:12px;padding:12px;border:1px solid var(--border);'></pre>"
        "<div class='actions'><button type='button' onclick='loadLog()'>Neu laden</button><span class='chip'>Letzte %d Einträge</span></div></div>"
        "</div></div>"
        "<script>"
        "async function doOta(){const f=document.getElementById('fwfile').files[0];const status=document.getElementById('otastatus');const bar=document.getElementById('otabar');"
        "if(!%s){status.textContent='OTA nicht konfiguriert';return;}"
        "if(!f){status.textContent='Keine Datei';return;}status.textContent='Upload...';bar.style.width='0%%';"
        "const xhr=new XMLHttpRequest();xhr.open('POST','/ota',true);xhr.setRequestHeader('Content-Type','application/octet-stream');xhr.withCredentials=true;"
        "xhr.upload.onprogress=(e)=>{if(e.lengthComputable){const p=Math.round((e.loaded/e.total)*100);bar.style.width=p+'%%';status.textContent='Upload '+p+'%%';}};"
        "xhr.onerror=()=>{status.textContent='Fehler beim Upload';bar.style.width='0%%';};"
        "xhr.onreadystatechange=()=>{if(xhr.readyState===4){status.textContent=xhr.responseText||('Status '+xhr.status);if(xhr.status===200){bar.style.width='100%%';setTimeout(()=>{status.textContent='Reboot...';},400);}else{bar.style.width='0%%';}}};"
        "xhr.send(f);}"
        "async function loadLog(){const box=document.getElementById('logbox');const atBottom=(box.scrollHeight-box.scrollTop-box.clientHeight)<5;"
        "try{const res=await fetch('/logs',{credentials:'include'});box.textContent=await res.text();if(atBottom){box.scrollTop=box.scrollHeight;}}catch(e){box.textContent='Fehler beim Laden: '+e;}}"
        "loadLog();setInterval(loadLog,3000);"
        "</script></body></html>",
        s_log_count,
        ota_available ? "true" : "false");
    esp_err_t r = send_html(req, html);
    free(html);
    log_line("Served UI len=%d", len);
    return r;
}

static esp_err_t handle_wifi_post(httpd_req_t *req)
{
    if (!check_auth(req)) {
        return ESP_OK;
    }
    char buf[256];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No data");
    }
    buf[ret] = 0;

    wifi_cfg_t cfg;
    load_wifi_cfg(&cfg);

    char *p = buf;
    while (p && *p) {
        char *amp = strchr(p, '&');
        if (amp) *amp = 0;
        char *eq = strchr(p, '=');
        if (eq) {
            *eq = 0;
            char *key = p;
            char *val = eq + 1;
            for (char *c = val; *c; ++c) {
                if (*c == '+') *c = ' ';
            }
            if (strcmp(key, "ssid") == 0) {
                strncpy(cfg.ssid, val, sizeof(cfg.ssid) - 1);
            } else if (strcmp(key, "pass") == 0) {
                strncpy(cfg.pass, val, sizeof(cfg.pass) - 1);
            } else if (strcmp(key, "channel") == 0) {
                int ch = atoi(val);
                if (ch >= 1 && ch <= 13) cfg.channel = ch;
            } else if (strcmp(key, "max") == 0) {
                int m = atoi(val);
                if (m >= 1 && m <= 10) cfg.max_sta = m;
            }
        }
        p = amp ? amp + 1 : NULL;
    }
    save_wifi_cfg(&cfg);
    rebuild_ap_config(&cfg);
    log_line("Wi-Fi config updated: ssid=%s channel=%u max=%u", cfg.ssid, cfg.channel, cfg.max_sta);
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_sendstr(req, "Wi-Fi gespeichert, Neustart...");
    schedule_restart("wifi_update");
    return ESP_OK;
}

static esp_err_t handle_auth_post(httpd_req_t *req)
{
    if (!check_auth(req)) {
        return ESP_OK;
    }

    char buf[256];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No data");
    }
    buf[ret] = 0;

    char user[32] = {0};
    char pass1[64] = {0};
    char pass2[64] = {0};

    char *p = buf;
    while (p && *p) {
        char *amp = strchr(p, '&');
        if (amp) *amp = 0;
        char *eq = strchr(p, '=');
        if (eq) {
            *eq = 0;
            char *key = p;
            char *val = eq + 1;
            for (char *c = val; *c; ++c) {
                if (*c == '+') *c = ' ';
            }
            if (strcmp(key, "user") == 0) {
                strncpy(user, val, sizeof(user) - 1);
            } else if (strcmp(key, "pass1") == 0) {
                strncpy(pass1, val, sizeof(pass1) - 1);
            } else if (strcmp(key, "pass2") == 0) {
                strncpy(pass2, val, sizeof(pass2) - 1);
            }
        }
        p = amp ? amp + 1 : NULL;
    }

    if (strlen(pass1) > 0 || strlen(pass2) > 0) {
        if (strcmp(pass1, pass2) != 0) {
            log_line("Login update failed: password mismatch");
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Passwords do not match");
        }
    }

    if (strlen(user) > 0) {
        strncpy(s_auth_cfg.user, user, sizeof(s_auth_cfg.user) - 1);
    }
    if (strlen(pass1) > 0) {
        strncpy(s_auth_cfg.pass, pass1, sizeof(s_auth_cfg.pass) - 1);
    }
    save_auth_cfg(&s_auth_cfg);
    log_line("Login credentials updated");

    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", "/");
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
}

static esp_err_t handle_logs_get(httpd_req_t *req)
{
    if (!check_auth(req)) {
        return ESP_OK;
    }
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    char linebuf[LOG_LINE_LEN + 16];

    int count, idx;
    taskENTER_CRITICAL(&s_log_mux);
    count = s_log_count;
    idx = (s_log_head - s_log_count + LOG_MAX_LINES) % LOG_MAX_LINES;
    taskEXIT_CRITICAL(&s_log_mux);

    for (int i = 0; i < count; i++) {
        taskENTER_CRITICAL(&s_log_mux);
        const char *line = s_logs[(idx + i) % LOG_MAX_LINES];
        snprintf(linebuf, sizeof(linebuf), "%s", line);
        taskEXIT_CRITICAL(&s_log_mux);
        httpd_resp_send_chunk(req, linebuf, strlen(linebuf));
    }
    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

static esp_err_t handle_ota_post(httpd_req_t *req)
{
    if (!check_auth(req)) {
        return ESP_OK;
    }
    log_line("OTA request len=%d", req->content_len);

    const esp_partition_t *update_partition = esp_ota_get_next_update_partition(NULL);
    if (!update_partition) {
        log_line("OTA error: no update partition");
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No OTA partition");
    }

    esp_ota_handle_t ota_handle;
    esp_err_t err = esp_ota_begin(update_partition, OTA_SIZE_UNKNOWN, &ota_handle);
    if (err != ESP_OK) {
        log_line("OTA error: begin failed (%s)", esp_err_to_name(err));
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota begin failed");
    }
    log_line("OTA upload start len=%d to %s", req->content_len, update_partition->label);

    char buf[1024];
    int remaining = req->content_len;
    while (remaining > 0) {
        int to_read = remaining > (int)sizeof(buf) ? (int)sizeof(buf) : remaining;
        int recv_len = httpd_req_recv(req, buf, to_read);
        if (recv_len <= 0) {
            esp_ota_end(ota_handle);
            log_line("OTA error: recv failed");
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "recv error");
        }
        err = esp_ota_write(ota_handle, buf, recv_len);
        if (err != ESP_OK) {
            esp_ota_end(ota_handle);
            log_line("OTA error: write failed (%s)", esp_err_to_name(err));
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "write error");
        }
        remaining -= recv_len;
        if ((req->content_len - remaining) % (64 * 1024) == 0) {
            log_line("OTA progress: %d/%d", req->content_len - remaining, req->content_len);
        }
    }

    if ((err = esp_ota_end(ota_handle)) != ESP_OK) {
        log_line("OTA error: end failed (%s)", esp_err_to_name(err));
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota end failed");
    }
    if ((err = esp_ota_set_boot_partition(update_partition)) != ESP_OK) {
        log_line("OTA error: set boot failed (%s)", esp_err_to_name(err));
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "boot set failed");
    }

    log_line("OTA success, rebooting");
    httpd_resp_sendstr(req, "OTA OK, rebooting...");
    vTaskDelay(pdMS_TO_TICKS(300));
    esp_restart();
    return ESP_OK;
}

static httpd_handle_t start_http(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = 80;
    cfg.uri_match_fn = httpd_uri_match_wildcard;
    cfg.stack_size = 6144;
    cfg.recv_wait_timeout = 60;
    cfg.send_wait_timeout = 60;

    httpd_handle_t server = NULL;
    if (httpd_start(&server, &cfg) == ESP_OK) {
        httpd_uri_t root = {
            .uri = "/",
            .method = HTTP_GET,
            .handler = handle_root,
        };
        httpd_uri_t wifi_post = {
            .uri = "/wifi",
            .method = HTTP_POST,
            .handler = handle_wifi_post,
        };
        httpd_uri_t auth_post = {
            .uri = "/auth",
            .method = HTTP_POST,
            .handler = handle_auth_post,
        };
        httpd_uri_t ota_post = {
            .uri = "/ota",
            .method = HTTP_POST,
            .handler = handle_ota_post,
        };
        httpd_uri_t logs_get = {
            .uri = "/logs",
            .method = HTTP_GET,
            .handler = handle_logs_get,
        };
        httpd_register_uri_handler(server, &root);
        httpd_register_uri_handler(server, &wifi_post);
        httpd_register_uri_handler(server, &auth_post);
        httpd_register_uri_handler(server, &ota_post);
        httpd_register_uri_handler(server, &logs_get);
    }
    return server;
}

void app_main(void)
{
    init_nvs();
    eth_power_on();
    s_orig_vprintf = esp_log_set_vprintf(log_capture_vprintf);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_t *eth_netif = NULL;
    esp_eth_handle_t eth_handle = init_ethernet(&eth_netif);

    // Common MAC address for bridge and physical ports
    uint8_t common_mac[6];
    ESP_ERROR_CHECK(esp_read_mac(common_mac, ESP_MAC_ETH));
    ESP_ERROR_CHECK(esp_eth_ioctl(eth_handle, ETH_CMD_S_MAC_ADDR, common_mac));

    esp_netif_t *ap_netif = init_wifi_ap();

    bridgeif_config_t br_cfg = {
        .max_fdb_dyn_entries = 10,
        .max_fdb_sta_entries = 2,
        .max_ports = 2, // Ethernet + Wi-Fi AP
    };

    esp_netif_inherent_config_t br_base = ESP_NETIF_INHERENT_DEFAULT_BR();
    br_base.bridge_info = &br_cfg;
    memcpy(br_base.mac, common_mac, ETH_ADDR_LEN);
    br_base.route_prio = 20;

    esp_netif_config_t br_netif_cfg = {
        .base = &br_base,
        .stack = ESP_NETIF_NETSTACK_DEFAULT_BR,
    };
    esp_netif_t *br_netif = esp_netif_new(&br_netif_cfg);

    esp_netif_br_glue_handle_t glue = esp_netif_br_glue_new();
    ESP_ERROR_CHECK(esp_netif_br_glue_add_port(glue, eth_netif));
    ESP_ERROR_CHECK(esp_netif_br_glue_add_wifi_port(glue, ap_netif));
    ESP_ERROR_CHECK(esp_netif_attach(br_netif, glue));

    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, &eth_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));

    bool promiscuous = true;
    ESP_ERROR_CHECK(esp_eth_ioctl(eth_handle, ETH_CMD_S_PROMISCUOUS, &promiscuous));
    ESP_ERROR_CHECK(esp_eth_start(eth_handle));
    ESP_ERROR_CHECK(esp_wifi_start());
    start_http();

    ESP_LOGI(TAG, "Transparent bridge ready: Ethernet uplink <-> Wi-Fi AP");
}
