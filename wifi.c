/*
  wifi.c - An embedded CNC Controller with rs274/ngc (g-code) support

  WiFi comms for RP2040 (Pi Pico W)

  Part of grblHAL

  Copyright (c) 2022-2026 Terje Io

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.
*/

#include "driver.h"

#if WIFI_ENABLE

#include <string.h>

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"

#include "networking/networking.h"
#include "networking/mqtt.h"
#include "networking/utils.h"
#include "lwip/timeouts.h"
#include "lwip/apps/mdns.h"

#include "wifi.h"
//#include "dnsserver.h"
#include "grbl/report.h"
#include "grbl/task.h"
#include "grbl/nvs_buffer.h"
#include "grbl/protocol.h"

//#define WIFI_DEBUG
#define USE_LWIP_POLLING 1

typedef struct
{
    grbl_wifi_mode_t mode;
    wifi_sta_settings_t sta;
    wifi_ap_settings_t ap;
} wifi_settings_t;

static int cyw43_if;
static bool scan_in_progress = false;
static wifi_settings_t wifi;
static network_services_t allowed_services;
static ap_list_t ap_list = {0}, ap_list_found = {0};
//static dns_server_t dns_server;
static dhcp_server_t dhcp_server;
static nvs_address_t nvs_address;
static on_report_options_ptr on_report_options;
static on_execute_realtime_ptr on_execute_realtime;
static on_stream_changed_ptr on_stream_changed;
static char netservices[NETWORK_SERVICES_LEN] = "";
static netadapter_t sta_ad, ap_ad;
static uint32_t country_codes[] = {
    CYW43_COUNTRY_WORLDWIDE,
    CYW43_COUNTRY_AUSTRALIA,
    CYW43_COUNTRY_AUSTRIA,
    CYW43_COUNTRY_BELGIUM,
    CYW43_COUNTRY_BRAZIL,
    CYW43_COUNTRY_CANADA,
    CYW43_COUNTRY_CHILE,
    CYW43_COUNTRY_CHINA,
    CYW43_COUNTRY_COLOMBIA,
    CYW43_COUNTRY_CZECH_REPUBLIC,
    CYW43_COUNTRY_DENMARK,
    CYW43_COUNTRY_ESTONIA,
    CYW43_COUNTRY_FINLAND,
    CYW43_COUNTRY_FRANCE,
    CYW43_COUNTRY_GERMANY,
    CYW43_COUNTRY_GREECE,
    CYW43_COUNTRY_HONG_KONG,
    CYW43_COUNTRY_HUNGARY,
    CYW43_COUNTRY_ICELAND,
    CYW43_COUNTRY_INDIA,
    CYW43_COUNTRY_ISRAEL,
    CYW43_COUNTRY_ITALY,
    CYW43_COUNTRY_JAPAN,
    CYW43_COUNTRY_KENYA,
    CYW43_COUNTRY_LATVIA,
    CYW43_COUNTRY_LIECHTENSTEIN,
    CYW43_COUNTRY_LITHUANIA,
    CYW43_COUNTRY_LUXEMBOURG,
    CYW43_COUNTRY_MALAYSIA,
    CYW43_COUNTRY_MALTA,
    CYW43_COUNTRY_MEXICO,
    CYW43_COUNTRY_NETHERLANDS,
    CYW43_COUNTRY_NEW_ZEALAND,
    CYW43_COUNTRY_NIGERIA,
    CYW43_COUNTRY_NORWAY,
    CYW43_COUNTRY_PERU,
    CYW43_COUNTRY_PHILIPPINES,
    CYW43_COUNTRY_POLAND,
    CYW43_COUNTRY_PORTUGAL,
    CYW43_COUNTRY_SINGAPORE,
    CYW43_COUNTRY_SLOVAKIA,
    CYW43_COUNTRY_SLOVENIA,
    CYW43_COUNTRY_SOUTH_AFRICA,
    CYW43_COUNTRY_SOUTH_KOREA,
    CYW43_COUNTRY_SPAIN,
    CYW43_COUNTRY_SWEDEN,
    CYW43_COUNTRY_SWITZERLAND,
    CYW43_COUNTRY_TAIWAN,
    CYW43_COUNTRY_THAILAND,
    CYW43_COUNTRY_TURKEY,
    CYW43_COUNTRY_UK,
    CYW43_COUNTRY_USA
};

static void status_event_publish (network_flags_t changed);

static on_mqtt_client_connected_ptr on_client_connected;

static void mqtt_connection_changed (bool connected)
{
    sta_ad.status.mqtt_connected = connected;

    status_event_publish((network_flags_t){ .mqtt_connected = On });

    if(on_client_connected)
         on_client_connected(connected);
}

#if WIFI_SOFTAP
    static network_flags_t ap_status = {};
    static void ap_status_event_publish (network_flags_t changed);
#endif

static uint32_t get_country_code (char *country_id)
{
    char *country;
    uint_fast8_t idx = sizeof(country_codes) / sizeof(uint32_t);

    if(*country_id) do {
        country = (char *)&country_codes[--idx];
        if(*country_id == *country && *(country_id + 1) == *(country + 1))
            return country_codes[idx];
    } while(idx);

    return 0;
}

ap_list_t *wifi_get_aplist (void)
{
    return ap_list_found.ap_records ? &ap_list_found : NULL;
}

void wifi_release_aplist (void)
{
    if(ap_list_found.ap_records) {
        free(ap_list_found.ap_records);
        ap_list_found.ap_records = NULL;
    }
}

char *wifi_get_authmode_name (uint32_t authmode)
{
    return authmode == CYW43_AUTH_OPEN ? "open" :
           authmode == CYW43_AUTH_WPA_TKIP_PSK ? "wpa-psk" :
           authmode == CYW43_AUTH_WPA2_AES_PSK ? "wpa2-psk" :
           authmode == CYW43_AUTH_WPA2_MIXED_PSK ? "wpa-wpa2-psk" :
           "unknown";
}

static network_info_t *get_info (const char *interface)
{
    static network_info_t info = {};

    if(interface == sta_ad.if_name || interface == ap_ad.if_name) {

        netadapter_t *adapter = interface == sta_ad.if_name ? &sta_ad : &ap_ad;

        memcpy(&info.status, &adapter->cfg, sizeof(network_settings_t));

        uint8_t bmac[6];

        cyw43_wifi_get_mac(&cyw43_state, cyw43_if, bmac);
        sprintf(info.mac, MAC_FORMAT_STRING, bmac[0], bmac[1], bmac[2], bmac[3], bmac[4], bmac[5]);
    
        strcpy(info.status.ip, adapter->ip);
   
        if(info.status.ip_mode == IpMode_DHCP) {
            *info.status.gateway = '\0';
            *info.status.mask = '\0';
        }

        info.wifi_mode = interface == sta_ad.if_name ? WiFiMode_STA : WiFiMode_AP;
        info.interface = (const char *)interface;
        info.is_ethernet = false;
        info.link_up = false;
    //    info.mbps = 100;
        info.status.services = adapter->services;
#if LWIP_ALTCP_TLS
        info.tls = interface == sta_ad.if_name && !!sta_ad.tls;
#endif

#if MQTT_ENABLE
        networking_make_mqtt_clientid(info.mac, info.mqtt_client_id);
#endif

        return &info;
    }

    return NULL;
}

static void status_event_out (void *data)
{
    networking.event(sta_ad.if_name, (network_status_t){ .value = (uint32_t)data });
}

static void status_event_publish (network_flags_t changed)
{
    task_add_immediate(status_event_out, (void *)((network_status_t){ .changed = changed, .flags = sta_ad.status }).value);
}

static inline void services_poll (network_services_t services)
{
#if TELNET_ENABLE
    if(services.telnet)
        telnetd_poll();
#endif
#if WEBSOCKET_ENABLE
    if(services.websocket)
        websocketd_poll();
#endif
#if FTP_ENABLE
    if(services.ftp)
        ftpd_poll();
#endif

#if MODBUS_ENABLE & MODBUS_TCP_ENABLED
    modbus_tcp_client_poll();
#endif
}

static void lwIPHostTimerHandler (void *arg)
{
    network_services_t *services = arg;

    if(services->mask)
        sys_timeout(STREAM_POLL_INTERVAL, lwIPHostTimerHandler, arg);

    services_poll(*services);
}

static void start_services (struct netif *netif, netadapter_t *adapter)
{
    cyw43_arch_lwip_begin();

    networking_start_services(netif, adapter);

#if USE_LWIP_POLLING && (TELNET_ENABLE || WEBSOCKET_ENABLE || FTP_ENABLE)
    sys_timeout(STREAM_POLL_INTERVAL, lwIPHostTimerHandler, &adapter->services);
#endif
    cyw43_arch_lwip_end();
}

static int scan_result (void *env, const cyw43_ev_scan_result_t *result)
{
    if (result) {

        if(ap_list.ap_records) { // do not add duplicates
            ssid_t ssid;
            uint_fast8_t idx = ap_list.ap_num;
 
            strncpy(ssid, result->ssid, result->ssid_len);
            ssid[result->ssid_len] = '\0';
 
            do {
                if(!strcmp(ap_list.ap_records[--idx].ssid, ssid))
                    return 0;
            } while(idx);
        }

        ap_record_t *records;
        if((records = realloc((void *)ap_list.ap_records, (ap_list.ap_num + 1) * sizeof(ap_record_t)))) {
            ap_list.ap_records = records;
            ap_list.ap_records[ap_list.ap_num].authmode = result->auth_mode;
            ap_list.ap_records[ap_list.ap_num].rssi = result->rssi;
            ap_list.ap_records[ap_list.ap_num].primary = true;            
            ap_list.ap_records[ap_list.ap_num].channel = result->channel;
            memcpy(&ap_list.ap_records[ap_list.ap_num].bssid, result->bssid, sizeof(result->bssid));
            strncpy(ap_list.ap_records[ap_list.ap_num].ssid, result->ssid, result->ssid_len);
            ap_list.ap_records[ap_list.ap_num].ssid[result->ssid_len] = '\0';
            ap_list.ap_num++;
        }
    }

    return 0;
}

#ifdef WIFI_DEBUG

void wifi_debug (char *context)
{
    int status = cyw43_tcpip_link_status(&cyw43_state, cyw43_if);

    hal.stream.write("[MSG:");
    hal.stream.write(context);

    if(status >= 0) {
        hal.stream.write("_STATUS=");
        hal.stream.write(uitoa(status));
    } else {
        hal.stream.write("_STATUS=-");
        hal.stream.write(uitoa(-status));
    }

    hal.stream.write("]" ASCII_EOL);
}

#endif

static void ap_scan (void *data)
{
    static bool led_on = false;

    if(scan_in_progress) {
 
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, (led_on = !led_on));

        if(!(scan_in_progress = cyw43_wifi_scan_active(&cyw43_state))) {
            if(ap_list.ap_records) {
                wifi_release_aplist();
                memcpy(&ap_list_found, &ap_list, sizeof(ap_list_t));
                ap_list_found.timestamp = hal.get_elapsed_ticks();
                memset(&ap_list, 0, sizeof(ap_list_t));
            }
            task_add_immediate(report_plain, "WIFI AP SCAN COMPLETED");
        }
    }

    if(scan_in_progress)
        task_add_delayed(ap_scan, NULL, 1000);
}

static void enet_poll (void *data)
{
    static int last_status = -100;
   
    int status;

    cyw43_arch_poll();
#if !USE_LWIP_POLLING
    services_poll(ap_ad.status.link_up ? ap_ad.services : sta_ad.services);
#endif

    if((status = cyw43_tcpip_link_status(&cyw43_state, cyw43_if)) != last_status) {

        sta_ad.status.link_up = status == CYW43_LINK_UP;
        last_status = status;

        switch(status) {

            case CYW43_LINK_FAIL:
                task_add_immediate(report_plain, "LINK FAIL");
                break;
                
            case CYW43_LINK_BADAUTH:
                task_add_immediate(report_plain, "BAD AUTH");
                break;

//                case CYW43_LINK_JOIN:
//                    task_add_immediate(report_plain, "WIFI JOIN OK");
//                    break;

#if WIFI_SOFTAP
            case CYW43_LINK_UP:
                if(wifi.mode == WiFiMode_AP) {
                    struct netif *netif = netif_default; //netif_get_by_index(0);
                    if(netif) {
                        ip4addr_ntoa_r(netif_ip_addr4(netif), ap_ad.ip, IP4ADDR_STRLEN_MAX);
//                        start_services(netif, &ap_ad);
                    }
                }
                break;
#endif

//                case CYW43_LINK_NOIP:
//                    task_add_immediate(report_plain, "WIFI NOIP");
//                    break;

            case CYW43_LINK_NONET:
                task_add_immediate(report_plain, "WIFI NONET");
                break;

            default:
#ifdef WIFI_DEBUG
                wifi_debug("POLL");
#endif
                break;
        }
    }
}

void wifi_ap_scan (void)
{
    ap_list.ap_num = 0;
    if(ap_list.ap_records) {
        free(ap_list.ap_records);
        ap_list.ap_records = NULL;
    }

    if (!scan_in_progress) {
        cyw43_wifi_scan_options_t scan_options = {0};
        if(scan_in_progress = cyw43_wifi_scan(&cyw43_state, &scan_options, NULL, scan_result) == 0)
            task_add_delayed(ap_scan, NULL, 1000);
    } else if(!cyw43_wifi_scan_active(&cyw43_state))
        scan_in_progress = false; 
}

/*
define CYW43_LINK_DOWN         (0)     ///< link is down
#define CYW43_LINK_JOIN         (1)     ///< Connected to wifi
#define CYW43_LINK_NOIP         (2)     ///< Connected to wifi, but no IP address
#define CYW43_LINK_UP           (3)     ///< Connect to wifi with an IP address
#define CYW43_LINK_FAIL         (-1)    ///< Connection failed
#define CYW43_LINK_NONET        (-2)    ///< No matching SSID found (could be out of range, or down)
#define CYW43_LINK_BADAUTH      (-3)    ///< Authenticatation failure
*/
static void netif_sta_status_callback (struct netif *netif)
{
#ifdef WIFI_DEBUG
    wifi_debug("STA_NETIF");
#endif

    switch(cyw43_tcpip_link_status(&cyw43_state, cyw43_if)) {

        case CYW43_LINK_UP:
            if(netif->ip_addr.addr != 0) {
                ip4addr_ntoa_r(netif_ip_addr4(netif), sta_ad.ip, IP4ADDR_STRLEN_MAX);
                start_services(netif, &sta_ad);
                if(!sta_ad.status.ip_aquired) {
                    sta_ad.status.link_up = sta_ad.status.link_up = sta_ad.status.ip_aquired = On;
                    status_event_publish((network_flags_t){ .link_up = On, .ip_aquired = On });
                }
            }
            break;

        case CYW43_LINK_DOWN:
            *sta_ad.ip = '\0';
            if(sta_ad.status.ip_aquired) {
                sta_ad.status.link_up = sta_ad.status.ip_aquired = Off;
                status_event_publish((network_flags_t){ .link_up = On, .ip_aquired = On });
            }
            task_add_immediate(report_plain, "WIFI STA DISCONNECTED");
            break;

        case CYW43_LINK_FAIL:
        case CYW43_LINK_BADAUTH:
            *sta_ad.ip = '\0';
            if(sta_ad.status.ip_aquired) {
                sta_ad.status.link_up = sta_ad.status.ip_aquired = Off;
                status_event_publish((network_flags_t){ .link_up = On, .ip_aquired = On });
            }
            task_add_immediate(report_plain, "WIFI STA CONNECT FAILED");
            break;

//        case CYW43_LINK_JOIN:
//            task_add_immediate(report_plain, "WIFI JOIN OK");
//            break;

//        case CYW43_LINK_NOIP:
//            task_add_immediate(report_plain, "WIFI NOIP");
//            break;
 
        case CYW43_LINK_NONET:
            task_add_immediate(report_plain, "WIFI NONET");
            break;

        default:
            break;
    }
}

static void link_sta_status_callback (struct netif *netif)
{
#ifdef WIFI_DEBUG
    wifi_debug("STA_LINK");
#endif

    switch(cyw43_tcpip_link_status(&cyw43_state, cyw43_if)) {

        case CYW43_LINK_UP:
            if(netif->ip_addr.addr != 0) {
                ip4addr_ntoa_r(netif_ip_addr4(netif), sta_ad.ip, IP4ADDR_STRLEN_MAX);
                start_services(netif, &sta_ad);
                wifi_ap_scan();
                if(!sta_ad.status.ip_aquired) {
                    sta_ad.status.link_up = sta_ad.status.ip_aquired = On;
                    status_event_publish((network_flags_t){ .link_up = On, .ip_aquired = On });
                }
            }
            break;

        case CYW43_LINK_DOWN:
            *sta_ad.ip = '\0';
            if(sta_ad.status.ip_aquired) {
                sta_ad.status.link_up = sta_ad.status.ip_aquired = Off;
                status_event_publish((network_flags_t){ .link_up = On, .ip_aquired = On });
            }
            task_add_immediate(report_plain, "WIFI STA DISCONNECTED");
            break;

        case CYW43_LINK_FAIL:
        case CYW43_LINK_BADAUTH:
           *sta_ad.ip = '\0';
            if(sta_ad.status.ip_aquired) {
                sta_ad.status.link_up = sta_ad.status.ip_aquired = Off;
                status_event_publish((network_flags_t){ .link_up = On, .ip_aquired = On });
            }
            task_add_immediate(report_plain, "WIFI STA CONNECT FAILED");
            break;

 //       case CYW43_LINK_JOIN:
 //           task_add_immediate(report_plain, "WIFI JOIN OK");
 //           break;

 //       case CYW43_LINK_NOIP:
 //           task_add_immediate(report_plain, "WIFI NOIP");
 //           break;

        case CYW43_LINK_NONET:
            task_add_immediate(report_plain, "WIFI NONET");
            break;

        default:
            break;
    }
}

#if WIFI_SOFTAP

static bool dhcp = false;
static void ap_status_event_out (void *data)
{
    networking.event(ap_ad.if_name, (network_status_t){ .value = (uint32_t)data });
}

static void ap_status_event_publish (network_flags_t changed)
{
    task_add_immediate(ap_status_event_out, (void *)((network_status_t){ .changed = changed, .flags = ap_status }).value);
}

static void link_ap_status_callback (struct netif *netif)
{
#ifdef WIFI_DEBUG
    wifi_debug("AP_LINK");
#endif
    static bool dhcp_running = false;

    switch(cyw43_tcpip_link_status(&cyw43_state, cyw43_if)) {

        case CYW43_LINK_UP:
            if((ap_status.link_up = netif->ip_addr.addr != 0)) {
                ip4addr_ntoa_r(netif_ip_addr4(netif), ap_ad.ip, IP4ADDR_STRLEN_MAX);
                start_services(netif, &ap_ad);
          //      services.dns = dns_server_start(netif_default);
                if(!dhcp_running)
                    dhcp_running = dhcp_start(netif_default) == ERR_OK;
//                wifi_ap_scan();
            }
            ap_status.ip_aquired = ap_status.link_up;
            ap_status_event_publish((network_flags_t){ .link_up = On, .ip_aquired = On });
            task_add_immediate(report_plain, "AP READY");
            break;

        case CYW43_LINK_DOWN:
            *ap_ad.ip = '\0';
            ap_status.link_up = ap_status.ip_aquired = Off;
            ap_status_event_publish((network_flags_t){ .link_up = On, .ip_aquired = On });
            task_add_immediate(report_plain, "STA DISCONNECTED");
            break;
    }
}

static void netif_ap_status_callback (struct netif *netif)
{
#ifdef WIFI_DEBUG
    wifi_debug("AP_NETIF");
#endif

    switch(cyw43_tcpip_link_status(&cyw43_state, cyw43_if)) {

        case CYW43_LINK_UP:
            if(netif->ip_addr.addr != 0) {
                ip4addr_ntoa_r(netif_ip_addr4(netif), ap_ad.ip, IP4ADDR_STRLEN_MAX);
                start_services(netif, &ap_ad);
            }
            task_add_immediate(report_plain, "WIFI AP READY");
            break;

        case CYW43_LINK_DOWN:
            *ap_ad.ip = '\0';
            task_add_immediate(report_plain, "WIFI STA DISCONNECTED");
            break;

        default:
            break;
    }
}

#endif

static inline void set_addr (char *ip, ip4_addr_t *addr)
{
    memcpy(ip, addr, sizeof(ip4_addr_t));
}

static inline void get_addr (ip4_addr_t *addr, char *ip)
{
    memcpy(addr, ip, sizeof(ip4_addr_t));
}

static void init_settings (int itf, network_settings_t *adapter, network_settings_t *settings)
{
    cyw43_if = itf;
    memcpy(adapter, settings, sizeof(network_settings_t));
}

bool wifi_start (void)
{
    int ret;
    uint32_t country_code;

    if(nvs_address == 0)
        return false;

    if((country_code = get_country_code(wifi.ap.country)))
        ret = cyw43_arch_init_with_country(country_code);
    else
        ret = cyw43_arch_init();

    if(ret != 0) {
        task_run_on_startup(report_plain, "WIFI STARTUP FAILED");
        return false;
    }

#if WIFI_SOFTAP 

    if(wifi.mode == WiFiMode_AP && *wifi.ap.ssid) {

        init_settings(CYW43_ITF_AP, &ap_ad.cfg, &wifi.ap.network);

        cyw43_arch_enable_ap_mode(wifi.ap.ssid,
                                   *wifi.ap.password ? wifi.ap.password : NULL,
                                    *wifi.ap.password ? CYW43_AUTH_WPA2_AES_PSK : CYW43_AUTH_OPEN);

//        struct netif *ap = &cyw43_state.netif[CYW43_ITF_AP];
#if LWIP_NETIF_HOSTNAME
        netif_set_hostname(netif_default, ap_ad.cfg.hostname);
#endif
        netif_set_status_callback(netif_default, netif_ap_status_callback);
        netif_set_link_callback(netif_default, link_ap_status_callback);

        ip4_addr_t gw, mask;

        get_addr(&gw, ap_ad.cfg.ip);
        get_addr(&mask, ap_ad.cfg.mask);

        dhcp = dhcp_server_init(&dhcp_server, &gw, &mask);
//    dns_server_t dns_server;
//    dns_server_init(&dns_server, netif_default, &gw);

        netif_index_to_name(1, ap_ad.if_name);

        ap_status.interface_up = On;
        ap_status_event_publish((network_flags_t){ .interface_up = On });
    }

#endif

    if(wifi.mode == WiFiMode_STA && *wifi.sta.ssid) {

        init_settings(CYW43_ITF_STA, &sta_ad.cfg, &wifi.sta.network);

        cyw43_arch_enable_sta_mode();

#if LWIP_NETIF_HOSTNAME
        netif_set_hostname(netif_default, sta_ad.cfg.hostname);
#endif
        netif_index_to_name(1, sta_ad.if_name);

        sta_ad.status.interface_up = On;
        status_event_publish((network_flags_t){ .interface_up = On });

        netif_set_status_callback(netif_default, netif_sta_status_callback);
        netif_set_link_callback(netif_default, link_sta_status_callback);

#if LWIP_ALTCP_TLS
        if(!(sta_ad.tls = networking_tls_config()))
            task_run_on_startup(report_warning, "Failed to setup secure networking!");
#endif

        if((ret = cyw43_arch_wifi_connect_bssid_async(wifi.sta.ssid,
                                                       networking_ismemnull(wifi.ap.bssid, sizeof(bssid_t)) ? NULL : wifi.ap.bssid,
                                                        *wifi.sta.password ? wifi.sta.password : NULL,
                                                         *wifi.sta.password ? CYW43_AUTH_WPA2_MIXED_PSK : CYW43_AUTH_OPEN)) != 0)
            task_run_on_startup(report_plain, "WIFI STARTUP FAILED");

#if SNTP_ENABLE
        networking_start_sntp(&sta_ad.cfg);
#endif

    }

#if PICO_CYW43_ARCH_POLL
    task_add_systick(enet_poll, NULL);
#endif

    return ret == 0;
}

bool wifi_ap_connect (char *ssid, char *password)
{
    bool ok = !ssid || (strlen(ssid) > 0 && strlen(ssid) < sizeof(ssid_t) && strlen(password) < sizeof(password_t));

    if(!ok)
        return false;
/*
    if(xEventGroupGetBits(wifi_event_group) & CONNECTED_BIT)
        esp_wifi_disconnect(); // TODO: delay until response is sent...

    if(xSemaphoreTake(aplist_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {

        ap_list.ap_selected = NULL;
        memset(&ap_list.ip_addr, 0, sizeof(ip4_addr_t));
        strcpy(ap_list.ap_status, ssid ? "Connecting..." : "");

        xSemaphoreGive(aplist_mutex);
    }

    memset(&wifi_sta_config, 0, sizeof(wifi_config_t));

    if(ssid) {

        strcpy((char *)wifi_sta_config.sta.ssid, ssid);
        strcpy((char *)wifi_sta_config.sta.password, password);

        ok = esp_wifi_set_config(ESP_IF_WIFI_STA, &wifi_sta_config) == ESP_OK && esp_wifi_connect() == ESP_OK;
    }
*/
    return ok;
}

bool wifi_stop (void)
{
    networking_stop_services(netif_default, &sta_ad);

    cyw43_arch_deinit();

    return true;
}

// Settings

static status_code_t wifi_set_country (setting_id_t setting, char *value)
{
    status_code_t status;

    strcaps(value);

    if((status = *value == '\0' || get_country_code(value) != 0 ? Status_OK : Status_GcodeValueOutOfRange) == Status_OK)
        strncpy(wifi.ap.country, value, 2);

    return status;
}

static char *wifi_get_country (setting_id_t setting)
{
    return wifi.ap.country;
}

static status_code_t wifi_set_bssid (setting_id_t setting, char *value)
{
    return networking_string_to_mac(value, wifi.ap.bssid) ? Status_OK : Status_InvalidStatement;
}

static char *wifi_get_bssid (setting_id_t setting)
{
    return networking_mac_to_string(wifi.ap.bssid);
}

static status_code_t wifi_set_int (setting_id_t setting, uint_fast16_t value)
{
    switch(setting) {

        case Setting_NetworkServices:
            wifi.sta.network.services.mask = wifi.ap.network.services.mask = (uint8_t)value & allowed_services.mask;
            break;

#if TELNET_ENABLE
        case Setting_TelnetPort3:
            wifi.sta.network.telnet_port = wifi.ap.network.telnet_port = (uint16_t)value;
            break;
#endif

#if FTP_ENABLE
        case Setting_FtpPort3:
            wifi.sta.network.ftp_port = wifi.ap.network.ftp_port = (uint16_t)value;
            break;
#endif

#if HTTP_ENABLE
        case Setting_HttpPort3:
            wifi.sta.network.http_port = wifi.ap.network.http_port = (uint16_t)value;
            break;
#endif

#if WEBSOCKET_ENABLE
        case Setting_WebSocketPort3:
            wifi.sta.network.websocket_port = wifi.ap.network.websocket_port = (uint16_t)value;
            break;
#endif
        default:
            break;
    }

    return Status_OK;
}

static uint_fast16_t wifi_get_int (setting_id_t setting)
{
    uint_fast16_t value = 0;

    switch(setting) {

        case Setting_NetworkServices:
            value = wifi.sta.network.services.mask & allowed_services.mask;
            break;

#if TELNET_ENABLE
        case Setting_TelnetPort3:
            value = wifi.sta.network.telnet_port;
            break;
#endif

#if FTP_ENABLE
        case Setting_FtpPort3:
            value = wifi.sta.network.ftp_port;
            break;
#endif

#if HTTP_ENABLE
        case Setting_HttpPort3:
            value = wifi.sta.network.http_port;
            break;
#endif

#if WEBSOCKET_ENABLE
        case Setting_WebSocketPort3:
            value = wifi.sta.network.websocket_port;
            break;
#endif
        default:
            break;
    }

    return value;
}

static status_code_t wifi_set_ip (setting_id_t setting, char *value)
{
    ip4_addr_t addr;

    if(ip4addr_aton(value, &addr) != 1)
        return Status_InvalidStatement;

    status_code_t status = Status_OK;

    switch(setting) {

        case Setting_IpAddress3:
            set_addr(wifi.sta.network.ip, &addr);
            break;

        case Setting_Gateway3:
            set_addr(wifi.sta.network.gateway, &addr);
            break;

        case Setting_NetMask3:
            set_addr(wifi.sta.network.mask, &addr);
            break;

#if WIFI_SOFTAP

        case Setting_IpAddress2:
            if(strcmp("192.168.4.1", value))
                status = Status_SettingDisabled;
            else
                set_addr(wifi.ap.network.ip, &addr);
            break;

        case Setting_Gateway2:
            set_addr(wifi.ap.network.gateway, &addr);
            break;

        case Setting_NetMask2:
            set_addr(wifi.ap.network.mask, &addr);
            break;

#endif

#if MQTT_ENABLE

        case Setting_MQTTBrokerIpAddress:
            set_addr(wifi.sta.network.mqtt.ip, &addr);
            break;
#endif

        default:
            status = Status_Unhandled;
            break;
    }

    return status;
}

static char *wifi_get_ip (setting_id_t setting)
{
    static char ip[IPADDR_STRLEN_MAX];

    switch(setting) {

        case Setting_IpAddress3:
            ip4addr_ntoa_r((const ip_addr_t *)&wifi.sta.network.ip, ip, IPADDR_STRLEN_MAX);
            break;

        case Setting_Gateway3:
            ip4addr_ntoa_r((const ip_addr_t *)&wifi.sta.network.gateway, ip, IPADDR_STRLEN_MAX);
            break;

        case Setting_NetMask3:
            ip4addr_ntoa_r((const ip_addr_t *)&wifi.sta.network.mask, ip, IPADDR_STRLEN_MAX);
            break;

#if WIFI_SOFTAP

        case Setting_IpAddress2:
            ip4addr_ntoa_r((const ip_addr_t *)&wifi.ap.network.ip, ip, IPADDR_STRLEN_MAX);
            break;

        case Setting_Gateway2:
            ip4addr_ntoa_r((const ip_addr_t *)&wifi.ap.network.gateway, ip, IPADDR_STRLEN_MAX);
            break;

        case Setting_NetMask2:
            ip4addr_ntoa_r((const ip_addr_t *)&wifi.ap.network.mask, ip, IPADDR_STRLEN_MAX);
            break;

#endif

#if MQTT_ENABLE

        case Setting_MQTTBrokerIpAddress:
            ip4addr_ntoa_r((const ip_addr_t *)&wifi.sta.network.mqtt.ip, ip, IPADDR_STRLEN_MAX);
            break;

#endif

        default:
            *ip = '\0';
            break;
    }

    return ip;
}

static const setting_group_detail_t ethernet_groups [] = {
    { Group_Root, Group_Networking, "Networking" },
    { Group_Networking, Group_Networking_Wifi, "WiFi" }
};

static const setting_detail_t ethernet_settings[] = {
    { Setting_NetworkServices, Group_Networking, "Network Services", NULL, Format_Bitfield, netservices, NULL, NULL, Setting_NonCoreFn, wifi_set_int, wifi_get_int, NULL, { .reboot_required = On } },
    { Setting_WiFi_STA_SSID, Group_Networking_Wifi, "WiFi Station (STA) SSID", NULL, Format_String, "x(64)", NULL, "64", Setting_NonCore, &wifi.sta.ssid, NULL, NULL },
    { Setting_Wifi_AP_BSSID, Group_Networking_Wifi, "WiFi Access Point (AP) BSSID", NULL, Format_String, "x(17)", "17", "17", Setting_NonCoreFn, wifi_set_bssid, wifi_get_bssid, NULL, { .allow_null = On, .reboot_required = On } },
    { Setting_WiFi_STA_Password, Group_Networking_Wifi, "WiFi Station (STA) Password", NULL, Format_Password, "x(32)", NULL, "32", Setting_NonCore, &wifi.sta.password, NULL, NULL, { .allow_null = On } },
    { Setting_Wifi_AP_Country, Group_Networking_Wifi, "WiFi Country Code", NULL, Format_String, "x(2)", "2", "2", Setting_NonCoreFn, wifi_set_country, wifi_get_country, NULL, { .allow_null = On, .reboot_required = On } },
    { Setting_Hostname3, Group_Networking, "Hostname", NULL, Format_String, "x(32)", NULL, "32", Setting_NonCore, &wifi.sta.network.hostname, NULL, NULL, { .reboot_required = On } },
/*    { Setting_IpMode, Group_Networking, "IP Mode", NULL, Format_RadioButtons, "Static,DHCP,AutoIP", NULL, NULL, Setting_NonCoreFn, wifi_set_int, wifi_get_int, NULL, { .reboot_required = On } }, */
    { Setting_IpAddress3, Group_Networking, "IP Address", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, wifi_set_ip, wifi_get_ip, NULL, { .reboot_required = On } },
    { Setting_Gateway3, Group_Networking, "Gateway", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, wifi_set_ip, wifi_get_ip, NULL, { .reboot_required = On } },
    { Setting_NetMask3, Group_Networking, "Netmask", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, wifi_set_ip, wifi_get_ip, NULL, { .reboot_required = On } },
#if WIFI_SOFTAP
    { Setting_WifiMode, Group_Networking_Wifi, "WiFi Mode", NULL, Format_RadioButtons, "Off,Station,Access Point", NULL, NULL, Setting_NonCore, &wifi.mode, NULL, NULL },
    { Setting_WiFi_AP_SSID, Group_Networking_Wifi, "WiFi Access Point (AP) SSID", NULL, Format_String, "x(64)", NULL, "64", Setting_NonCore, &wifi.ap.ssid, NULL, NULL },
    { Setting_WiFi_AP_Password, Group_Networking_Wifi, "WiFi Access Point (AP) Password", NULL, Format_Password, "x(32)", NULL, "32", Setting_NonCore, &wifi.ap.password, NULL, NULL, { .allow_null = On, .reboot_required = On } },
//    { Setting_Hostname2, Group_Networking, "Hostname (AP)", NULL, Format_String, "x(64)", NULL, "64", Setting_NonCore, &wifi.ap.network.hostname, NULL, NULL, { .reboot_required = On } },
//    { Setting_IpAddress2, Group_Networking, "IP Address (AP)", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, wifi_set_ip, wifi_get_ip, NULL, { .reboot_required = On } },
//    { Setting_Gateway2, Group_Networking, "Gateway (AP)", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, wifi_set_ip, wifi_get_ip, NULL, { .reboot_required = On } },
//    { Setting_NetMask2, Group_Networking, "Netmask (AP)", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, wifi_set_ip, wifi_get_ip, NULL, { .reboot_required = On } },
#else
    { Setting_WifiMode, Group_Networking_Wifi, "WiFi Mode", NULL, Format_RadioButtons, "Off,Station", NULL, NULL, Setting_NonCore, &wifi.mode, NULL, NULL },
#endif
#if TELNET_ENABLE
    { Setting_TelnetPort3, Group_Networking, "Telnet port", NULL, Format_Integer, "####0", "1", "65535", Setting_NonCoreFn, wifi_set_int, wifi_get_int, NULL, { .reboot_required = On } },
#endif
#if HTTP_ENABLE
    { Setting_HttpPort3, Group_Networking, "HTTP port", NULL, Format_Integer, "####0", "1", "65535", Setting_NonCoreFn, wifi_set_int, wifi_get_int, NULL, { .reboot_required = On } },
#endif
#if FTP_ENABLE
    { Setting_FtpPort3, Group_Networking, "FTP port", NULL, Format_Int16, "####0", "1", "65535", Setting_NonCoreFn, wifi_set_int, wifi_get_int, NULL, { .reboot_required = On } },
#endif
#if WEBSOCKET_ENABLE
    { Setting_WebSocketPort3, Group_Networking, "Websocket port", NULL, Format_Integer, "####0", "1", "65535", Setting_NonCoreFn, wifi_set_int, wifi_get_int, NULL, { .reboot_required = On } },
#endif
#if SNTP_ENABLE
    { Setting_NTPServerURI, Group_Networking, "NTP server 1", NULL, Format_String, "x(64)", NULL, "64", Setting_NonCore, wifi.sta.network.ntp_server[0], NULL, NULL, { .reboot_required = On } },
#if SNTP_MAX_SERVERS > 1
    { Setting_NTPServerURI_2, Group_Networking, "NTP server 2", NULL, Format_String, "x(64)", NULL, "64", Setting_NonCore, wifi.sta.network.ntp_server[1], NULL, NULL, { .reboot_required = On } },
#endif
#if SNTP_MAX_SERVERS > 2
    { Setting_NTPServerURI_3, Group_Networking, "NTP server 3", NULL, Format_String, "x(64)", NULL, "64", Setting_NonCore, wifi.sta.network.ntp_server[2], NULL, NULL, { .reboot_required = On } },
#endif
#endif
#if MQTT_ENABLE
    { Setting_MQTTBrokerIpAddress, Group_Networking, "MQTT broker IP Address", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, wifi_set_ip, wifi_get_ip, NULL, { .reboot_required = On } },
    { Setting_MQTTBrokerPort, Group_Networking, "MQTT broker port", NULL, Format_Int16, "####0", "1", "65535", Setting_NonCore, &wifi.sta.network.mqtt.port, NULL, NULL, { .reboot_required = On } },
    { Setting_MQTTBrokerUserName, Group_Networking, "MQTT broker username", NULL, Format_String, "x(32)", NULL, "32", Setting_NonCore, &wifi.sta.network.mqtt.user, NULL, NULL, { .allow_null = On } },
    { Setting_MQTTBrokerPassword, Group_Networking, "MQTT broker password", NULL, Format_Password, "x(32)", NULL, "32", Setting_NonCore, &wifi.sta.network.mqtt.password, NULL, NULL, { .allow_null = On } },
#endif
};

#ifndef NO_SETTINGS_DESCRIPTIONS

static const setting_descr_t ethernet_settings_descr[] = {
    { Setting_NetworkServices, "Network services to enable." },
    { Setting_WiFi_STA_SSID, "WiFi Station (STA) SSID." },
    { Setting_Wifi_AP_BSSID, "Optional WiFi Access Point BSSID (MAC) to connect to, colon delimited values." },
    { Setting_WiFi_STA_Password, "WiFi Station (STA) Password." },
    { Setting_Wifi_AP_Country, "ISO3166 country code, controls availability of channels 12-14.\\n"
                               "Set to blank or ""XX"" for generic worldwide channels." },
    { Setting_Hostname3, "Network hostname." },
//    { Setting_IpMode, "IP Mode." },
    { Setting_IpAddress3, "Static IP address." },
    { Setting_Gateway3, "Static gateway address." },
    { Setting_NetMask3, "Static netmask." },
#if WIFI_SOFTAP
    { Setting_WifiMode, "WiFi Mode." },
    { Setting_WiFi_AP_SSID, "WiFi Access Point (AP) SSID." },
    { Setting_WiFi_AP_Password, "WiFi Access Point (AP) Password." },
//    { Setting_Hostname2, "Network hostname." },
//    { Setting_IpAddress2, "Static IP address." },
//    { Setting_Gateway2, "Static gateway address." },
//    { Setting_NetMask2, "Static netmask." },
#else
    { Setting_WifiMode, "WiFi Mode." },
#endif
#if TELNET_ENABLE
    { Setting_TelnetPort3, "(Raw) Telnet port number listening for incoming connections." },
#endif
#if FTP_ENABLE
    { Setting_FtpPort3, "FTP port number listening for incoming connections." },
#endif
#if HTTP_ENABLE
    { Setting_HttpPort3, "HTTP port number listening for incoming connections." },
#endif
#if WEBSOCKET_ENABLE
    { Setting_WebSocketPort3, "Websocket port number listening for incoming connections."
                              "NOTE: WebUI requires this to be HTTP port number + 1."
    },
#endif
#if SNTP_ENABLE
    { Setting_NTPServerURI, "Address of time server 1." },
#if SNTP_MAX_SERVERS > 1
    { Setting_NTPServerURI_2, "Address of time server 2." },
#endif
#if SNTP_MAX_SERVERS > 2
    { Setting_NTPServerURI_3, "Address of time server 3." },
#endif
#endif
#if MQTT_ENABLE
    { Setting_MQTTBrokerIpAddress, "IP address for remote MQTT broker. Set to 0.0.0.0 to disable connection." },
    { Setting_MQTTBrokerPort, "Remote MQTT broker portnumber." },
    { Setting_MQTTBrokerUserName, "Remote MQTT broker username." },
    { Setting_MQTTBrokerPassword, "Remote MQTT broker password." },
#endif
};

#endif

static void wifi_settings_save (void)
{
    hal.nvs.memcpy_to_nvs(nvs_address, (uint8_t *)&wifi, sizeof(wifi_settings_t), true);
}

static void wifi_settings_restore (void)
{
    ip4_addr_t addr;

    memset(&wifi, 0, sizeof(wifi_settings_t));

    wifi.mode = WiFiMode_STA;

// Station

    strlcpy(wifi.sta.network.hostname, NETWORK_STA_HOSTNAME, sizeof(wifi.sta.network.hostname));

    wifi.sta.network.ip_mode = (ip_mode_t)NETWORK_STA_IPMODE;

    if(ip4addr_aton(NETWORK_STA_IP, &addr) == 1)
        set_addr(wifi.sta.network.ip, &addr);

    if(ip4addr_aton(NETWORK_STA_GATEWAY, &addr) == 1)
        set_addr(wifi.sta.network.gateway, &addr);

#if NETWORK_STA_IPMODE == 0
    if(ip4addr_aton(NETWORK_STA_MASK, &addr) == 1)
        set_addr(wifi.sta.network.mask, &addr);
 #else
    if(ip4addr_aton("255.255.255.0", &addr) == 1)
        set_addr(wifi.sta.network.mask, &addr);
#endif

// Access Point

#if WIFI_SOFTAP

    wifi.ap.network.ip_mode = IpMode_Static;
    strlcpy(wifi.ap.network.hostname, NETWORK_AP_HOSTNAME, sizeof(wifi.ap.network.hostname));
    strlcpy(wifi.ap.ssid, NETWORK_AP_SSID, sizeof(wifi.ap.ssid));
    strlcpy(wifi.ap.password, NETWORK_AP_PASSWORD, sizeof(wifi.ap.password));

    if(ip4addr_aton(NETWORK_AP_IP, &addr) == 1)
        set_addr(wifi.ap.network.ip, &addr);

    if(ip4addr_aton(NETWORK_AP_GATEWAY, &addr) == 1)
        set_addr(wifi.ap.network.gateway, &addr);

    if(ip4addr_aton(NETWORK_AP_MASK, &addr) == 1)
        set_addr(wifi.ap.network.mask, &addr);

#if SNTP_ENABLE
    strcpy(wifi.ap.network.ntp_server[0], SNTP_SERVER_ADDR0);
#if SNTP_MAX_SERVERS > 1
    strcpy(wifi.ap.network.ntp_server[1], SNTP_SERVER_ADDR1);
#endif
#if SNTP_MAX_SERVERS > 2
    strcpy(wifi.ap.network.ntp_server[2], SNTP_SERVER_ADDR2);
#endif
#endif


#endif

#if MQTT_ENABLE

    wifi.sta.network.mqtt.port = NETWORK_MQTT_PORT;

  #ifdef MQTT_IP_ADDRESS
    if(ip4addr_aton(MQTT_IP_ADDRESS, &addr) == 1)
        set_addr(wifi.sta.network.mqtt.ip, &addr);
  #endif

  #ifdef MQTT_USERNAME
    strcpy(wifi.sta.network.mqtt.user, MQTT_USERNAME);
  #endif
  #ifdef MQTT_PASSWORD
    strcpy(wifi.sta.network.mqtt.password, MQTT_PASSWORD);
  #endif

#endif

// Common

    wifi.sta.network.telnet_port = wifi.ap.network.telnet_port = NETWORK_TELNET_PORT;
    wifi.sta.network.ftp_port = wifi.ap.network.ftp_port = NETWORK_FTP_PORT;
    wifi.sta.network.http_port = wifi.ap.network.http_port = NETWORK_HTTP_PORT;
    wifi.sta.network.websocket_port = wifi.ap.network.websocket_port = NETWORK_WEBSOCKET_PORT;
    wifi.sta.network.services = wifi.ap.network.services = allowed_services;

    hal.nvs.memcpy_to_nvs(nvs_address, (uint8_t *)&wifi, sizeof(wifi_settings_t), true);
}

static void wifi_settings_load (void)
{
    ip4_addr_t ip;

    if(hal.nvs.memcpy_from_nvs((uint8_t *)&wifi, nvs_address, sizeof(wifi_settings_t), true) != NVS_TransferResult_OK)
        wifi_settings_restore();

// Sanity checks

    // AP ip/gateway adresses are hardcoded!
    ip.addr = PP_HTONL(CYW43_DEFAULT_IP_AP_ADDRESS);
    set_addr(wifi.ap.network.ip, &ip);
    set_addr(wifi.ap.network.gateway, &ip);

    ip.addr = PP_HTONL(CYW43_DEFAULT_IP_MASK);
    set_addr(wifi.ap.network.mask, &ip);

#if WIFI_SOFTAP
    if(wifi.mode == WiFiMode_APSTA)
        wifi.mode = WiFiMode_STA;
#else
    if(wifi.mode == WiFiMode_AP || wifi.mode == WiFiMode_APSTA)
        wifi.mode = WiFiMode_STA;
#endif

    wifi.sta.network.services.mask &= allowed_services.mask;
    wifi.ap.network.services.mask &= allowed_services.mask;
}

// end settings

extern network_services_t networking_get_services_list (char *list);

bool wifi_init (void)
{
    static setting_details_t setting_details = {
        .groups = ethernet_groups,
        .n_groups = sizeof(ethernet_groups) / sizeof(setting_group_detail_t),
        .settings = ethernet_settings,
        .n_settings = sizeof(ethernet_settings) / sizeof(setting_detail_t),
    #ifndef NO_SETTINGS_DESCRIPTIONS
        .descriptions = ethernet_settings_descr,
        .n_descriptions = sizeof(ethernet_settings_descr) / sizeof(setting_descr_t),
    #endif
        .save = wifi_settings_save,
        .load = wifi_settings_load,
        .restore = wifi_settings_restore
    };

    if((nvs_address = nvs_alloc(sizeof(wifi_settings_t)))) {

        networking_init();

#if MQTT_ENABLE
        on_client_connected = mqtt_events.on_client_connected;
        mqtt_events.on_client_connected = mqtt_connection_changed;
#endif

        settings_register(&setting_details);

#if MODBUS_ENABLE & MODBUS_TCP_ENABLED
        modbus_tcp_client_init();
#endif

        networking.get_info = get_info;
        allowed_services.mask = networking_get_services_list((char *)netservices).mask;
    }

    return nvs_address != 0;
}

#endif // WIFI_ENABLE
