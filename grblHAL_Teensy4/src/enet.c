/*
  enet.c - lwIP driver glue code for IMXRT1062 processor (on Teensy 4.1 board)

  Part of grblHAL

  Copyright (c) 2020-2026 Terje Io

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

#if ETHERNET_ENABLE

#include <math.h>
#include <stdio.h>
#include <string.h>

#include <lwipopts.h>
#include <lwip_k6x.h>
#include <lwip_t41.h>
#include <lwip/netif.h>
#include <lwip/dhcp.h>
#include <lwip/timeouts.h>

#include "grbl/report.h"
#include "grbl/task.h"
#include "grbl/nvs_buffer.h"

#include "networking/networking.h"

static bool dhcp = false;
static network_services_t allowed_services;
static nvs_address_t nvs_address;
static network_settings_t ethernet;
static char netservices[NETWORK_SERVICES_LEN] = "";
static netadapter_t network;

#if MQTT_ENABLE

static void status_event_publish (network_flags_t changed);

static on_mqtt_client_connected_ptr on_client_connected;

FLASHMEM static void mqtt_connection_changed (bool connected)
{
    network.status.mqtt_connected = connected;

    status_event_publish((network_flags_t){ .mqtt_connected = On });

    if(on_client_connected)
         on_client_connected(connected);
}

#endif

FLASHMEM static network_info_t *get_info (const char *interface)
{
    static network_info_t info = {};

    if(interface == network.if_name) {

        memcpy(&info.status, &network, sizeof(network_settings_t));

        strcpy(info.status.ip, network.ip);

        if(info.status.ip_mode == IpMode_DHCP) {
            *info.status.gateway = '\0';
            *info.status.mask = '\0';
        }

        info.interface = (const char *)network.if_name;
        info.is_ethernet = true;
        info.link_up = network.status.link_up;
        info.dhcp = dhcp;
        info.mbps = 100;
        info.status.services = network.services;

        struct netif *netif = netif_default; // netif_get_by_index(0);

        if(netif) {

            if(network.status.link_up) {
                ip4addr_ntoa_r(netif_ip_gw4(netif), info.status.gateway, IP4ADDR_STRLEN_MAX);
                ip4addr_ntoa_r(netif_ip_netmask4(netif), info.status.mask, IP4ADDR_STRLEN_MAX);
            }
            sprintf(info.mac, MAC_FORMAT_STRING, netif->hwaddr[0], netif->hwaddr[1], netif->hwaddr[2], netif->hwaddr[3], netif->hwaddr[4], netif->hwaddr[5]);
        }

#if MQTT_ENABLE
        networking_make_mqtt_clientid(info.mac, info.mqtt_client_id);
#endif

        return &info;
    }

    return NULL;
}

static void status_event_out (void *data)
{
    networking.event(network.if_name, (network_status_t){ .value = (uint32_t)data });
}

static void status_event_publish (network_flags_t changed)
{
    task_add_immediate(status_event_out, (void *)((network_status_t){ .changed = changed, .flags = network.status }).value);
}

static void netif_status_callback (struct netif *netif)
{
    if(netif->ip_addr.addr == 0 || !network.status.link_up)
        return;

    ip4addr_ntoa_r(netif_ip_addr4(netif), network.ip, IP4ADDR_STRLEN_MAX);

    if(network.cfg.ip_mode == IpMode_Static && !dhcp) {

        static dhcp_server_t dhcp_data;

        dhcp = dhcp_server_init(&dhcp_data, (ip_addr_t *)&network.cfg.ip, (ip_addr_t *)&network.cfg.mask);
    }

    networking_start_services(netif, &network);

    if(!network.status.ip_aquired) {
        network.status.ip_aquired = On;
        status_event_publish((network_flags_t){ .ip_aquired = On });
    }
}

static void link_status_callback (struct netif *netif)
{
    static bool dhcp_running = false;

    bool isLinkUp = netif_is_link_up(netif);

    if(isLinkUp != network.status.link_up) {

        network_flags_t changed = { .link_up = On };

        if((network.status.link_up = isLinkUp)) {
            if(network.cfg.ip_mode == IpMode_DHCP && !dhcp_running)
                dhcp_running = dhcp_start(netif_default) == ERR_OK;
        } else if(network.cfg.ip_mode == IpMode_DHCP && network.status.ip_aquired) {
            changed.ip_aquired = On;
            network.status.ip_aquired = Off;
        }

        status_event_publish(changed);

        if(network.status.link_up && network.cfg.ip_mode == IpMode_Static)
            netif_status_callback(netif);
    }
}

static void grbl_enet_poll (void *data)
{
    static uint32_t ms = 0;

    enet_proc_input();
    sys_check_timeouts();

    if(network.status.link_up) switch(++ms) {
#if TELNET_ENABLE
        case 1:
            if(network.services.telnet)
                telnetd_poll();
            break;
#endif
#if WEBSOCKET_ENABLE
        case 2:
            if(network.services.websocket)
                websocketd_poll();
            break;
#endif
        case 3:
            ms = 0;
#if FTP_ENABLE
            if(network.services.ftp)
                ftpd_poll();
#endif
#if MODBUS_ENABLE & MODBUS_TCP_ENABLED
            modbus_tcp_client_poll();
#endif
    }
}

static void link_check (void *data)
{
    enet_poll();

    task_add_delayed(link_check, NULL, LINK_CHECK_INTERVAL);
}

FLASHMEM bool grbl_enet_start (void)
{
    if(nvs_address != 0) {

        memcpy(&network.cfg, &ethernet, sizeof(network_settings_t));

        if(network.cfg.ip_mode == IpMode_Static)
            enet_init((ip_addr_t *)&network.cfg.ip, (ip_addr_t *)&network.cfg.mask, (ip_addr_t *)&network.cfg.gateway);
        else
            enet_init(NULL, NULL, NULL);

        netif_set_status_callback(netif_default, netif_status_callback);
        netif_set_link_callback(netif_default, link_status_callback);

        netif_set_up(netif_default);
        netif_index_to_name(1, network.if_name);
#if LWIP_NETIF_HOSTNAME
        netif_set_hostname(netif_default, network.cfg.hostname);
#endif

        network.status.interface_up = On;
        status_event_publish((network_flags_t){ .interface_up = On });

#if SNTP_ENABLE
            networking_start_sntp(&network.cfg);
#endif

#if MDNS_ENABLE || SSDP_ENABLE || LWIP_IGMP

        if(network.cfg.services.mdns || network.cfg.services.ssdp) {
//TODO: add multicast filtering?
            netif_default->flags |= NETIF_FLAG_IGMP;
        }

#endif

        task_add_systick(grbl_enet_poll, NULL);
        task_add_delayed(link_check, NULL, LINK_CHECK_INTERVAL);
    }

    return nvs_address != 0;
}

static inline void set_addr (char *ip, ip4_addr_t *addr)
{
    memcpy(ip, addr, sizeof(ip4_addr_t));
}

static void ethernet_settings_load (void);
static void ethernet_settings_restore (void);
static status_code_t ethernet_set_ip (setting_id_t setting, char *value);
static char *ethernet_get_ip (setting_id_t setting);
static status_code_t ethernet_set_services (setting_id_t setting, uint_fast16_t int_value);
static uint32_t ethernet_get_services (setting_id_t id);

PROGMEM static const setting_group_detail_t ethernet_groups [] = {
    { Group_Root, Group_Networking, "Networking" }
};

PROGMEM static const setting_detail_t ethernet_settings[] = {
    { Setting_NetworkServices, Group_Networking, "Network Services", NULL, Format_Bitfield, netservices, NULL, NULL, Setting_NonCoreFn, ethernet_set_services, ethernet_get_services, NULL, { .reboot_required = On } },
    { Setting_Hostname, Group_Networking, "Hostname", NULL, Format_String, "x(64)", NULL, "64", Setting_NonCore, ethernet.hostname, NULL, NULL, { .reboot_required = On } },
    { Setting_IpMode, Group_Networking, "IP Mode", NULL, Format_RadioButtons, "Static,DHCP,AutoIP", NULL, NULL, Setting_NonCore, &ethernet.ip_mode, NULL, NULL, { .reboot_required = On } },
    { Setting_IpAddress, Group_Networking, "IP Address", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, ethernet_set_ip, ethernet_get_ip, NULL, { .reboot_required = On } },
    { Setting_Gateway, Group_Networking, "Gateway", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, ethernet_set_ip, ethernet_get_ip, NULL, { .reboot_required = On } },
    { Setting_NetMask, Group_Networking, "Netmask", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, ethernet_set_ip, ethernet_get_ip, NULL, { .reboot_required = On } },
    { Setting_TelnetPort, Group_Networking, "Telnet port", NULL, Format_Int16, "####0", "1", "65535", Setting_NonCore, &ethernet.telnet_port, NULL, NULL, { .reboot_required = On } },
#if FTP_ENABLE
    { Setting_FtpPort, Group_Networking, "FTP port", NULL, Format_Int16, "####0", "1", "65535", Setting_NonCore, &ethernet.ftp_port, NULL, NULL, { .reboot_required = On } },
#endif
#if HTTP_ENABLE
    { Setting_HttpPort, Group_Networking, "HTTP port", NULL, Format_Int16, "####0", "1", "65535", Setting_NonCore, &ethernet.http_port, NULL, NULL, { .reboot_required = On } },
#endif
    { Setting_WebSocketPort, Group_Networking, "Websocket port", NULL, Format_Int16, "####0", "1", "65535", Setting_NonCore, &ethernet.websocket_port, NULL, NULL, { .reboot_required = On } },
#if SNTP_ENABLE
    { Setting_NTPServerURI, Group_Networking, "NTP server 1", NULL, Format_String, "x(64)", NULL, "64", Setting_NonCore, ethernet.ntp_server[0], NULL, NULL, { .reboot_required = On } },
#if SNTP_MAX_SERVERS > 1
    { Setting_NTPServerURI_2, Group_Networking, "NTP server 2", NULL, Format_String, "x(64)", NULL, "64", Setting_NonCore, ethernet.ntp_server[1], NULL, NULL, { .reboot_required = On } },
#endif
#if SNTP_MAX_SERVERS > 2
    { Setting_NTPServerURI_3, Group_Networking, "NTP server 3", NULL, Format_String, "x(64)", NULL, "64", Setting_NonCore, ethernet.ntp_server[2], NULL, NULL, { .reboot_required = On } },
#endif
#endif
#if MQTT_ENABLE
    { Setting_MQTTBrokerIpAddress, Group_Networking, "MQTT broker IP Address", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, ethernet_set_ip, ethernet_get_ip, NULL, { .reboot_required = On } },
    { Setting_MQTTBrokerPort, Group_Networking, "MQTT broker port", NULL, Format_Int16, "####0", "1", "65535", Setting_NonCore, &ethernet.mqtt.port, NULL, NULL, { .reboot_required = On } },
    { Setting_MQTTBrokerUserName, Group_Networking, "MQTT broker username", NULL, Format_String, "x(32)", NULL, "32", Setting_NonCore, &ethernet.mqtt.user, NULL, NULL, { .allow_null = On } },
    { Setting_MQTTBrokerPassword, Group_Networking, "MQTT broker password", NULL, Format_Password, "x(32)", NULL, "32", Setting_NonCore, &ethernet.mqtt.password, NULL, NULL, { .allow_null = On } },
#endif
};

PROGMEM static const setting_descr_t ethernet_settings_descr[] = {
    { Setting_NetworkServices, "Network services to enable. Consult driver documentation for availability." },
    { Setting_Hostname, "Network hostname." },
    { Setting_IpMode, "IP Mode." },
    { Setting_IpAddress, "Static IP address." },
    { Setting_Gateway, "Static gateway address." },
    { Setting_NetMask, "Static netmask." },
    { Setting_TelnetPort, "(Raw) Telnet port number listening for incoming connections." },
#if FTP_ENABLE
    { Setting_FtpPort, "FTP port number listening for incoming connections." },
#endif
#if HTTP_ENABLE
    { Setting_HttpPort, "HTTP port number listening for incoming connections." },
#endif
    { Setting_WebSocketPort, "Websocket port number listening for incoming connections."
                             "\\n\\nNOTE: WebUI requires this to be HTTP port number + 1."
    },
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

FLASHMEM static void ethernet_settings_save (void)
{
    hal.nvs.memcpy_to_nvs(nvs_address, (uint8_t *)&ethernet, sizeof(network_settings_t), true);
}

FLASHMEM static status_code_t ethernet_set_ip (setting_id_t setting, char *value)
{
    ip_addr_t addr;

    if(ip4addr_aton(value, &addr) != 1)
        return Status_InvalidStatement;

    status_code_t status = Status_OK;

    switch(setting) {

        case Setting_IpAddress:
            set_addr(ethernet.ip, &addr);
            break;

        case Setting_Gateway:
            set_addr(ethernet.gateway, &addr);
            break;

        case Setting_NetMask:
            set_addr(ethernet.mask, &addr);
            break;

#if MQTT_ENABLE
        case Setting_MQTTBrokerIpAddress:
            set_addr(ethernet.mqtt.ip, &addr);
            break;
#endif

        default:
            status = Status_Unhandled;
            break;

    }

    return status;
}

FLASHMEM static char *ethernet_get_ip (setting_id_t setting)
{
    static char ip[IPADDR_STRLEN_MAX];

    switch(setting) {

        case Setting_IpAddress:
            ip4addr_ntoa_r((const ip_addr_t *)&ethernet.ip, ip, IPADDR_STRLEN_MAX);
            break;

        case Setting_Gateway:
            ip4addr_ntoa_r((const ip_addr_t *)&ethernet.gateway, ip, IPADDR_STRLEN_MAX);
            break;

        case Setting_NetMask:
            ip4addr_ntoa_r((const ip_addr_t *)&ethernet.mask, ip, IPADDR_STRLEN_MAX);
            break;

#if MQTT_ENABLE
        case Setting_MQTTBrokerIpAddress:
            ip4addr_ntoa_r((const ip_addr_t *)&ethernet.mqtt.ip, ip, IPADDR_STRLEN_MAX);
            break;
#endif

        default:
            *ip = '\0';
            break;
    }

    return ip;
}

FLASHMEM static status_code_t ethernet_set_services (setting_id_t setting, uint_fast16_t int_value)
{
    ethernet.services.mask = int_value & allowed_services.mask;

    return Status_OK;
}

FLASHMEM static uint32_t ethernet_get_services (setting_id_t id)
{
    return (uint32_t)ethernet.services.mask;
}

FLASHMEM void ethernet_settings_restore (void)
{
    memset(&ethernet, 0, sizeof(network_settings_t));

    strcpy(ethernet.hostname, NETWORK_HOSTNAME);

    ip4_addr_t addr;

    ethernet.ip_mode = (ip_mode_t)NETWORK_IPMODE;

    if(ip4addr_aton(NETWORK_IP, &addr) == 1)
        set_addr(ethernet.ip, &addr);

    if(ip4addr_aton(NETWORK_GATEWAY, &addr) == 1)
        set_addr(ethernet.gateway, &addr);

#if NETWORK_IPMODE == 0
    if(ip4addr_aton(NETWORK_MASK, &addr) == 1)
        set_addr(ethernet.mask, &addr);
#else
    if(ip4addr_aton("255.255.255.0", &addr) == 1)
        set_addr(ethernet.mask, &addr);
#endif

    ethernet.telnet_port = NETWORK_TELNET_PORT;
    ethernet.ftp_port = NETWORK_FTP_PORT;
    ethernet.http_port = NETWORK_HTTP_PORT;
    ethernet.websocket_port = NETWORK_WEBSOCKET_PORT;
    ethernet.services.mask = allowed_services.mask;

#if SNTP_ENABLE
    strcpy(ethernet.ntp_server[0], SNTP_SERVER_ADDR0);
#if SNTP_MAX_SERVERS > 1
    strcpy(ethernet.ntp_server[1], SNTP_SERVER_ADDR1);
#endif
#if SNTP_MAX_SERVERS > 2
    strcpy(ethernet.ntp_server[2], SNTP_SERVER_ADDR2);
#endif
#endif

#if MQTT_ENABLE

    ethernet.mqtt.port = NETWORK_MQTT_PORT;

  #ifdef MQTT_IP_ADDRESS
    if(ip4addr_aton(MQTT_IP_ADDRESS, &addr) == 1)
        set_addr(ethernet.mqtt.ip, &addr);
  #endif

 #ifdef MQTT_USERNAME
    strcpy(ethernet.mqtt.user, MQTT_USERNAME);
 #endif
 #ifdef MQTT_PASSWORD
    strcpy(ethernet.mqtt.password, MQTT_PASSWORD);
 #endif

#endif

    hal.nvs.memcpy_to_nvs(nvs_address, (uint8_t *)&ethernet, sizeof(network_settings_t), true);
}

FLASHMEM static void ethernet_settings_load (void)
{
    if(hal.nvs.memcpy_from_nvs((uint8_t *)&ethernet, nvs_address, sizeof(network_settings_t), true) != NVS_TransferResult_OK)
        ethernet_settings_restore();

    ethernet.services.mask &= allowed_services.mask;
}

FLASHMEM bool grbl_enet_init (network_settings_t *settings)
{
    static setting_details_t setting_details = {
        .groups = ethernet_groups,
        .n_groups = sizeof(ethernet_groups) / sizeof(setting_group_detail_t),
        .settings = ethernet_settings,
        .n_settings = sizeof(ethernet_settings) / sizeof(setting_detail_t),
        .descriptions = ethernet_settings_descr,
        .n_descriptions = sizeof(ethernet_settings_descr) / sizeof(setting_descr_t),
        .save = ethernet_settings_save,
        .load = ethernet_settings_load,
        .restore = ethernet_settings_restore
    };

    if((nvs_address = nvs_alloc(sizeof(network_settings_t)))) {

        networking_init();

#if MQTT_ENABLE
        on_client_connected = mqtt_events.on_client_connected;
        mqtt_events.on_client_connected = mqtt_connection_changed;
#endif

#if MODBUS_ENABLE & MODBUS_TCP_ENABLED
        modbus_tcp_client_init ();
#endif

        settings_register(&setting_details);

        networking.get_info = get_info;
        allowed_services.mask = networking_get_services_list((char *)netservices).mask;
    }

    return nvs_address != 0;
}

#endif
