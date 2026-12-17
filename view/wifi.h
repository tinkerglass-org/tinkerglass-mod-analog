// SPDX-License-Identifier: AGPL-3.0-or-later
/* wifi.c: the Network mod's hotspot on 2.4 GHz while analog is on; 5 GHz Wi-Fi in the goggles interferes with the
 * 5.8 GHz picture. Only its hotspot_5g setting changes, and only while the hotspot is up. */
#ifndef ANALOG_WIFI_H
#define ANALOG_WIFI_H

/* Once a second. on: the wifi_24 setting; off puts the setting back */
void wifi_calm(int on);
void wifi_back(void);
#endif
