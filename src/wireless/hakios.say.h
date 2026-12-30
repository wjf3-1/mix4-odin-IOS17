/* The Wi-Fi log's two kinds of line (sweet_wifi.c): both go to the kernel log here. */
#ifndef _HAKIOS_SAY_H_
#define _HAKIOS_SAY_H_
int hakios_wifi_say(const char *format, ...) __printflike(1, 2);      /* a line of the Wi-Fi log */
int hakios_wifi_tell(const char *format, ...) __printflike(1, 2);     /* ... one always said */
#endif
