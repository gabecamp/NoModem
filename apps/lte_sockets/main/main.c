/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* lte_sockets: LTE brought up like the Wi-Fi station example, then plain BSD sockets: getaddrinfo, a UDP and a
 * TCP DNS lookup, and UDP again after a link loss. Guide: docs/sockets.md. */
#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"

#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"

#include "lab_shell.h"
#include "ui_lcd.h"
#include "lte_netif.h"
#include "sdr_os.h"

/* The lab's USB console (end of this file, not LTE API): starts its task (core 0, low priority): `version`,
 * `reset`, `softsim load|status|clear`. ESP_LOG goes through the same writer from here on. */
void lab_console_start(void);

#define HOST	   "example.com"
#define TRIES	   3
#define IP_WAIT_MS   120000 /* for an address: a few sign-ins */
#define LINK_WAIT_MS 90000  /* for a link to end by itself (60 s at the latest) */
#define IO_WAIT_S    10	    /* for one answer */

static const char *TAG = "lte_sockets";

static EventGroupHandle_t events;
#define GOT_IP_BIT  BIT0 /* the link has an address now */
#define STOPPED_BIT BIT1 /* the library is at rest */
#define LOST_IP_BIT BIT2 /* a link that had an address has ended (stays set) */

static volatile unsigned addresses; /* "got ip" events so far */
static volatile unsigned losses;    /* "lost ip" events so far */
static esp_ip4_addr_t first_ip, last_ip;

static uint32_t now_ms(void)
{
	return (uint32_t)pdTICKS_TO_MS(xTaskGetTickCount());
}

/* ---- the status screen (components/ui_lcd): numbers the events leave here, drawn by the screen's own low-priority task ---- */
enum { S_WAIT_SIM, S_SEARCH, S_SYNC, S_ATTACH, S_UP, S_LOST, S_STOP };
static volatile int st = S_WAIT_SIM;
static volatile unsigned tries, fails_in_row, ui_reconnects;
static volatile uint32_t ip_addr, dns_addr, up_since_ms;
static char last_err[48];
static const char *const st_name[] = {"NO SIM", "SEARCH", "SYNC", "ATTACH", "ATTACHED", "LOST", "STOPPED"};
static const int st_col[] = {UIC_MAG, UIC_ORG, UIC_ORG, UIC_ORG, UIC_TEAL, UIC_MAG, UIC_DIM};

static void ui_err(const char *s) { snprintf(last_err, sizeof(last_err), "%s", s); }

static void ui_led(void)
{
	static const uint8_t c[][3] = {{20, 0, 0}, {20, 8, 0}, {20, 8, 0}, {20, 8, 0}, {0, 20, 0}, {20, 0, 10}, {2, 2, 2}};
	ui_lcd_led(c[st][0], c[st][1], c[st][2]);
}

static void ui_build(int view)
{
	struct ui_line *l;
	struct lte_netif_stats ns;
	lte_netif_stats(&ns);
	const uint32_t up = now_ms() / 1000;
	char a[16], b[16];
	snprintf(a, sizeof(a), IPSTR, IP2STR((const esp_ip4_addr_t *)&ip_addr));
	snprintf(b, sizeof(b), IPSTR, IP2STR((const esp_ip4_addr_t *)&dns_addr));
	ui_led();
	if (view == 0) {
		l = ui_row(3);
		ui_text(l, 0, UIC_ORG, "NOMODEM");
		l = ui_row(3);
		ui_text(l, 0, st_col[st], "%s", st_name[st]);
		l = ui_row(2);
		ui_text(l, 0, UIC_TXT, "cell PCI %d", CONFIG_LTE_CELL_PCI);
		ui_text(l, -1, UIC_TXT, "%d MHz", CONFIG_LTE_CELL_DL_MHZ);
		l = ui_row(2);
		ui_text(l, 0, UIC_TEAL, "%s", st == S_UP ? a : "no address");
		l = ui_row(2);
		ui_text(l, 0, UIC_DIM, "try %u  fails %u", tries, fails_in_row);
		l = ui_row(2);
		ui_text(l, 0, UIC_DIM, "up %02u:%02u:%02u", (unsigned)(up / 3600), (unsigned)(up / 60 % 60), (unsigned)(up % 60));
		ui_text(l, -1, UIC_DIM, "1/3");
	} else if (view == 1) {
		l = ui_row(2);
		ui_text(l, 0, UIC_ORG, "NETWORK");
		ui_text(l, -1, UIC_DIM, "2/3");
		l = ui_row(2);
		ui_text(l, 0, UIC_DIM, "ip");
		ui_text(l, 4, UIC_TXT, "%s", st == S_UP ? a : "-");
		l = ui_row(2);
		ui_text(l, 0, UIC_DIM, "dns");
		ui_text(l, 4, UIC_TXT, "%s", dns_addr ? b : "-");
		l = ui_row(2);
		ui_text(l, 0, UIC_DIM, "pkts up");
		ui_text(l, 9, UIC_TEAL, "%u", (unsigned)ns.ul);
		l = ui_row(2);
		ui_text(l, 0, UIC_DIM, "pkts dn");
		ui_text(l, 9, UIC_TEAL, "%u", (unsigned)ns.dl);
		l = ui_row(2);
		ui_text(l, 0, UIC_DIM, "drop");
		ui_text(l, 9, UIC_MAG, "%u/%u", (unsigned)ns.ul_drop, (unsigned)ns.dl_drop);
		l = ui_row(2);
		ui_text(l, 0, UIC_DIM, "reconnects %u", ui_reconnects);
	} else {
		l = ui_row(2);
		ui_text(l, 0, UIC_ORG, "SYSTEM");
		ui_text(l, -1, UIC_DIM, "3/3");
		l = ui_row(2);
		ui_text(l, 0, UIC_DIM, "sign-ins %u", (unsigned)ns.links);
		l = ui_row(2);
		ui_text(l, 0, UIC_DIM, "with ip %u  silent %u", (unsigned)ns.bearers, (unsigned)ns.silent);
		l = ui_row(2);
		ui_text(l, 0, UIC_DIM, "free heap %uk", (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024));
		l = ui_row(2);
		ui_text(l, 0, last_err[0] ? UIC_MAG : UIC_DIM, "%s", last_err[0] ? "last error:" : "no errors");
		if (last_err[0]) {
			l = ui_row(2);
			ui_text(l, 0, UIC_MAG, "%.*s", ui_cols(l), last_err);
			if (strlen(last_err) > (size_t)ui_cols(l)) {
				l = ui_row(2);
				ui_text(l, 0, UIC_MAG, "%.*s", ui_cols(l), last_err + ui_cols(l));
			}
		}
	}
}

static const struct ui_app ui_app = {.nviews = 3, .build = ui_build};

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
	(void)arg;
	if (base == IP_EVENT && id == IP_EVENT_PPP_GOT_IP) {
		const ip_event_got_ip_t *event = data;
		last_ip = event->ip_info.ip;
		if (addresses++ == 0) first_ip = last_ip;
		ESP_LOGI(TAG, "got ip: " IPSTR " (address %u)", IP2STR(&last_ip), addresses);
		xEventGroupSetBits(events, GOT_IP_BIT);
	} else if (base == IP_EVENT && id == IP_EVENT_PPP_LOST_IP) {
		xEventGroupClearBits(events, GOT_IP_BIT);
		xEventGroupSetBits(events, LOST_IP_BIT);
		losses++;
		ESP_LOGI(TAG, "lost ip");
	} else if (base == LTE_EVENT && id == LTE_EVENT_STARTED) {
		st = S_SEARCH;
		ESP_LOGI(TAG, "LTE started: the radio is up");
	} else if (base == LTE_EVENT && id == LTE_EVENT_CONNECTING) {
		const struct lte_event_connecting *event = data;
		tries = event->attempt, fails_in_row = event->fails, st = S_ATTACH;
		ESP_LOGI(TAG, "signing in (try %u, %u failed in a row)", (unsigned)event->attempt, (unsigned)event->fails);
	} else if (base == LTE_EVENT && id == LTE_EVENT_CONNECTED) {
		const struct lte_event_connected *event = data;
		ip_addr = event->ip.addr, dns_addr = event->dns.addr, st = S_UP, fails_in_row = 0;
		ESP_LOGI(TAG, "LTE connected: address " IPSTR ", DNS server " IPSTR, IP2STR(&event->ip), IP2STR(&event->dns));
	} else if (base == LTE_EVENT && id == LTE_EVENT_DISCONNECTED) {
		const struct lte_event_disconnected *event = data;
		st = event->retry ? S_LOST : S_STOP;
		if (event->had_ip) ui_reconnects++;
		if (event->reason != LTE_UE_OK) ui_err(lte_ue_err_text(event->reason));
		char next[32] = "no new sign-in";
		if (event->retry) snprintf(next, sizeof(next), "next sign-in in %u ms", (unsigned)event->retry_in_ms);
		ESP_LOGI(TAG, "%s: %s (stage %d, %u in a row without an address); %s",
			 event->had_ip ? "link ended" :
			 event->reason == LTE_UE_ERR_PREAMBLE_MADE ? "sign-in paused" : "sign-in failed",
			 lte_ue_err_text(event->reason), (int)event->stage,
			 (unsigned)event->fails, next);
	} else if (base == LTE_EVENT && id == LTE_EVENT_STOPPED) {
		xEventGroupClearBits(events, GOT_IP_BIT);
		xEventGroupSetBits(events, STOPPED_BIT);
		st = S_STOP;
		ESP_LOGI(TAG, "LTE stopped");
	}
}


/* true once the link has an address; false when the library stopped or none came in IP_WAIT_MS. */
static bool wait_for_ip(void)
{
	const EventBits_t bits = xEventGroupWaitBits(events, GOT_IP_BIT | STOPPED_BIT, pdFALSE, pdFALSE,
						     pdMS_TO_TICKS(IP_WAIT_MS));
	return (bits & GOT_IP_BIT) && !(bits & STOPPED_BIT);
}

/* A DNS lookup of HOST's IPv4 address (29 bytes for example.com). */
static size_t dns_query(uint8_t *out, uint16_t id)
{
	const uint8_t head[12] = {(uint8_t)(id >> 8), (uint8_t)id, 0x01, 0x00, 0x00, 0x01};
	memcpy(out, head, sizeof(head));
	size_t size = sizeof(head);
	for (const char *p = HOST; *p;) {
		const size_t label = strcspn(p, ".");
		out[size++] = (uint8_t)label;
		memcpy(out + size, p, label);
		size += label;
		p += label + (p[label] == '.');
	}
	const uint8_t tail[5] = {0, 0, 1, 0, 1};
	memcpy(out + size, tail, sizeof(tail));
	return size + sizeof(tail);
}

/* The DNS server the network gave (port 53), as a socket address. */
static bool dns_server(esp_netif_t *lte, struct sockaddr_in *to)
{
	esp_netif_dns_info_t dns;
	if (esp_netif_get_dns_info(lte, ESP_NETIF_DNS_MAIN, &dns) != ESP_OK || dns.ip.u_addr.ip4.addr == 0) {
		return false;
	}
	*to = (struct sockaddr_in){.sin_family = AF_INET, .sin_port = htons(53)};
	to->sin_addr.s_addr = dns.ip.u_addr.ip4.addr;
	return true;
}

static void set_timeouts(int s)
{
	const struct timeval wait = {.tv_sec = IO_WAIT_S};
	(void)setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &wait, sizeof(wait));
	(void)setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &wait, sizeof(wait));
}

/* 1. The name lookup. */
static bool try_lookup(esp_netif_t *lte)
{
	(void)lte;
	const struct addrinfo hints = {.ai_family = AF_INET, .ai_socktype = SOCK_DGRAM};
	struct addrinfo *res = NULL;
	const int err = getaddrinfo(HOST, NULL, &hints, &res);
	if (err != 0 || res == NULL) {
		ESP_LOGW(TAG, "getaddrinfo(%s) failed (%d)", HOST, err);
		return false;
	}
	const struct sockaddr_in *addr = (const struct sockaddr_in *)res->ai_addr;
	ESP_LOGI(TAG, "getaddrinfo(%s): %s", HOST, inet_ntoa(addr->sin_addr));
	freeaddrinfo(res);
	return true;
}

/* 2. One UDP datagram out, one back. */
static bool try_udp(esp_netif_t *lte)
{
	struct sockaddr_in to;
	if (!dns_server(lte, &to)) return false;
	const int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
	if (s < 0) {
		ESP_LOGW(TAG, "udp: socket failed (errno %d)", errno);
		return false;
	}
	set_timeouts(s);
	uint8_t tx[64], rx[512];
	const size_t size = dns_query(tx, 0x4c54);
	bool ok = false;
	if (sendto(s, tx, size, 0, (const struct sockaddr *)&to, sizeof(to)) != (ssize_t)size) {
		ESP_LOGW(TAG, "udp: sendto failed (errno %d)", errno);
	} else {
		const int n = recvfrom(s, rx, sizeof(rx), 0, NULL, NULL);
		ok = n >= 12 && rx[0] == tx[0] && rx[1] == tx[1];
		if (ok) {
			ESP_LOGI(TAG, "udp: sent %u bytes to %s:53, got %d bytes back", (unsigned)size, inet_ntoa(to.sin_addr),
				 n);
		} else {
			ESP_LOGW(TAG, "udp: no answer (recvfrom %d, errno %d)", n, errno);
		}
	}
	close(s);
	return ok;
}

/* 3. One small TCP exchange: connect, send, read the whole answer, close. */
static bool try_tcp(esp_netif_t *lte)
{
	struct sockaddr_in to;
	if (!dns_server(lte, &to)) return false;
	const int s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
	if (s < 0) {
		ESP_LOGW(TAG, "tcp: socket failed (errno %d)", errno);
		return false;
	}
	set_timeouts(s);
	bool ok = false;
	uint8_t tx[66], rx[512];
	const size_t size = dns_query(tx + 2, 0x4c55);	/* over TCP a lookup starts with its length */
	tx[0] = 0;
	tx[1] = (uint8_t)size;
	if (connect(s, (const struct sockaddr *)&to, sizeof(to)) != 0) {	/* lwIP gives up after about 18 s */
		ESP_LOGW(TAG, "tcp: connect failed (errno %d)", errno);
	} else if (send(s, tx, size + 2, 0) != (ssize_t)(size + 2)) {
		ESP_LOGW(TAG, "tcp: send failed (errno %d)", errno);
	} else {
		size_t got = 0, want = 2;
		while (got < want && got < sizeof(rx)) {
			const int n = recv(s, rx + got, sizeof(rx) - got, 0);
			if (n <= 0) break;	/* closed, lost, or IO_WAIT_S without data */
			got += (size_t)n;
			if (got >= 2) want = 2U + ((size_t)rx[0] << 8 | rx[1]);
		}
		ok = got >= 2 && got >= want;
		if (ok) {
			ESP_LOGI(TAG, "tcp: connected to %s:53, sent %u bytes, got %u bytes back", inet_ntoa(to.sin_addr),
				 (unsigned)(size + 2), (unsigned)got);
		} else {
			ESP_LOGW(TAG, "tcp: answer not complete (%u of %u bytes, errno %d)", (unsigned)got, (unsigned)want,
				 errno);
		}
	}
	close(s);
	return ok;
}

/* One exchange, up to TRIES times, each on a link with an address; a try cut short by the link's end is
 * repeated on the next link. One line with its time and the heap. */
static bool run(const char *name, esp_netif_t *lte, bool (*try_once)(esp_netif_t *lte))
{
	const uint32_t t0 = now_ms();
	bool ok = false;
	for (int i = 1, again = TRIES; i <= TRIES && !ok; i++) {
		if (!wait_for_ip()) {
			ESP_LOGW(TAG, "%s: no address", name);
			break;
		}
		const unsigned before = losses;
		ok = try_once(lte);
		if (ok) break;
		if (losses != before && again-- > 0) {
			ESP_LOGI(TAG, "%s: the link ended during try %d; again on the next link", name, i);
			i--;
		} else {
			ESP_LOGI(TAG, "%s: try %d of %d failed", name, i, TRIES);
		}
	}
	ESP_LOGI(TAG, "step %s: %s after %u ms; lowest free heap so far %u bytes", name, ok ? "OK" : "FAIL",
		 (unsigned)(now_ms() - t0), (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
	return ok;
}

/* 4. Wait for the link to end (<= 60 s) and the next address; a new socket then works. Old UDP sockets stay
 * usable, TCP connections are gone. */
static bool run_after_link_loss(esp_netif_t *lte)
{
	if (addresses > 1) {
		ESP_LOGI(TAG, "a link already ended during the steps above; this is address %u", addresses);
	} else {
		const uint32_t t0 = now_ms();
		ESP_LOGI(TAG, "waiting for the link to end and for the next address");
		const EventBits_t bits = xEventGroupWaitBits(events, LOST_IP_BIT | STOPPED_BIT, pdFALSE, pdFALSE,
							     pdMS_TO_TICKS(LINK_WAIT_MS));
		if (!(bits & LOST_IP_BIT)) {
			ESP_LOGW(TAG, "after link loss: the link did not end in %d s", LINK_WAIT_MS / 1000);
			return false;
		}
		const uint32_t lost = now_ms();
		if (!wait_for_ip()) {
			ESP_LOGW(TAG, "after link loss: no new address");
			return false;
		}
		ESP_LOGI(TAG, "the link ended after %u ms, the next address came %u ms later", (unsigned)(lost - t0),
			 (unsigned)(now_ms() - lost));
	}
	ESP_LOGI(TAG, "address now " IPSTR ", the first was " IPSTR " (%s)", IP2STR(&last_ip), IP2STR(&first_ip),
		 last_ip.addr == first_ip.addr ? "the same" : "another one");
	return run("udp on a new socket after the link loss", lte, try_udp);
}

void app_main(void)
{
	events = xEventGroupCreate();
	ESP_ERROR_CHECK(esp_netif_init());
	ESP_ERROR_CHECK(esp_event_loop_create_default());

	const struct lte_netif_config config = LTE_NETIF_CONFIG_DEFAULT();
	esp_netif_t *lte = lte_netif_create(&config);
	if (lte == NULL) {
		ESP_LOGE(TAG, "no memory for the LTE interface");
		return;
	}
	ESP_ERROR_CHECK(esp_event_handler_instance_register(LTE_EVENT, ESP_EVENT_ANY_ID, on_event, NULL, NULL));
	ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_PPP_GOT_IP, on_event, NULL, NULL));
	ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_PPP_LOST_IP, on_event, NULL, NULL));

	/* The SIM: the lab sends it over USB after every reset; a product calls lte_netif_set_sim(&sim) here. */
	lab_console_start();
	(void)ui_lcd_start(&ui_app);
	if (!lte_netif_has_sim()) ESP_LOGI(TAG, "waiting for the SIM (scripts/load_sim.py)");
	while (!lte_netif_has_sim()) vTaskDelay(pdMS_TO_TICKS(200));

	st = S_SEARCH;
	uint32_t t0 = now_ms();
	const esp_err_t err = lte_netif_start(lte);
	if (err != ESP_OK) {
		ESP_LOGE(TAG, "lte_netif_start failed: %s", esp_err_to_name(err));
		return;
	}
	ESP_LOGI(TAG, "lte_netif_start returned after %u ms", (unsigned)(now_ms() - t0));
	const bool ip = wait_for_ip();
	ESP_LOGI(TAG, "step address: %s after %u ms", ip ? "OK" : "FAIL", (unsigned)(now_ms() - t0));

	const bool lookup = run("lookup", lte, try_lookup);
	const bool udp = run("udp", lte, try_udp);
	const bool tcp = run("tcp", lte, try_tcp);
	const bool again = run_after_link_loss(lte);

	t0 = now_ms();
	lte_netif_stop(lte);
	const bool stopped = xEventGroupWaitBits(events, STOPPED_BIT, pdFALSE, pdFALSE, pdMS_TO_TICKS(30000)) & STOPPED_BIT;
	ESP_LOGI(TAG, "lte_netif_stop: %s after %u ms", stopped ? "stopped" : "NOT stopped", (unsigned)(now_ms() - t0));
	struct lte_netif_stats stats;
	lte_netif_stats(&stats);
	ESP_LOGI(TAG, "done: lookup %s, udp %s, tcp %s, after link loss %s", lookup ? "OK" : "FAIL", udp ? "OK" : "FAIL",
		 tcp ? "OK" : "FAIL", again ? "OK" : "FAIL");
	ESP_LOGI(TAG, "sign-ins %u, with an address %u (given up as silent %u), packets up %u down %u, dropped up %u down %u",
		 (unsigned)stats.links, (unsigned)stats.bearers, (unsigned)stats.silent, (unsigned)stats.ul,
		 (unsigned)stats.dl, (unsigned)stats.ul_drop, (unsigned)stats.dl_drop);
	ESP_LOGI(TAG, "internal heap: free %u, lowest %u bytes", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
		 (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
}

/* ---- The lab's USB console for the sockets example (not LTE API): version, reset, softsim load <n> | status |
 * clear (apps/lab_shell.c). A product loads its SIM with lte_netif_set_sim and needs none of this. ---- */

static int sim_install(const char *hex, size_t len)
{
	return lte_netif_set_sim_profile(hex, len) == ESP_OK ? 0 : -1;
}

static const char *sim_clear(void)
{
	return lte_netif_set_sim(NULL) == ESP_OK ? "SoftSIM profile empty" : "SoftSIM busy: the LTE library runs";
}

static bool no_more(char **w, int n)
{
	return n > 0 && !strcmp(w[0], "ui") && ui_lcd_cmd(w, n);
}

static const struct lab_shell shell = {
	.stamp = LTE_BUILD_STAMP,	/* commit and dirty-diff hash (main/CMakeLists.txt) */
	.sim_install = sim_install, .sim_loaded = lte_netif_has_sim, .sim_clear = sim_clear, .run = no_more,
};

static void console_task(void *arg)
{
	(void)arg;
	lab_shell_run(&shell);
}

void lab_console_start(void)
{
	sdr_os_init();
	/* IDF's log lines through the console's writer: whole lines. */
	esp_log_set_vprintf(sdr_console_vprintf);
	if (xTaskCreatePinnedToCore(console_task, "console", 4096, NULL, 2, NULL, 0) != pdPASS) {
		sdr_console_printf("lte_sockets: no memory for the console task\n");
	}
}
