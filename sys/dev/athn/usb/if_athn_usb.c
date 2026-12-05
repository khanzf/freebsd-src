/*	$OpenBSD: if_athn_usb.c,v 1.63 2021/11/22 10:17:14 mglocker Exp $	*/

/*-
 * Copyright (c) 2022 Farhan Khan <khanzf@gmail.com>
 * Copyright (c) 2011 Damien Bergamini <damien.bergamini@free.fr>
 * Copyright (c) 2018 Stefan Sperling <stsp@openbsd.org>
 *
 * Permission to use, copy, modify, and distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

/*
 * USB front-end for Atheros AR9271 and AR7010 chipsets.
 */

#pragma clang diagnostic ignored "-Wunused-but-set-variable"


#include <sys/cdefs.h>
__FBSDID("$FreeBSD$");

#include <sys/param.h>
#include <sys/sbuf.h>
#include <sys/sysctl.h>
#include <sys/lock.h>
#include <sys/mutex.h>
#include <sys/mbuf.h>
#include <sys/kernel.h>
#include <sys/socket.h>
#include <sys/systm.h>
#include <sys/malloc.h>
#include <sys/module.h>
#include <sys/bus.h>
#include <sys/endian.h>
#include <sys/linker.h>
#include <sys/kdb.h>
#include <sys/firmware.h>

#include <net/if.h>
#include <net/if_var.h>
#include <net/if_private.h>
#include <net/ethernet.h>
#include <net/if_media.h>
#include <net/bpf.h>

#include <net80211/ieee80211_var.h>

#include <dev/usb/usb.h>
#include <dev/usb/usbdi.h>
#include <dev/usb/usb_core.h>
#include <dev/usb/usb_busdma.h>
#include <dev/usb/usb_transfer.h>
#include <dev/usb/usb_device.h>
#include "usbdevs.h"

#include <dev/athn/athnreg.h>
#include <dev/athn/ic/ar5008reg.h>
#include <dev/athn/athnvar.h>

#define ECDA_NUM_AC 4
#include <dev/athn/usb/if_athn_usb.h>


// Debug for printing the stack
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/stack.h>
//////////////////////

MALLOC_DEFINE(M_ATHN_USB, "athn_usb", "athn usb private state");

#if 0
static const struct athn_usb_type {
	struct usb_devno	devno;
	u_int			flags;
} athn_usb_devs[] = {
	{{ USB_VENDOR_ACCTON, USB_PRODUCT_ACCTON_AR9280 },
	   ATHN_USB_FLAG_AR7010 },
	{{ USB_VENDOR_ACTIONTEC, USB_PRODUCT_ACTIONTEC_AR9287 },
	   ATHN_USB_FLAG_AR7010 },
	{{ USB_VENDOR_ATHEROS2, USB_PRODUCT_ATHEROS2_AR9271_1 }},
	{{ USB_VENDOR_ATHEROS2, USB_PRODUCT_ATHEROS2_AR9271_2 }},
	{{ USB_VENDOR_ATHEROS2, USB_PRODUCT_ATHEROS2_AR9271_3 }},
	{{ USB_VENDOR_ATHEROS2, USB_PRODUCT_ATHEROS2_AR9280 },
	   ATHN_USB_FLAG_AR7010 },
	{{ USB_VENDOR_ATHEROS2, USB_PRODUCT_ATHEROS2_AR9287 },
	   ATHN_USB_FLAG_AR7010 },
	{{ USB_VENDOR_AZUREWAVE, USB_PRODUCT_AZUREWAVE_AR9271_1 }},
	{{ USB_VENDOR_AZUREWAVE, USB_PRODUCT_AZUREWAVE_AR9271_2 }},
	{{ USB_VENDOR_AZUREWAVE, USB_PRODUCT_AZUREWAVE_AR9271_3 }},
	{{ USB_VENDOR_AZUREWAVE, USB_PRODUCT_AZUREWAVE_AR9271_4 }},
	{{ USB_VENDOR_AZUREWAVE, USB_PRODUCT_AZUREWAVE_AR9271_5 }},
	{{ USB_VENDOR_AZUREWAVE, USB_PRODUCT_AZUREWAVE_AR9271_6 }},
	{{ USB_VENDOR_DLINK2, USB_PRODUCT_DLINK2_AR9271 }},
	{{ USB_VENDOR_LITEON, USB_PRODUCT_LITEON_AR9271 }},
	{{ USB_VENDOR_NETGEAR, USB_PRODUCT_NETGEAR_WNA1100 }},
	{{ USB_VENDOR_NETGEAR, USB_PRODUCT_NETGEAR_WNDA3200 },
	   ATHN_USB_FLAG_AR7010 },
	{{ USB_VENDOR_PANASONIC, USB_PRODUCT_PANASONIC_N5HBZ0000055 },
	   ATHN_USB_FLAG_AR7010 },
	{{ USB_VENDOR_MELCO, USB_PRODUCT_MELCO_UWABR100 },
	   ATHN_USB_FLAG_AR7010 },
	{{ USB_VENDOR_VIA, USB_PRODUCT_VIA_AR9271 }}
};
#define athn_usb_lookup(v, p)	\
	((const struct athn_usb_type *)usb_lookup(athn_usb_devs, v, p))
#endif

static int		athn_usb_match(device_t);
static int		athn_usb_attach(device_t);
int		athn_usb_detach(device_t);
static int		athn_usb_attachhook(device_t);
int		athn_usb_open_pipes(struct athn_usb_softc *, device_t);
void		athn_usb_close_pipes(struct athn_usb_softc *);
int		athn_usb_alloc_rx_list(struct athn_usb_softc *);
void		athn_usb_free_rx_list(struct athn_usb_softc *);
int		athn_usb_alloc_tx_list(struct athn_usb_softc *);
void		athn_usb_free_tx_list(struct athn_usb_softc *);
int		athn_usb_alloc_tx_cmd(struct athn_usb_softc *);
void		athn_usb_free_tx_cmd(struct athn_usb_softc *);
//void		athn_usb_task(void *);
static void	athn_cmdq_cb(void *, int);
void		athn_usb_do_async(struct athn_usb_softc *,
		    void (*)(struct athn_usb_softc *, void *), void *, int);
void		athn_usb_wait_async(struct athn_usb_softc *);
int		athn_usb_load_firmware(struct athn_usb_softc *);
int		athn_usb_htc_msg(struct athn_usb_softc *, uint16_t, void *,
		    int);
int		athn_usb_htc_setup(struct athn_usb_softc *);
int		athn_usb_htc_connect_svc(struct athn_usb_softc *, uint16_t,
		    uint8_t, uint8_t, uint8_t *);
int		athn_usb_wmi_xcmd(struct athn_usb_softc *, uint16_t, void *,
		    int, void *);
int		athn_usb_read_rom(struct athn_softc *);
uint32_t	athn_usb_read(struct athn_softc *, uint32_t);
void		athn_usb_write(struct athn_softc *, uint32_t, uint32_t);
void		athn_usb_write_barrier(struct athn_softc *);
int		athn_usb_newstate(struct ieee80211vap *, enum ieee80211_state,
		    int);
void		athn_usb_newassoc(struct ieee80211_node *, int);
void		athn_usb_newassoc_cb(struct athn_usb_softc *, void *);
struct ieee80211_node *athn_usb_node_alloc(struct ieee80211vap *, const uint8_t mac[IEEE80211_ADDR_LEN]);
void		athn_usb_count_active_sta(void *, struct ieee80211_node *);
int		athn_usb_newauth(struct ieee80211com *,
		    struct ieee80211_node *, int, uint16_t);
void		athn_usb_node_free(struct ieee80211_node *);
void		athn_usb_node_free_cb(struct athn_usb_softc *, void *);
int		athn_usb_ampdu_tx_start(struct ieee80211com *,
		    struct ieee80211_node *, uint8_t);
void		athn_usb_ampdu_tx_start_cb(struct athn_usb_softc *, void *);
void		athn_usb_ampdu_tx_stop(struct ieee80211com *,
		    struct ieee80211_node *, uint8_t);
void		athn_usb_ampdu_tx_stop_cb(struct athn_usb_softc *, void *);
void		athn_usb_clean_nodes(void *, struct ieee80211_node *);
int		athn_usb_create_node(struct athn_usb_softc *,
		    struct ieee80211_node *);
int		athn_usb_node_set_rates(struct athn_usb_softc *,
		    struct ieee80211_node *);
int		athn_usb_remove_node(struct athn_usb_softc *,
		    struct ieee80211_node *);
void		athn_usb_rx_enable(struct athn_softc *);
int		athn_set_chan(struct athn_softc *, struct ieee80211_channel *,
		    struct ieee80211_channel *);
int		athn_usb_switch_chan(struct athn_softc *,
		    struct ieee80211_channel *, struct ieee80211_channel *);
void		athn_usb_set_channel(struct ieee80211com *);
void		athn_usb_scan_mindwell(struct ieee80211_scan_state *);
void		athn_usb_updateedca(struct ieee80211com *);
void		athn_usb_updateedca_cb(struct athn_usb_softc *, void *);
void		athn_usb_updateslot(struct ieee80211com *);
void		athn_usb_updateslot_cb(struct athn_usb_softc *, void *);
int		athn_usb_key_set(struct ieee80211vap *, const struct ieee80211_key *);
void		athn_usb_key_set_cb(struct athn_usb_softc *, void *);
int		    athn_usb_key_delete(struct ieee80211vap *, const struct ieee80211_key *);
int		athn_usb_key_alloc(struct ieee80211vap *, struct ieee80211_key *,
		    ieee80211_keyix *, ieee80211_keyix *);
void		athn_usb_key_delete_cb(struct athn_usb_softc *, void *);
void		athn_usb_bcneof(struct usbd_xfer *, void *);
void		athn_usb_swba(struct athn_usb_softc *);
uint8_t		athn_usb_txs_alloc(struct athn_usb_softc *, uint8_t);
void		athn_usb_txs_rate(struct athn_usb_softc *,
		    struct ieee80211_node *, const struct ar_wmi_evt_txstatus *);
void		athn_usb_txs_complete(struct athn_usb_softc *,
		    struct ieee80211_node *, struct mbuf *,
		    const struct ar_wmi_evt_txstatus *);
void		athn_usb_txs_sent(struct athn_usb_softc *,
		    struct athn_usb_tx_data *, int);
void		athn_usb_txs_to(void *);
void		athn_usb_txs_flush(struct athn_usb_softc *);
void		athn_usb_txs_sysctl(struct athn_usb_softc *, device_t);
void		athn_usb_tx_status(struct athn_usb_softc *,
		    const struct ar_wmi_evt_txstatus *);
void		athn_usb_rx_wmi_ctrl(struct athn_usb_softc *, uint8_t *, int);
void		athn_usb_rx_radiotap(struct athn_softc *, struct mbuf *,
		    struct ar_rx_status *);
void		athn_usb_rx_frame(struct athn_usb_softc *, struct mbuf *,
		    struct mbufq *);
void		athn_usb_rxeof(struct athn_usb_bulk_rx_data *, int, struct mbufq *);
void		athn_usb_txeof(struct usbd_xfer *, void *);
int		athn_usb_tx(struct athn_usb_softc *, struct ieee80211_node *, struct mbuf *,
		    struct athn_usb_tx_data *, const struct ieee80211_bpf_params *);
void		athn_usb_start(struct athn_softc *);
int		athn_usb_ioctl(struct ieee80211com *, u_long, void *);
int		athn_usb_init(struct athn_softc *);
void		athn_usb_stop(struct athn_softc *);
void		ar9271_load_ani(struct athn_softc *);
int		ar5008_ccmp_decap(struct athn_softc *, struct mbuf *,
		    struct ieee80211_node *);
int		ar5008_ccmp_encap(struct mbuf *, u_int, struct ieee80211_key *);
static char * athn_usb_wmi_cmd_str(uint16_t cmd_id);

/* Shortcut. */
#define athn_usb_wmi_cmd(sc, cmd_id)	\
	athn_usb_wmi_xcmd(sc, cmd_id, NULL, 0, NULL)

/* Extern functions. */
void		athn_led_init(struct athn_softc *);
void		athn_set_led(struct athn_softc *, int);
void		athn_btcoex_init(struct athn_softc *);
void		athn_set_rxfilter(struct athn_softc *, uint32_t);
int		athn_reset(struct athn_softc *, int);
void		athn_init_pll(struct athn_softc *,
		    const struct ieee80211_channel *);
int		athn_set_power_awake(struct athn_softc *);
void		athn_set_power_sleep(struct athn_softc *);
void		athn_reset_key(struct athn_softc *, int);
int		athn_set_key(struct athn_softc *, enum ieee80211_opmode,
		    const uint8_t *, const struct ieee80211_key *, int);
void		athn_delete_key(struct athn_softc *, int);
void		athn_rx_start(struct athn_softc *);
void		athn_set_sta_timers(struct athn_softc *);
void		athn_set_hostap_timers(struct athn_softc *);
void		athn_set_opmode(struct athn_softc *);
void		athn_set_mac_bssid_mask(struct athn_softc *);
void		athn_usb_update_opmode(struct athn_usb_softc *);
void		athn_usb_update_macaddr(struct athn_usb_softc *);
int		athn_usb_vap_fw_create(struct athn_usb_softc *, struct athn_vap *);
void		athn_usb_vap_fw_remove(struct athn_usb_softc *, int);
int		athn_usb_is_vif_sta(struct athn_usb_softc *, int);
void		athn_set_bss(struct athn_softc *, struct ieee80211_node *);
void		athn_periodic_calib(struct athn_softc *);
void		athn_start_noisefloor_calib(struct athn_softc *, int);
void		athn_usb_calib_to(void *);
void		athn_usb_calib_task(void *, int);
void		athn_usb_calib_start(struct athn_usb_softc *);
int		athn_hw_reset(struct athn_softc *, struct ieee80211_channel *,
		    struct ieee80211_channel *, int);
void		athn_updateedca(struct ieee80211com *);
void		athn_updateslot(struct ieee80211com *);


/* FreeBSD additions */
void		athn_usb_intr_tx_callback(struct usb_xfer *, usb_error_t);
void		athn_usb_data_rx_callback(struct usb_xfer *, usb_error_t);
void		athn_usb_data_tx_callback(struct usb_xfer *, usb_error_t);
void		athn_usb_intr_rx_callback(struct usb_xfer *, usb_error_t);
int		athn_usb_raw_xmit(struct ieee80211_node *, struct mbuf *, const struct ieee80211_bpf_params *);
static void	athn_usb_reboot(struct athn_usb_softc *);
int		athn_reset_power_on(struct athn_softc *sc);
void		athn_stop_tx_dma(struct athn_softc *sc, int qid);
void		athn_usb_tx_freebuf(struct athn_usb_softc *, struct athn_usb_tx_data *);
void		athn_usb_tx_done(struct athn_usb_softc *, struct athn_usb_tx_data *,
		    int);
void		athn_usb_tx_flush(struct athn_usb_softc *);
struct		athn_usb_tx_data *athn_usb_tx_getbuf(struct athn_usb_softc *);

int wassent = 0;

/*
 * Because of LOR in run_key_delete(), use atomic instead.
 * '& RUN_CMDQ_MASQ' is to loop cmdq[].
 */
#define ATHN_CMDQ_GET(c) (atomic_fetchadd_32((c), 1) & ATHN_CMD_MASQ)

static void
print_kernel_stack(void)
{
    struct stack st;

    stack_save(&st);           /* Capture current stack */
    stack_print(&st);          /* Print it (symbolic where possible) */
}

static void print_hex(const void *buffer, size_t length) {
    const uint8_t *buf = (const uint8_t *)buffer;

    for (size_t i = 0; i < length; i += 16) {
        printf("00%04zX: ", i);  // Print offset starting with "00"
        for (size_t j = 0; j < 16 && (i + j) < length; j++) {
            printf("%02X ", buf[i + j]);  // Print each byte in hex
        }
        printf("\n");
    }
}

// Also a debug function below, delete this later
static void
athn_dump_node_cb(struct ieee80211_node *ni, void *arg)
{
    static int count = 0;

    count++;
    printf("Node %d: %6D  state=%d  associd=0x%04x\n",
        count, ni->ni_macaddr, ":",
        ni->ni_vap ? ni->ni_vap->iv_state : -1,   /* use vap state instead of missing ni_state */
        ni->ni_associd);
}

static void viewframe(struct mbuf *m) {
	int i;
	struct ieee80211_frame *wh;
	wh = mtod(m, struct ieee80211_frame *);

	printf("wh->i_addr1: ");
	for (i = 0; i < IEEE80211_ADDR_LEN; i++)
		printf("%02x%s", (unsigned char)wh->i_addr1[i], (i < IEEE80211_ADDR_LEN - 1) ? ":" : "\n");
	printf("wh->i_addr2: ");
	for (i = 0; i < IEEE80211_ADDR_LEN; i++)
		printf("%02x%s", (unsigned char)wh->i_addr2[i], (i < IEEE80211_ADDR_LEN - 1) ? ":" : "\n");
	printf("wh->i_addr3: ");
	for (i = 0; i < IEEE80211_ADDR_LEN; i++)
		printf("%02x%s", (unsigned char)wh->i_addr3[i], (i < IEEE80211_ADDR_LEN - 1) ? ":" : "\n");
}


#define ATHN_USB_DEV(v, p) { USB_VPI(v, p, 0) }
static const STRUCT_USB_HOST_ID athn_devs[] = {
	ATHN_USB_DEV(USB_VENDOR_ATHEROS2, USB_PRODUCT_ATHEROS2_AR9271U)
};

#define ATHN_CONFIG_INDEX	0

/*
 * Set once AR_FW_DOWNLOAD_COMP has been accepted, i.e. our firmware is
 * executing on the target and must be rebooted away on detach.
 * XXX move next to ATHN_USB_FLAG_AR7010 in if_athn_usb.h
 */
#define ATHN_USB_FLAG_FW_RUNNING	0x02
/* Target put in FULL_SLEEP (AR_RC = AHB|HOSTIF); register access now wedges it. */
#define ATHN_USB_FLAG_HW_ASLEEP		0x04

/* Magic word the firmware treats as "reboot to ROM bootloader". */
#define ATHN_USB_REBOOT_CMD		0xffffffff

/* Some devices allow 2 extra Rx bulk outputs */
static const struct usb_config athn_config_common[ATHN_N_TRANSFERS] = {
	[ATHN_TX_DATA] = {
		.type = UE_BULK,
		.endpoint = UE_ADDR_ANY,
		.direction = UE_DIR_OUT,
		.flags = {
			.short_xfer_ok = 1,
			.pipe_bof = 1
		},
		.callback = athn_usb_data_tx_callback,
		/* Several frames are copied into one transfer. */
		.bufsize = ATHN_USB_TX_AGGR_SZ,
		.interval = USB_DEFAULT_INTERVAL,
	},
	[ATHN_RX_DATA] = {
		.type = UE_BULK,
		.endpoint = UE_ADDR_ANY,
		.direction = UE_DIR_IN,
		.flags = {
			.short_xfer_ok = 1,
			.pipe_bof = 1
		},
		.callback = athn_usb_data_rx_callback,
		.bufsize = ATHN_USB_RXBUFSZ,
		.interval = USB_DEFAULT_INTERVAL,
	},
	[ATHN_RX_INTR] = {
		.type = UE_INTERRUPT,
		.endpoint = UE_ADDR_ANY,
		.direction = UE_DIR_IN,
		.flags = {
			.short_xfer_ok = 1,
			.pipe_bof = 1
		},
		.callback = athn_usb_intr_rx_callback,
		.bufsize = 0x40,	// 64 bytes
		.interval = 1
	},
	[ATHN_TX_INTR] = {
		.type = UE_INTERRUPT,
		.endpoint = UE_ADDR_ANY,
		.direction = UE_DIR_OUT,
		.flags = {
			.short_xfer_ok = 1,
			.pipe_bof = 1
		},
		.callback= athn_usb_intr_tx_callback,
		.bufsize = 0x200,	// 512 bytes
		.timeout = ATHN_USB_CMD_TIMEOUT,
		.interval = 1
	}
};


/* FreeBSD additions */
/*
 * Mutex entry state: Locked
 */
void
athn_usb_data_rx_callback(struct usb_xfer *xfer, usb_error_t error)
{
	struct athn_usb_softc *usc = usbd_xfer_softc(xfer);
	struct athn_softc *sc = &usc->sc_sc;
	struct ieee80211com *ic = &sc->sc_ic;
	struct ieee80211_frame_min *wh;
	struct ieee80211_node *ni;
//	struct usb_page_cache *pc;
	struct athn_usb_bulk_rx_data *data;
	struct mbufq ml;
	struct mbuf *m;
	int actlen;
	int err;

	usbd_xfer_status(xfer, &actlen, NULL, NULL, NULL);

	mbufq_init(&ml, 1024); // correct?
	switch(USB_GET_STATE(xfer)) {
	case USB_ST_TRANSFERRED:
		DPRINTF(("TEST DPRINTF\n"));
		data = STAILQ_FIRST(&usc->usc_rx_active);
		if (data == NULL) {
			printf("goto tr_setup\n");
			goto tr_setup;
		}
		STAILQ_REMOVE_HEAD(&usc->usc_rx_active, next);
		// Here we already have data->buf populated
		// So I will print it out here so we can look at the contents.
		// There are magic bytes that we should see after the first 2 bytes.
		/* RX_DATA is polled from firmware boot on (like Linux). do not
		 * hand anything to net80211 before the interface is running. */
		if (sc->sc_running)
			athn_usb_rxeof(data, actlen, &ml);
		STAILQ_INSERT_TAIL(&usc->usc_rx_inactive, data, next);

		/* XXX Fall through */
	case USB_ST_SETUP:
tr_setup:
		data = STAILQ_FIRST(&usc->usc_rx_inactive);
		if (data == NULL) {
			printf("early drop 1\n");
			return;
		}
		STAILQ_REMOVE_HEAD(&usc->usc_rx_inactive, next);
		STAILQ_INSERT_TAIL(&usc->usc_rx_active, data, next);

		/* This will usbd_copy_out */
		usbd_xfer_set_frame_data(xfer, 0, data->buf,
			usbd_xfer_max_len(xfer));
		usbd_transfer_submit(xfer);

		/* RSSI and noise floor are attached in athn_usb_rx_frame(). */

		while ((m=mbufq_dequeue(&ml)) != NULL) {
			ATHN_UNLOCK(sc);

			wh = mtod(m, struct ieee80211_frame_min *);
			
			if (m->m_len >= sizeof(struct ieee80211_frame_min))
				ni = ieee80211_find_rxnode(ic, wh);
			else
				ni = NULL;

//			viewframe(m);

			if (ni != NULL) {
				err = ieee80211_input_mimo(ni, m);
				ieee80211_free_node(ni);
			}
			else
				err = ieee80211_input_mimo_all(ic, m);
			ATHN_LOCK(sc);
		}
		break;
	default: /* Error */
		/* Copied from ural */
		if (error != USB_ERR_CANCELLED) {
		usbd_xfer_set_stall(xfer);
			printf("Error, but setting up TR setup\n");
			goto tr_setup;
		}
		break;
	}

	return;
}


/* FreeBSD additions */
void
athn_usb_data_tx_callback(struct usb_xfer *xfer, usb_error_t error)
{
	struct athn_usb_softc *usc = usbd_xfer_softc(xfer);
	struct athn_usb_tx_data *data;
	struct usb_page_cache *pc;
	int off, start, nframes;

	switch(USB_GET_STATE(xfer)) {
	case USB_ST_TRANSFERRED:
		/* Every frame in the transfer has been sent. */
		while ((data = STAILQ_FIRST(&usc->usc_tx_active)) != NULL) {
			STAILQ_REMOVE_HEAD(&usc->usc_tx_active, next);
			athn_usb_tx_done(usc, data, 0);
		}
		/* Buffers are free again, so queue any frames that waited. */
		if (mbufq_first(&usc->sc_sc.sc_snd) != NULL)
			athn_usb_start(&usc->sc_sc);
		/* FALLTHROUGH */
	case USB_ST_SETUP:
tr_setup:
		/*
		 * Copy as many queued frames as fit into one transfer, as Linux
		 * __hif_usb_tx() does. Each frame already starts with its own
		 * stream header. A frame that follows another starts on a
		 * 4-byte boundary and the gap is zero filled.
		 */
		pc = usbd_xfer_get_frame(xfer, 0);
		off = 0;
		nframes = 0;
		while (nframes < ATHN_USB_TX_AGGR_NUM &&
		    (data = STAILQ_FIRST(&usc->usc_tx_pending)) != NULL) {
			start = roundup2(off, 4);
			if (start + data->buflen > ATHN_USB_TX_AGGR_SZ)
				break;
			if (start > off)
				usbd_frame_zero(pc, off, start - off);
			usbd_copy_in(pc, start, data->buf, data->buflen);
			off = start + data->buflen;
			nframes++;
			STAILQ_REMOVE_HEAD(&usc->usc_tx_pending, next);
			STAILQ_INSERT_TAIL(&usc->usc_tx_active, data, next);
		}
		if (nframes == 0)
			break;
		usbd_xfer_set_frame_len(xfer, 0, off);
		usbd_transfer_submit(xfer);
		break;
	default: /* Error */
		device_printf(usc->sc_sc.sc_dev, "Tx transfer failed: %s\n",
		    usbd_errstr(error));
		/* Drop every frame in the transfer and free their buffers. */
		while ((data = STAILQ_FIRST(&usc->usc_tx_active)) != NULL) {
			STAILQ_REMOVE_HEAD(&usc->usc_tx_active, next);
			athn_usb_tx_done(usc, data, 1);
		}
		/* Keep sending queued frames unless the transfer was stopped. */
		if (error != USB_ERR_CANCELLED) {
			if (mbufq_first(&usc->sc_sc.sc_snd) != NULL)
				athn_usb_start(&usc->sc_sc);
			usbd_xfer_set_stall(xfer);
			goto tr_setup;
		}
		break;
	}

	return;
}

/*
 * The device stopped answering while it is being detached. The USB stack
 * also detaches a device that is still marked attached, when it resets or
 * re-enumerates it, for example after its port lost power. athn_usb_detach()
 * then cannot tell whether the device is still present causing each firmware
 * command would wait for its full timeout. Now, the first command that fails
 * during detach marks the device as gone and every later command returns at
 * once.
 */
static void
athn_usb_gone(struct athn_usb_softc *usc, const char *why)
{
	struct athn_softc *sc = &usc->sc_sc;

	ATHN_LOCK_ASSERT(sc);
	if (usc->detach_state == ATHN_USB_DETACH_NONE || !sc->sc_attached)
		return;
	device_printf(sc->sc_dev,
	    "device does not answer (%s), skipping the hardware shutdown\n",
	    why);
	sc->sc_attached = 0;
	cv_broadcast(&usc->cv_cmd);
	cv_broadcast(&usc->cv_msg);
}

/* FreeBSD additions */
void
athn_usb_intr_tx_callback(struct usb_xfer *xfer, usb_error_t error)
{
	int actlen;
	struct athn_usb_softc *usc = usbd_xfer_softc(xfer);
	struct athn_usb_tx_data *data = &usc->tx_cmd;

	usbd_xfer_status(xfer, &actlen, NULL, NULL, NULL);

	switch(USB_GET_STATE(xfer)) {
	case USB_ST_TRANSFERRED:

		/* It seems like something else should go here, but not certain */
		/* Not implementing fallthrough for this */
//	msg->msg_id = htobe16(msg_id);
		break;
	case USB_ST_SETUP:
/*
		if (data == NULL) {
			printf("Empty pending queue?\n");
			// DPRINTF(SC, ATHN_DEBUG_XMIT,
			//	"%s: empty pending queue\n", __func__);
			return;
		}

		STAILQ_REMOVE_HEAD(&usc->tx_intr_queue, next);

*/

		usbd_xfer_set_frame_data(xfer, 0, data->buf, data->buflen);
		usbd_transfer_submit(xfer);

	//	}

//		usbd_xfer_set_frame_data(xfer, 0, data->buf,
//			usbd_xfer_max_len(xfer));
//		usbd_transfer_submit(xfer);
		break;
	default: /* Error */
		if (error != USB_ERR_CANCELLED) {
			device_printf(usc->sc_sc.sc_dev,
			    "intr tx error: %s (len %d)\n",
			    usbd_errstr(error), data->buflen);
			/* The command did not reach the firmware. */
			athn_usb_gone(usc, usbd_errstr(error));
		}
		break;
	}

	return;
}
/* End of FreeBSD additions */

static int
athn_usb_match(device_t self)
{
	struct usb_attach_arg *uaa = device_get_ivars(self);

	if (uaa->usb_mode != USB_MODE_HOST)
		return (ENXIO);
	if (uaa->info.bConfigIndex != ATHN_CONFIG_INDEX)
		return (ENXIO);
	if (uaa->info.bIfaceIndex != ATHN_IFACE_INDEX)
		return (ENXIO);

	return (usbd_lookup_id_by_uaa(athn_devs, sizeof(athn_devs), uaa));
}

static int
athn_usb_resume(device_t self)
{
	return 0;
}

static int
athn_usb_attach(device_t self)
{
	struct usb_attach_arg *uaa = device_get_ivars(self);
	struct athn_usb_softc *usc = device_get_softc(self);
	struct athn_softc *sc = &usc->sc_sc;
	struct ieee80211com *ic = &sc->sc_ic;
	int error, i;

	ic->ic_name = device_get_nameunit(self);

	usc->sc_udev = uaa->device;
	usc->sc_iface = uaa->iface;
	sc->sc_dev = self;

	//usc->flags = athn_usb_lookup(uaa->vendor, uaa->product)->flags; // OpenBSD
	usc->flags = 0x0;
	sc->flags |= ATHN_FLAG_USB;
#ifdef notyet
	/* Check if it is a combo WiFi+Bluetooth (WB193) device. */
	if (strncmp(product, "wb193", 5) == 0)
		sc->flags |= ATHN_FLAG_BTCOEX3WIRE;
#endif

	sc->ops.read = athn_usb_read;
	sc->ops.write = athn_usb_write;
	sc->ops.write_barrier = athn_usb_write_barrier;

	sc->sc_init = athn_usb_init;

	athn_usb_attach_private(usc, USB_GET_DRIVER_INFO(uaa));

	/* Initialize Conditional Variables */
	cv_init(&usc->cv_cmd, "put something");
	cv_init(&usc->cv_msg, "clever here");

	// OpenBSD below
	//usb_init_task(&usc->sc_task, athn_usb_task, sc, USB_TASK_TYPE_GENERIC);
	// FreeBSD side
	mtx_init(&sc->sc_mtx, ic->ic_name, MTX_NETWORK_LOCK, MTX_DEF);
	ATHN_CMDQ_LOCK_INIT(sc);
//	TASK_INIT(&usc->cmdq_task, 0, athn_cmdq_cb, sc);
	TASK_INIT(&usc->usc_task, 0, athn_cmdq_cb, usc);
	TASK_INIT(&usc->usc_calib_task, 0, athn_usb_calib_task, usc);
	callout_init_mtx(&usc->txs_to, &sc->sc_mtx, 0);
	for (i = 0; i < nitems(usc->txs_q); i++)
		TAILQ_INIT(&usc->txs_q[i]);
	athn_usb_txs_sysctl(usc, self);

	if (athn_usb_open_pipes(usc, self) != 0)
		goto fail;

//	STAILQ_INIT(&usc->tx_intr_queue);

	/* Allocate Tx/Rx buffers. */
	error = athn_usb_alloc_rx_list(usc);
	if (error != 0)
		goto fail;
	error = athn_usb_alloc_tx_list(usc);
	if (error != 0)
		goto fail;

	/* Steal one buffer for beacons. */
//	usc->tx_bcn = STAILQ_FIRST(&usc->usc_tx_inactive);
//	printf("steal addr 1: %p\n", usc->tx_bcn);
//	STAILQ_REMOVE(&usc->usc_tx_inactive, usc->tx_bcn, athn_usb_tx_data, next);

	/* Allocate xfer for firmware commands. */
	error = athn_usb_alloc_tx_cmd(usc);
	if (error)
		goto fail;

//	config_mountroot(self, athn_usb_attachhook);
	error = athn_usb_attachhook(self);
	if (error) {
		goto fail;
	}
//	goto fail;
	return 0;

fail:
	athn_usb_detach(self);
	return (ENXIO);
}

/*
 * Put the target into full sleep before the reboot word when the interface
 * was never brought up (so athn_usb_stop() will not run). Linux always leaves
 * the chip in FULL_SLEEP (AR_RC = AHB|HOSTIF) before ath9k_hif_usb_reboot():
 * via ath9k_htc_stop() if the interface was up, and via ath9k_hw_deinit()
 * -> ath9k_hw_setpower(FULL_SLEEP) otherwise. Mirror the latter only:
 * the WMI DISABLE_INTR/DRAIN_TXQ_ALL/STOP_RECV + reset sequence of the "up"
 * path made the firmware stall here (replies > 1 s late, EP4 TX timeout).
 */
static void
athn_usb_powerdown(struct athn_softc *sc)
{
	struct athn_usb_softc *usc = (struct athn_usb_softc *)sc;

	if (sc->sc_attached == 0 || (usc->flags & ATHN_USB_FLAG_HW_ASLEEP))
		return;

	ATHN_LOCK(sc);
	/*
	 * Same hardware power-down as athn_usb_stop()
	 * (ath9k_hw_phy_disable + ath9k_hw_disable + FULL_SLEEP)
	 * minus the WMI DRAIN/STOP_RECV commands, which stall a
	 * never-started target. The chip is asleep after attach,
	 * so wake it first. Quit if it will not wake.
	 */
	if (athn_set_power_awake(sc) == 0) {
		athn_reset(sc, 0);
		athn_init_pll(sc, NULL);
		(void)athn_set_power_awake(sc);
		athn_reset(sc, 1);
		athn_init_pll(sc, NULL);
	} else
		device_printf(sc->sc_dev, "powerdown: target did not wake\n");
	athn_set_power_sleep(sc);
	usc->flags |= ATHN_USB_FLAG_HW_ASLEEP;
	ATHN_UNLOCK(sc);

	device_printf(sc->sc_dev, "target powered down before reboot\n");
}

/*
 * Reset the data toggle of every pipe on both sides before talking to the
 * target. The 0xffffffff reboot word does not reset the AR9271's USB core
 * (_fw_usb_suspend_reboot() only resets the USB DMA and jumps to boot), so
 * the device keeps its endpoint toggles across a driver reload, while
 * FreeBSD's xHCI driver reconfigures the endpoints of a newly set-up pipe
 * (sequence number back to DATA0). Linux keeps the host toggles across
 * rmmod/modprobe, so the two sides stay in sync there. A mismatch makes the
 * host silently drop READY. Same sequence as ugen's clear-stall:
 * CLEAR_FEATURE(ENDPOINT_HALT) (device side), then usbd_clear_data_toggle().
 */
static void
athn_usb_clear_toggles(struct athn_usb_softc *usc)
{
	static const int pipes[] = { ATHN_TX_DATA, ATHN_RX_DATA,
	    ATHN_RX_INTR, ATHN_TX_INTR };
	struct usb_device_request req;
	struct usb_endpoint *ep;
	usb_error_t err;
	int i;

	for (i = 0; i < nitems(pipes); i++) {
		if (usc->usc_xfer[pipes[i]] == NULL)
			continue;
		ep = usc->usc_xfer[pipes[i]]->endpoint;
		req.bmRequestType = UT_WRITE_ENDPOINT;
		req.bRequest = UR_CLEAR_FEATURE;
		USETW(req.wValue, UF_ENDPOINT_HALT);
		req.wIndex[0] = ep->edesc->bEndpointAddress;
		req.wIndex[1] = 0;
		USETW(req.wLength, 0);
		err = usbd_do_request(usc->sc_udev, NULL, &req, NULL);
		if (err == 0)
			usbd_clear_data_toggle(usc->sc_udev, ep);
		device_printf(usc->sc_sc.sc_dev, "clear halt/toggle ep 0x%02x: %s\n",
		    ep->edesc->bEndpointAddress, usbd_errstr(err));
	}
}

int
athn_usb_detach(device_t self)
{
	struct athn_usb_softc *usc = device_get_softc(self);
	struct athn_softc *sc = &usc->sc_sc;
	struct ieee80211com *ic = &sc->sc_ic;
	int unplugged, usb_detach;

	/*
	 * Linux: unplugged = (udev->state == USB_STATE_NOTATTACHED).
	 * FreeBSD marks the udev DETACHED before calling driver detach on
	 * a physical unplug, but not on kldunload/devctl detach.
	 *
	 * If the device is gone, every WMI command would sit out its full
	 * timeout (athn_reset() alone polls AR_RTC_RC up to 1000 times), so
	 * clear sc_attached up front: athn_usb_wmi_xcmd() and athn_usb_stop()
	 * both bail on it. Same idea as AH_UNPLUGGED in ath9k_wmi_cmd().
	 */
	unplugged = (usc->sc_udev == NULL || !usbd_device_attached(usc->sc_udev));

	/*
	 * newbus holds Giant, not a lock of its own, while it detaches a
	 * device, and Giant is released whenever this function sleeps. A
	 * physical unplug during a kldunload or devctl detach therefore
	 * starts a second detach of the same device while the first one
	 * sleeps, and both would free the same resources.
	 *
	 * Only one detach may free the resources. A detach by the USB stack,
	 * for an unplug or a reset, must succeed, since the USB stack panics
	 * otherwise. The USB stack holds the enumeration lock of the device
	 * while it detaches it, and a kldunload or devctl detach does not.
	 * So a second detach by the USB stack makes the first one give up
	 * with EBUSY, waits for it, and then detaches the device itself
	 * unless the first one already freed everything. The kldunload then
	 * fails and the module stays loaded, so no detach returns into
	 * unloaded code. Any other second detach gives up with EBUSY.
	 */
	usb_detach = (usc->sc_udev != NULL && usbd_enum_is_locked(usc->sc_udev));
	if (usc->detach_state != ATHN_USB_DETACH_NONE) {
		if (!usb_detach)
			return (EBUSY);
		usc->detach_waiting = 1;
		if (usc->detach_state == ATHN_USB_DETACH_QUIESCE) {
			/*
			 * End the firmware command waits of the first detach,
			 * which can take very long if the firmware hangs.
			 */
			ATHN_LOCK(sc);
			sc->sc_attached = 0;
			cv_broadcast(&usc->cv_cmd);
			cv_broadcast(&usc->cv_msg);
			ATHN_UNLOCK(sc);
		}
		while (usc->detach_state != ATHN_USB_DETACH_NONE)
			tsleep(&usc->detach_state, 0, "athndet", hz);
		usc->detach_waiting = 0;
		if (usc->detach_freed)
			return (0);
		/* A device that is still there gets stopped by this detach. */
		if (!unplugged) {
			ATHN_LOCK(sc);
			sc->sc_attached = 1;
			ATHN_UNLOCK(sc);
		}
	}
	usc->detach_state = ATHN_USB_DETACH_QUIESCE;

	if (unplugged) {
		ATHN_LOCK(sc);
		sc->sc_attached = 0;
		ATHN_UNLOCK(sc);
	}

	/*
	 * Quiesce the target like ath9k_htc_stop(): WMI DISABLE_INTR /
	 * DRAIN_TXQ_ALL / STOP_RECV, then phy_disable + hw_disable + full
	 * sleep. Only needed if the interface was brought up.
	 */
	/* net80211 may be stopping the device right now, see athn_usb_stop(). */
	ATHN_LOCK(sc);
	while (usc->stopping)
		mtx_sleep(&usc->stopping, &sc->sc_mtx, 0, "athnstop", hz);
	ATHN_UNLOCK(sc);
	if (!unplugged && sc->sc_running)
		athn_usb_stop(sc);
	else if (!unplugged && (usc->flags & ATHN_USB_FLAG_FW_RUNNING))
		athn_usb_powerdown(sc);
	if (usc->detach_waiting)
		goto yield;

	/* Complete frames that still wait for a firmware Tx report. */
	ATHN_LOCK(sc);
	athn_usb_txs_flush(usc);
	ATHN_UNLOCK(sc);
	callout_drain(&usc->txs_to);

	/*
	 * Drop the firmware and send the target back to its ROM bootloader,
	 * like ath9k_hif_usb_disconnect():
	 *
	 *	if (!unplugged && (hif_dev->flags & HIF_USB_READY))
	 *		ath9k_hif_usb_reboot(udev);
	 *
	 * Without this the next attach finds our firmware still running,
	 * AR_FW_DOWNLOAD goes nowhere and AR_HTC_MSG_READY never arrives.
	 *
	 * Linux kills every URB (ath9k_hif_usb_dev_deinit) before the
	 * reboot; do the same for everything but the TX interrupt pipe we
	 * send the reboot word on, so RX_DATA's error path does not spin
	 * resubmitting against a target that is going away.
	 * usbd_transfer_drain() takes the xfer mutex itself: call unlocked.
	 */
	if (!unplugged && (usc->flags & ATHN_USB_FLAG_FW_RUNNING)) {
		usbd_transfer_drain(usc->usc_xfer[ATHN_TX_DATA]);
		usbd_transfer_drain(usc->usc_xfer[ATHN_RX_DATA]);
		usbd_transfer_drain(usc->usc_xfer[ATHN_RX_INTR]);
		ATHN_LOCK(sc);
		athn_usb_reboot(usc);
		ATHN_UNLOCK(sc);
	}

	ATHN_LOCK(sc);
	cv_broadcast(&usc->cv_cmd);
	cv_broadcast(&usc->cv_msg);
	ATHN_UNLOCK(sc);

	/* The device is stopped. From here on resources are freed. */
	if (usc->detach_waiting)
		goto yield;
	usc->detach_state = ATHN_USB_DETACH_FREE;

//	usbd_transfer_unsetup(usc->usc_xfer, ATHN_N_TRANSFERS);

//	if (usc->sc_athn_attached) {
//		printf("Going into athn_detach\n");
	printf("Put this back in, out of athn_detach\n");
//	athn_detach(sc);
//		printf("Post athn_detach\n");
//	}

	/* Wait for all async commands to complete. */
//	athn_usb_wait_async(usc);

//	usbd_ref_wait(usc->sc_udev);

	/* Abort and close Tx/Rx pipes. */
	printf("Before close pipes\n");
	athn_usb_close_pipes(usc);
	printf("After close pipes\n");

	ATHN_LOCK(sc);
	sc->sc_attached = 0;
	ATHN_UNLOCK(sc);

	/*
	 * athn_usb_stop() normally does this, but it does not run on an
	 * unplug. Queued frames hold an mbuf and a node reference each.
	 */
	ATHN_LOCK(sc);
	athn_usb_tx_flush(usc);
	ATHN_UNLOCK(sc);

	/* athn_usb_stop() normally does this; it was skipped on unplug. */
	m_freem(usc->rx_stream.m);
	usc->rx_stream.m = NULL;
	usc->rx_stream.left = 0;

	/* Free Tx/Rx buffers. */
	printf("Freeing buffers 1\n");
	athn_usb_free_tx_cmd(usc);
	printf("Freeing buffers 2\n");
	athn_usb_free_tx_list(usc);
	printf("Freeing buffers 3\n");
	athn_usb_free_rx_list(usc);
	printf("Freeing buffers 4\n");

	printf("ieee80211_ifdetach next\n");
	ieee80211_ifdetach(ic);
	/* Freeing the nodes queued commands. */
	athn_usb_wait_async(usc);

	/*
	 * athn_detach() is not ported. Of what it frees, only the ROM copy
	 * that the eeprom code allocated is left here.
	 */
	free(sc->eep, M_DEVBUF);
	sc->eep = NULL;
	cv_destroy(&usc->cv_cmd);
	cv_destroy(&usc->cv_msg);
	printf("Destroy mutex\n");
	mtx_destroy(&sc->sc_mtx);
	printf("end of destroy\n");

	usc->detach_freed = 1;
	usc->detach_state = ATHN_USB_DETACH_NONE;
	if (usc->detach_waiting) {
		/* The waiting unplug detach completes the newbus detach. */
		wakeup(&usc->detach_state);
		return (EBUSY);
	}
	return (0);

yield:
	/* A USB stack detach waits. It detaches the device from the start. */
	device_printf(self, "detached by the USB stack meanwhile, giving up\n");
	usc->detach_state = ATHN_USB_DETACH_NONE;
	wakeup(&usc->detach_state);
	return (EBUSY);
}

/*
 * Firmware VAPs follow net80211 vaps, as Linux ath9k_htc_add_interface()
 * and ath9k_htc_remove_interface() do. A vap gets a VAP slot when it is
 * created. Its firmware VAP and own node exist only while the device runs,
 * since athn_usb_stop() removes them all and athn_usb_init() creates them
 * again for every vap.
 */

/*
 * Pick the hardware operating mode from all vaps, as Linux
 * ath9k_htc_set_opmode(). With only monitor vaps it stays monitor.
 */
void
athn_usb_update_opmode(struct athn_usb_softc *usc)
{
	struct ieee80211com *ic = &usc->sc_sc.sc_ic;
	struct ieee80211vap *vap;
	int nibss = 0, nap = 0, nsta = 0, nmon = 0;

	TAILQ_FOREACH(vap, &ic->ic_vaps, iv_next) {
		switch (vap->iv_opmode) {
		case IEEE80211_M_IBSS:
		case IEEE80211_M_AHDEMO:
			nibss++;
			break;
		case IEEE80211_M_HOSTAP:
			nap++;
			break;
		case IEEE80211_M_MONITOR:
			nmon++;
			break;
		default:
			nsta++;
			break;
		}
	}
	if (nibss > 0)
		ic->ic_opmode = IEEE80211_M_IBSS;
	else if (nap > 0)
		ic->ic_opmode = IEEE80211_M_HOSTAP;
	else if (nsta > 0)
		ic->ic_opmode = IEEE80211_M_STA;
	else if (nmon > 0)
		ic->ic_opmode = IEEE80211_M_MONITOR;
}

/*
 * Pick the hardware MAC address and BSSID mask from all vaps, as Linux
 * ath9k_htc_set_mac_bssid_mask(). The first vap gives the address, and the
 * mask clears every bit in which another vap address differs from it.
 */
void
athn_usb_update_macaddr(struct athn_usb_softc *usc)
{
	struct athn_softc *sc = &usc->sc_sc;
	struct ieee80211com *ic = &sc->sc_ic;
	struct ieee80211vap *vap;
	const uint8_t *hw = NULL;
	int i;

	memset(sc->bssid_mask, 0xff, sizeof(sc->bssid_mask));
	TAILQ_FOREACH(vap, &ic->ic_vaps, iv_next) {
		if (hw == NULL) {
			hw = vap->iv_myaddr;
			continue;
		}
		for (i = 0; i < IEEE80211_ADDR_LEN; i++)
			sc->bssid_mask[i] &= ~(hw[i] ^ vap->iv_myaddr[i]);
	}
	IEEE80211_ADDR_COPY(sc->hw_macaddr, hw != NULL ? hw : ic->ic_macaddr);
}

/* Return 1 if sta_index is the own node of a firmware VAP. */
int
athn_usb_is_vif_sta(struct athn_usb_softc *usc, int sta_index)
{
	int i;

	for (i = 0; i < ATHN_USB_MAX_VAP; i++) {
		if ((usc->fw_vif_slots & (1 << i)) &&
		    usc->vif_sta[i] == sta_index)
			return (1);
	}
	return (0);
}

/*
 * Create the firmware VAP of a vap and its own node, which carries
 * management frames before association, as Linux
 * ath9k_htc_add_interface().
 */
int
athn_usb_vap_fw_create(struct athn_usb_softc *usc, struct athn_vap *avp)
{
	struct athn_softc *sc = &usc->sc_sc;
	struct ieee80211vap *vap = &avp->vap;
	struct ar_htc_target_vif hvif;
	struct ar_htc_target_sta sta;
	int error, sta_index;

	ATHN_LOCK_ASSERT(sc);

	if (usc->fw_vif_slots & (1 << avp->index))
		return (0);
	if (usc->free_node_slots == 0)
		return (ENOBUFS);
	sta_index = ffs(usc->free_node_slots) - 1;

	memset(&hvif, 0, sizeof(hvif));
	hvif.index = avp->index;
	IEEE80211_ADDR_COPY(hvif.myaddr, vap->iv_myaddr);
	switch (vap->iv_opmode) {
	case IEEE80211_M_STA:
		hvif.opmode = AR_HTC_M_STA;
		break;
	case IEEE80211_M_MONITOR:
		hvif.opmode = AR_HTC_M_MONITOR;
		break;
	case IEEE80211_M_IBSS:
		hvif.opmode = AR_HTC_M_IBSS;
		break;
	case IEEE80211_M_AHDEMO:
		hvif.opmode = AR_HTC_M_AHDEMO;
		break;
	case IEEE80211_M_HOSTAP:
		hvif.opmode = AR_HTC_M_HOSTAP;
		break;
	default:
		return (EINVAL);
	}
	hvif.rtsthreshold = htobe16(2304);	/* As Linux */
	error = athn_usb_wmi_xcmd(usc, AR_WMI_CMD_VAP_CREATE,
	    &hvif, sizeof(hvif), NULL);
	if (error != 0)
		return (error);

	memset(&sta, 0, sizeof(sta));
	IEEE80211_ADDR_COPY(sta.macaddr, vap->iv_myaddr);
	sta.sta_index = sta_index;
	sta.is_vif_sta = 1;
	sta.vif_index = avp->index;
	sta.maxampdu = 0xffff;
	error = athn_usb_wmi_xcmd(usc, AR_WMI_CMD_NODE_CREATE,
	    &sta, sizeof(sta), NULL);
	if (error != 0) {
		(void)athn_usb_wmi_xcmd(usc, AR_WMI_CMD_VAP_REMOVE,
		    &hvif, sizeof(hvif), NULL);
		return (error);
	}

	usc->free_node_slots &= ~(1 << sta_index);
	usc->vif_sta[avp->index] = sta_index;
	IEEE80211_ADDR_COPY(usc->vif_addr[avp->index], vap->iv_myaddr);
	usc->fw_vif_slots |= (1 << avp->index);
	device_printf(sc->sc_dev, "VAP %d (%6D) created with node %d\n",
	    avp->index, vap->iv_myaddr, ":", sta_index);
	return (0);
}

/*
 * Remove a firmware VAP and its own node, as Linux
 * ath9k_htc_remove_interface(). Does nothing if the VAP is not in the
 * firmware.
 */
void
athn_usb_vap_fw_remove(struct athn_usb_softc *usc, int index)
{
	struct athn_softc *sc = &usc->sc_sc;
	struct ar_htc_target_vif hvif;
	uint8_t sta_index;

	ATHN_LOCK_ASSERT(sc);

	if (!(usc->fw_vif_slots & (1 << index)))
		return;

	sta_index = usc->vif_sta[index];
	(void)athn_usb_wmi_xcmd(usc, AR_WMI_CMD_NODE_REMOVE,
	    &sta_index, sizeof(sta_index), NULL);
	usc->free_node_slots |= (1 << sta_index);

	memset(&hvif, 0, sizeof(hvif));
	hvif.index = index;
	IEEE80211_ADDR_COPY(hvif.myaddr, usc->vif_addr[index]);
	(void)athn_usb_wmi_xcmd(usc, AR_WMI_CMD_VAP_REMOVE,
	    &hvif, sizeof(hvif), NULL);
	usc->fw_vif_slots &= ~(1 << index);
	device_printf(sc->sc_dev, "VAP %d removed with node %d\n", index,
	    sta_index);
}

static void
athn_usb_vap_delete(struct ieee80211vap *vap)
{
	struct athn_vap *avp = (struct athn_vap *)vap;
	struct ieee80211com *ic = vap->iv_ic;
	struct athn_softc *sc = ic->ic_softc;
	struct athn_usb_softc *usc = (struct athn_usb_softc *)sc;

	printf("Running %s %d\n", __func__, __LINE__);
	ieee80211_vap_detach(vap);
	printf("Post %s %d\n", __func__, __LINE__);

	/*
	 * The vap is stopped and out of ic_vaps. Remove its firmware VAP if
	 * it has one, free its slot, and update the hardware for the vaps
	 * that are left.
	 */
	ATHN_LOCK(sc);
	if (sc->sc_attached)
		athn_usb_vap_fw_remove(usc, avp->index);
	usc->vif_slots &= ~(1 << avp->index);
	athn_usb_update_opmode(usc);
	athn_usb_update_macaddr(usc);
	if (sc->sc_running && sc->sc_attached) {
		athn_set_opmode(sc);
		athn_set_mac_bssid_mask(sc);
	}
	ATHN_UNLOCK(sc);

	free(avp, M_80211_VAP);
	if (usc->nvaps <= 0)
		usc->nvaps = 0;
	else
		usc->nvaps--;
}

static struct ieee80211vap *
athn_usb_vap_create(struct ieee80211com *ic, const char name[IFNAMSIZ], int unit,
	enum ieee80211_opmode opmode, int flags,
	const uint8_t bssid[IEEE80211_ADDR_LEN],
	const uint8_t mac[IEEE80211_ADDR_LEN])
{
//	struct athn_softc *sc = ic->ic_softc;
	struct athn_vap *avp;
	struct ieee80211vap *vap, *ovap;
	uint8_t macaddr[IEEE80211_ADDR_LEN];
        struct athn_softc *sc = ic->ic_softc;
        struct athn_usb_softc *usc = (struct athn_usb_softc *)sc;
//	struct athn_usb_softc *usc = ic->ic_softc;
//	struct ifnet *ifp;

	/* From zyd and rsu, not sure if this applies to athn */
//	if (!TAILQ_EMPTY(&ic->ic_vaps)) {
//		DEBUG_PRINF("VAP create returns null\n");
//		return (NULL);
//	}

	if (usc->nvaps >= ATHN_USB_MAX_VAP) {
		/* Reject the VAP */
		device_printf(sc->sc_dev, "only 2 VAPs supported\n");
		return (NULL);
	}

	if (opmode == IEEE80211_M_MONITOR) {
		printf("Device is monitor mode\n");
	}

	/*
	 * The chip has one MAC address register and a BSSID mask, so it
	 * accepts frames for every address that matches in the bits the mask
	 * keeps. Each address bit in which two vaps differ doubles the number
	 * of addresses the chip accepts and acknowledges. Unless an address
	 * was given with wlanaddr, derive the address of a second vap from
	 * the first one by flipping the locally administered bit. The two
	 * addresses then differ in one bit, the smallest possible mask, and
	 * the new address cannot match a globally assigned address.
	 */
	IEEE80211_ADDR_COPY(macaddr, mac);
	if (!(flags & IEEE80211_CLONE_MACADDR)) {
		IEEE80211_LOCK(ic);
		ovap = TAILQ_FIRST(&ic->ic_vaps);
		if (ovap != NULL) {
			IEEE80211_ADDR_COPY(macaddr, ovap->iv_myaddr);
			macaddr[0] ^= 0x02;
		}
		IEEE80211_UNLOCK(ic);
		if (ovap != NULL)
			flags |= IEEE80211_CLONE_BSSID;
	}

	avp = malloc(sizeof(struct athn_vap), M_80211_VAP, M_WAITOK | M_ZERO);
	vap = &avp->vap;

	if(ieee80211_vap_setup(ic, vap, name, unit, opmode, flags, bssid) != 0) {
		free(avp, M_80211_VAP);
		printf("Exiting VAP early, bad!\n");
		return (NULL);
	}

	/* override state transition machine */
	avp->newstate = vap->iv_newstate;
	vap->iv_newstate = athn_usb_newstate;
	vap->iv_key_alloc = athn_usb_key_alloc;
	vap->iv_key_set = athn_usb_key_set;
	vap->iv_key_delete = athn_usb_key_delete;

/*
	vap->iv_update_beacon = ??
	vap->iv_reset = ??
	vap->iv_key_alloc = ??
	vap->iv_key_set = athn_usb_set_key;
	vap->iv_key_delete = athn_usb_delete_key;
	vap->iv_max_aid = ??

	vap->iv_ampdu_density = ??
	vap->iv_ampdu_rxmax = ??

	vap->iv_recv_mgmt = ??
*/

	ieee80211_vap_attach(vap, ieee80211_media_change, //ieee80211_media_change,
		ieee80211_media_status, macaddr);

	/*
	 * Take a VAP slot. If the device already runs, create the firmware
	 * VAP now, as Linux ath9k_htc_add_interface(). Otherwise
	 * athn_usb_init() creates it when the device comes up.
	 */
	ATHN_LOCK(sc);
	avp->index = ffs(~usc->vif_slots & ((1 << ATHN_USB_MAX_VAP) - 1)) - 1;
	usc->vif_slots |= (1 << avp->index);
	athn_usb_update_opmode(usc);
	athn_usb_update_macaddr(usc);
	if (sc->sc_running) {
		if (athn_usb_vap_fw_create(usc, avp) != 0)
			device_printf(sc->sc_dev,
			    "could not create firmware VAP %d\n", avp->index);
		athn_set_opmode(sc);
		athn_set_mac_bssid_mask(sc);
	}
	ATHN_UNLOCK(sc);

	/* BUS-specific additions */
	//vap->iv_key_delete = sc->sc_key_delete;
	//vap->iv_key_set = sc->sc_key_set;

	usc->nvaps++;

	return(vap);

	//ifp = vap->iv_ifp;
	//ifp->if_capabilities = ???;
}

int
athn_usb_attachhook(device_t self)
{
//	struct usb_attach_arg *uaa = device_get_ivars(self);
	struct athn_usb_softc *usc = device_get_softc(self);
	struct athn_softc *sc = &usc->sc_sc;
	struct ieee80211com *ic = &sc->sc_ic;
	struct athn_ops *ops = &sc->ops;
//	struct ieee80211com *ic = &sc->sc_ic;
//	struct ifnet *ifp = &ic->ic_if;
//	int s, i, error;
	int error;

	ic->ic_softc = sc;

	athn_usb_clear_toggles(usc);

	/* Load firmware. */
	error = athn_usb_load_firmware(usc);
	if (error != 0) {
		device_printf(sc->sc_dev, "could not load firmware\n");
		return(ENXIO);
	}

	/* Setup the host transport communication interface. */
	error = athn_usb_htc_setup(usc);
	if (error != 0) {
		return(ENXIO);
	}

	/* We're now ready to attach the bus agnostic driver. */
//	sc->sc_key_delete = athn_usb_delete_key;
//	sc->sc_key_set = athn_usb_set_key;
	sc->sc_stop = athn_usb_stop;
	sc->sc_start = athn_usb_start;

	error = athn_attach(sc);
	if (error != 0) {
		return (ENXIO);
	}
	usc->sc_athn_attached = 1;
	/* Override some operations for USB. */


	ic->ic_raw_xmit = athn_usb_raw_xmit;
	/* OpenBSD does CCMP in hardware, the rest is in software. Does Linux do hardware? */
	ic->ic_cryptocaps = IEEE80211_CRYPTO_AES_CCM;
	ic->ic_set_channel = athn_usb_set_channel;
	//ic->ic_scan_mindwell = athn_usb_scan_mindwell;
	// Attach VAP-specific "stuff"
	ic->ic_vap_create = athn_usb_vap_create;
	ic->ic_vap_delete = athn_usb_vap_delete; // Not finished
//	ic->ic_ioctl = athn_usb_ioctl;
//	ifp->if_start = athn_usb_start;
	ic->ic_newassoc = athn_usb_newassoc;
//	ic->ic_updateslot = athn_usb_updateslot;	
//	ic->ic_updateedca = athn_usb_updateedca;

	ic->ic_node_alloc = athn_usb_node_alloc;

	usc->node_free = ic->ic_node_free;
	ic->ic_node_free = athn_usb_node_free;

//	vp->vp_set_key = athn_usb_set_key;
//	vp->vp_delete_key = athn_usb_delete_key;	// For VAP
//	ic->ic_set_key = athn_usb_set_key;			// For VAP
//	ic->ic_delete_key = athn_usb_delete_key;	// For VAP
#ifdef notyet
	ic->ic_ampdu_tx_start = athn_usb_ampdu_tx_start;	// For VAP
	ic->ic_ampdu_tx_stop = athn_usb_ampdu_tx_stop;		// For VAP
	sc->sc_stop = athn_usb_stop;
#endif
//	ic->ic_newstate = athn_usb_newstate;
#if 0

#endif
	ops->rx_enable = athn_usb_rx_enable;

	/* Reset HW key cache entries. */
	int i; // XXX In the future move this integer back up
//	sc->kc_entries = 10;
	for (i = 0; i < sc->kc_entries; i++) {
		ATHN_LOCK(sc); // Should the lock be outside of the loop?
		athn_reset_key(sc, i);
		ATHN_UNLOCK(sc);
	}

	ops->enable_antenna_diversity(sc);

#ifdef ATHN_BT_COEXISTENCE
	/* Configure bluetooth coexistence for combo chips. */
	if (sc->flags & ATHN_FLAG_BTCOEX)
		athn_btcoex_init(sc);
#endif
	/* Configure LED. */
	ATHN_LOCK(sc);
	athn_led_init(sc);
	ATHN_UNLOCK(sc);

//	if (bootverbose)
		ieee80211_announce(ic);

	return 0;
}

void
athn_usb_tx_freebuf(struct athn_usb_softc *usc, struct athn_usb_tx_data *bf)
{
//	struct athn_softc *sc = &usc->sc_sc;
//	ATHN_LOCK_ASSERT(sc);
	STAILQ_INSERT_TAIL(&usc->usc_tx_inactive, bf, next);
}

/*
 * Hand a frame back to net80211 once its USB transfer is done, and return
 * its buffer to the free list. A status of 0 means the frame was sent.
 */
void
athn_usb_tx_done(struct athn_usb_softc *usc, struct athn_usb_tx_data *data,
    int status)
{
	ATHN_LOCK_ASSERT(&usc->sc_sc);

	if (data->m != NULL) {
		if (data->txs != ATHN_USB_TXS_NONE)
			athn_usb_txs_sent(usc, data, status);
		else {
			/* Frees the mbuf and releases the node reference. */
			ieee80211_tx_complete(data->ni, data->m, status);
		}
		data->m = NULL;
		data->ni = NULL;
		data->txs = ATHN_USB_TXS_NONE;
	}
	STAILQ_INSERT_TAIL(&usc->usc_tx_inactive, data, next);
}

/*
 * Drop every frame that is queued but not sent. Called when the device
 * stops, after the Tx transfer has been drained.
 */
void
athn_usb_tx_flush(struct athn_usb_softc *usc)
{
	struct athn_softc *sc = &usc->sc_sc;
	struct athn_usb_tx_data *data;
	struct ieee80211_node *ni;
	struct mbuf *m;

	ATHN_LOCK_ASSERT(sc);

	while ((data = STAILQ_FIRST(&usc->usc_tx_pending)) != NULL) {
		STAILQ_REMOVE_HEAD(&usc->usc_tx_pending, next);
		athn_usb_tx_done(usc, data, 1);
	}
	while ((data = STAILQ_FIRST(&usc->usc_tx_active)) != NULL) {
		STAILQ_REMOVE_HEAD(&usc->usc_tx_active, next);
		athn_usb_tx_done(usc, data, 1);
	}
	/* Frames that were sent and wait for their firmware report. */
	athn_usb_txs_flush(usc);
	/* Frames still waiting for a buffer each hold a node reference. */
	while ((m = mbufq_dequeue(&sc->sc_snd)) != NULL) {
		ni = (struct ieee80211_node *)m->m_pkthdr.rcvif;
		ieee80211_free_node(ni);
		m_freem(m);
	}
}

struct athn_usb_tx_data *
athn_usb_tx_getbuf(struct athn_usb_softc *usc)
{
//	struct athn_softc *sc = &usc->sc_sc;
	struct athn_usb_tx_data *bf;

	bf = STAILQ_FIRST(&usc->usc_tx_inactive);
	if (bf != NULL)
		STAILQ_REMOVE_HEAD(&usc->usc_tx_inactive, next);
	else
		bf = NULL;
	return (bf);
}

/*
 * Otus gets and frees the buffer from usc_tx_active, but I'm making this more of a passthrough
 */
int
athn_usb_raw_xmit(struct ieee80211_node *ni, struct mbuf *m, const struct ieee80211_bpf_params *params)
{
	struct ieee80211com *ic = ni->ni_ic;
	struct athn_usb_softc *usc = ic->ic_softc;
	struct athn_softc *sc = &usc->sc_sc;
	struct athn_usb_tx_data *bf = NULL;
	int error = 0;

//	printf("raw xmit\n");

	ATHN_LOCK(sc);
	/* The device is down or being stopped, see athn_usb_stop(). */
	if (sc->sc_running == 0) {
		error = ENETDOWN;
		goto error;
	}

	/*
	 * Taken off usc->usc_tx_inactive
	 * Added into usc->usc_tx_pending in athn_usb_tx which does the USB transfer
	 * Consumed and and placed back into inactive in athn_usb_data_tx_callback
	 */
	bf = athn_usb_tx_getbuf(usc);
	if (bf == NULL) {
		error = ENOBUFS;
		goto error;
	}
	if (athn_usb_tx(usc, ni, m, bf, params) != 0) {
		printf("athn_usb_tx fails!\n");
		error = EIO;
		goto error;
	}
	ATHN_UNLOCK(sc);
	return (0);

error:
	if (bf)
		athn_usb_tx_freebuf(usc, bf);
	ATHN_UNLOCK(sc);
	/* net80211 releases the node reference when this fails. */
	m_freem(m);
	return error;
}

int
athn_usb_open_pipes(struct athn_usb_softc *usc, device_t dev)
{
	struct athn_softc *sc = &usc->sc_sc;
	struct usb_attach_arg *uaa = device_get_ivars(dev);
	int error;
	int isize;
	uint8_t iface_index = ATHN_IFACE_INDEX;
	int ret = ENXIO;

	error = usbd_transfer_setup(uaa->device, &iface_index, usc->usc_xfer,
		athn_config_common, ATHN_N_TRANSFERS, sc, &sc->sc_mtx);
	if (error) {
		device_printf(dev, "could not allocate USB transfers, "
			"err=%s\n", usbd_errstr(error));
			ret = ENXIO;
			return (ret);
	}

	// OpenBSD side has this getting the max size manually
	//
	//ed = usbd_get_endpoint_descriptor(usc->sc_iface, AR_PIPE_RX_INTR);
	//isize = UGETW(ed->wMaxPacketSize);

	//
	//

	isize = 1 * 64; // Currently hard-coding this value
	usc->ibuflen = isize;
	usc->ibuf = malloc(isize, M_USBDEV, M_WAITOK);

//	ATHN_LOCK(sc);
	// Commenting out after wireshark analysis
//	usbd_transfer_start(usc->usc_xfer[ATHN_RX_INTR]);
//	usbd_transfer_start(usc->usc_xfer[ATHN_RX_DATA]);
//	usbd_transfer_start(usc->usc_xfer[ATHN_TX_INTR]);
//	usbd_transfer_start(usc->usc_xfer[ATHN_TX_DATA]);
//	ATHN_UNLOCK(sc);

	return 0;
}

void
athn_usb_close_pipes(struct athn_usb_softc *usc)
{
	usbd_transfer_unsetup(usc->usc_xfer, ATHN_N_TRANSFERS);
	/* No transfer uses it anymore, see athn_usb_open_pipes(). */
	free(usc->ibuf, M_USBDEV);
	usc->ibuf = NULL;
}

int
athn_usb_alloc_rx_list(struct athn_usb_softc *usc)
{
	struct athn_softc *sc = &usc->sc_sc;
	struct athn_usb_bulk_rx_data *data;
	int i, error = 0;

	for (i = 0; i < ATHN_USB_RX_LIST_COUNT; i++) {
		data = &usc->rx_data[i];

		data->usc = usc;	/* Backpointer for callbacks. */
		data->m = NULL;
		data->ni = NULL;
		data->buf = malloc(ATHN_USB_RXBUFSZ, M_USBDEV, M_NOWAIT);
		if (data->buf == NULL) {
			device_printf(sc->sc_dev, "could not allocate xfer buffer\n");
			error = ENOMEM;
			break;
		}
	}

	if (error != 0)
		athn_usb_free_rx_list(usc);

	STAILQ_INIT(&usc->usc_rx_active);
	STAILQ_INIT(&usc->usc_rx_inactive);

	for (i = 0; i < ATHN_USB_RX_LIST_COUNT; i++) {
		STAILQ_INSERT_HEAD(&usc->usc_rx_inactive, &usc->rx_data[i], next);
	}
	return (error);
}

void
athn_usb_free_rx_list(struct athn_usb_softc *usc)
{
	struct athn_usb_bulk_rx_data *data;
	int i;

	/* NB: Caller must abort pipe first. */
	for (i = 0; i < ATHN_USB_RX_LIST_COUNT; i++) {
		data = &usc->rx_data[i];
		/*
		 * Clear the pointers, since a failed athn_usb_alloc_rx_list()
		 * calls this and then detach calls it again.
		 */
		free(data->buf, M_USBDEV);
		data->buf = NULL;
		if (data->ni != NULL)
			ieee80211_free_node(data->ni);
		data->ni = NULL;
	}
}

int
athn_usb_alloc_tx_list(struct athn_usb_softc *usc)
{
	struct athn_softc *sc = &usc->sc_sc;
	struct athn_usb_tx_data *data;
	int i, error = 0;

	for (i = 0; i < ATHN_USB_TX_LIST_COUNT; i++) {
		data = &usc->tx_data[i];

		data->usc = usc;	/* Backpointer for callbacks. */
		data->m = NULL;
		data->ni = NULL;
		data->buf = malloc(ATHN_USB_TXBUFSZ, M_USBDEV, M_NOWAIT);
		if (data->buf == NULL) {
			device_printf(sc->sc_dev, "could not allocate xfer buffer\n");
			error = ENOMEM;
			break;
		}
	}

	if (error != 0)
		athn_usb_free_tx_list(usc);

	STAILQ_INIT(&usc->usc_tx_active);
	STAILQ_INIT(&usc->usc_tx_pending);
	STAILQ_INIT(&usc->usc_tx_inactive);

	for (i = 0; i < ATHN_USB_TX_LIST_COUNT; i++) {
		STAILQ_INSERT_HEAD(&usc->usc_tx_inactive, &usc->tx_data[i], next);
	}
	return (error);
}

void
athn_usb_free_tx_list(struct athn_usb_softc *usc)
{
	struct athn_usb_tx_data *data;
	int i;

	/* NB: Caller must abort pipe first. */
	for (i = 0; i < ATHN_USB_TX_LIST_COUNT; i++) {
		data = &usc->tx_data[i];
		/* Cleared for the same reason as in athn_usb_free_rx_list(). */
		free(data->buf, M_USBDEV);
		data->buf = NULL;
	}
#if 0
	int i;

	/* NB: Caller must abort pipe first. */
	for (i = 0; i < ATHN_USB_TX_LIST_COUNT; i++) {
		if (usc->tx_data[i].xfer != NULL)
			usbd_free_xfer(usc->tx_data[i].xfer);
		usc->tx_data[i].xfer = NULL;
	}
#endif
}

int
athn_usb_alloc_tx_cmd(struct athn_usb_softc *usc)
{
	struct athn_usb_tx_data *data = &usc->tx_cmd;

	data->usc = usc;	/* Backpointer for callbacks. */

	data->xfer = malloc(ATHN_USB_TXBUFSZ, M_USBDEV, M_NOWAIT | M_ZERO);
	if (data->xfer == NULL) {
		printf(": could not allocate xfer\n");
		return (ENOMEM);
	}

	data->buf = malloc(ATHN_USB_TXCMDSZ, M_USBDEV, M_NOWAIT | M_ZERO);
	if (data->buf == NULL) {
		printf(": could not allocate xfer buffer\n");
		return (ENOMEM);
	}
	return (0);
}

void
athn_usb_free_tx_cmd(struct athn_usb_softc *usc)
{
	/*
	 * Both come from malloc() in athn_usb_alloc_tx_cmd(). The xfer field
	 * holds a plain buffer here, not a USB transfer.
	 */
	free(usc->tx_cmd.buf, M_USBDEV);
	usc->tx_cmd.buf = NULL;
	free(usc->tx_cmd.xfer, M_USBDEV);
	usc->tx_cmd.xfer = NULL;
}

void
athn_cmdq_cb(void *arg, int pending)
{
	struct athn_usb_softc *usc = arg;
	struct athn_softc *sc = &usc->sc_sc;
	struct athn_usb_host_cmd_ring *ring = &usc->cmdq;
	struct athn_usb_host_cmd *cmd;

	ATHN_CMDQ_LOCK(sc);
	while (ring->next != ring->cur) {
		cmd = &ring->cmd[ring->next];
		ATHN_CMDQ_UNLOCK(sc);
		/* Invoke callback. */
		cmd->cb(usc, cmd->data);
		ATHN_CMDQ_LOCK(sc);
		ring->queued--;
		ring->next = (ring->next + 1) % ATHN_USB_HOST_CMD_RING_COUNT;
	}
	ATHN_CMDQ_UNLOCK(sc);
}

/* Might move this to athn_do_async */
void
athn_usb_do_async(struct athn_usb_softc *usc,
    void (*cb)(struct athn_usb_softc *, void *), void *arg, int len)
{
	struct athn_softc *sc = (struct athn_softc *)usc;
	struct athn_usb_host_cmd_ring *ring = &usc->cmdq;
	struct athn_usb_host_cmd *cmd;
	int queued;

	ATHN_CMDQ_LOCK(sc);

	if (ring->queued == ATHN_USB_HOST_CMD_RING_COUNT) {
		device_printf(sc->sc_dev, "host cmd queue overrun\n");
		ATHN_CMDQ_UNLOCK(sc);
		return;
	}

	cmd = &ring->cmd[ring->cur];
	cmd->cb = cb;
	KASSERT(len <= sizeof(cmd->data), ("athn_usb_do_async received overflow data size"));
	memcpy(cmd->data, arg, len);
	ring->cur = (ring->cur + 1) % ATHN_USB_HOST_CMD_RING_COUNT;
	queued = ++ring->queued;
	ATHN_CMDQ_UNLOCK(sc);

	/*
	 * If there is no pending command already, schedule a task. It runs
	 * on taskqueue_thread, because athn_usb_stop() drains it and may run
	 * in a task of the net80211 taskqueue.
	 */
	if (queued == 1)
		taskqueue_enqueue(taskqueue_thread, &usc->usc_task);

}

void
athn_usb_wait_async(struct athn_usb_softc *usc)
{
	/* Wait for all queued asynchronous commands to complete. */
	taskqueue_drain(taskqueue_thread, &usc->usc_task);
}

int
athn_usb_load_firmware(struct athn_usb_softc *usc)
{
	struct athn_softc *sc = &usc->sc_sc;
	usb_device_request_t req;
	char *ptr;
//	const struct firmware *fw;
	int mlen, size, error = 0;
	uint32_t addr;
	int retries;

	/* Determine which firmware image to load. */
	/*
	if (usc->flags & ATHN_USB_FLAG_AR7010) {
		dd = usbd_get_device_descriptor(usc->sc_udev);
		name = "athn-open-ar7010";
	} else {
		name = "athn-open-ar9271";
	}
	*/

	/* Read firmware image from the filesystem */
	ATHN_LOCK(sc);
	usc->usc_firmware = firmware_get(sc->fwname);
	ATHN_UNLOCK(sc);
	if (usc->usc_firmware == NULL) {
		device_printf(sc->sc_dev, "failed to load of file %s\n", sc->fwname);
		error = ENOENT;
		goto error;
//		return (ENOENT);
	}

	ptr = __DECONST(char *, usc->usc_firmware->data);
	addr = AR9271_FIRMWARE >> 8;
	req.bmRequestType = UT_WRITE_VENDOR_DEVICE;
	req.bRequest = AR_FW_DOWNLOAD;
	USETW(req.wIndex, 0);
	size = usc->usc_firmware->datasize;
	ATHN_LOCK(sc);
	while (size > 0) {
		mlen = MIN(size, 4096);

		USETW(req.wValue, addr);
		USETW(req.wLength, mlen);
		if (usbd_do_request_flags(usc->sc_udev, &sc->sc_mtx,
			&req, ptr, 0, NULL, 250) != 0) {
			error = EIO;
			break;
		}
		addr += mlen >> 8;
		ptr += mlen;
		size -= mlen;
	}
	ATHN_UNLOCK(sc);
	/* Do not let the FW_DOWNLOAD_COMP result below mask a failed download. */
	if (error != 0) {
		device_printf(sc->sc_dev, "firmware download failed\n");
		goto error;
	}

	addr = AR9271_FIRMWARE_TEXT >> 8;

	req.bmRequestType = UT_WRITE_VENDOR_DEVICE;
	req.bRequest = AR_FW_DOWNLOAD_COMP;
	USETW(req.wIndex, 0);
	USETW(req.wValue, addr);
	USETW(req.wLength, 0);
	usc->wait_msg_id = AR_HTC_MSG_READY;
	ATHN_LOCK(sc);
	error = usbd_do_request(usc->sc_udev, &sc->sc_mtx, &req, NULL);
	device_printf(sc->sc_dev, "FW_DOWNLOAD_COMP: %s\n",
	    usbd_errstr(error));
	/*
	 * From here on our firmware is (probably) executing, even if
	 * AR_HTC_MSG_READY gets lost, so make sure detach reboots it.
	 */
	if (error == 0)
		usc->flags |= ATHN_USB_FLAG_FW_RUNNING;
	usbd_transfer_start(usc->usc_xfer[ATHN_RX_INTR]);
	/*
	 * Linux (ath9k_hif_usb_dev_init) submits the bulk RX URBs right after
	 * the download, so EP2 is always polled, even if the interface never
	 * comes up. Without it, the warm reboot from a never-started target
	 * wedges the chip's USB on the next attach.
	 */
	usbd_transfer_start(usc->usc_xfer[ATHN_RX_DATA]);
	retries = 10;
	while (usbd_transfer_pending(usc->usc_xfer[ATHN_RX_INTR]) && retries--) {
		ATHN_UNLOCK(sc);
		pause("W", hz / 16);
		ATHN_LOCK(sc);
	}
	if (error == 0 && usc->wait_msg_id != 0) {
		error = cv_timedwait(&usc->cv_msg, &sc->sc_mtx, 2 * hz);
		/*
		 * After a warm reboot (driver reload) the target keeps its
		 * USB data toggles, while FreeBSD's xHCI driver resets ours to
		 * DATA0 whenever a pipe is (re)configured. On a mismatch the
		 * host ACKs and silently drops one IN packet, which here is
		 * AR_HTC_MSG_READY; the toggles are back in sync after that.
		 * So do not fail on a lost READY: htc_setup's connect-service
		 * exchange (with retry) tells us whether the target is alive.
		 */
		if (error == EWOULDBLOCK) {
			device_printf(sc->sc_dev, "no READY from target "
			    "(lost to a data toggle mismatch?), continuing\n");
			error = 0;
		}
		if (error) {
			ATHN_UNLOCK(sc);
			goto error;
		}
	}
	usc->wait_msg_id = 0;
	ATHN_UNLOCK(sc);

error:
	if (usc->usc_firmware) {
		firmware_put(usc->usc_firmware, FIRMWARE_UNLOAD);
		usc->usc_firmware = NULL;
	}
//	if (error != 0)
//		device_printf(sc->sc_dev, "%s: %s: error=%d\n", __func__, name, error);
	return error;
}

int
athn_usb_htc_msg(struct athn_usb_softc *usc, uint16_t msg_id, void *buf,
    int len)
{
	struct athn_softc *sc = &usc->sc_sc;
	struct athn_usb_tx_data *data = &usc->tx_cmd;
	struct ar_htc_frame_hdr *htc;
	struct ar_htc_msg_hdr *msg;

	/* Lock done in athn_usb_htc_connect_svc and athn_usb_htc_setup */
	ATHN_LOCK_ASSERT(sc);

	htc = (struct ar_htc_frame_hdr *)data->buf;
	memset(htc, 0, sizeof(*htc));
	htc->endpoint_id = 0;
	htc->payload_len = htobe16(sizeof(*msg) + len);

	msg = (struct ar_htc_msg_hdr *)&htc[1];
	msg->msg_id = htobe16(msg_id);

	memcpy(&msg[1], buf, len);

	/*
	 * FreeBSD addition, required because OpenBSD's xfer mechanism
	 * specifies the length during transfer, whereas FreeBSD's callback
	 * mechanism does not.
	 */
	data->buflen = sizeof(*htc) + sizeof(*msg) + len;

	usbd_transfer_start(usc->usc_xfer[ATHN_RX_INTR]);
	usbd_transfer_start(usc->usc_xfer[ATHN_TX_INTR]);
	while (usbd_transfer_pending(usc->usc_xfer[ATHN_TX_INTR])) {
		ATHN_UNLOCK(sc);
		pause("Farhan was here", hz / 16);
		ATHN_LOCK(sc);
	}

	return 0;
}

/*
 * Equivalent of Linux ath9k_hif_usb_reboot(): write the raw 32-bit word
 * 0xffffffff to the register-out interrupt pipe (EP 0x04, Linux
 * USB_REG_OUT_PIPE == AR_PIPE_TX_INTR). No HTC/WMI header: the firmware
 * matches the bare word and jumps back to the ROM bootloader, so the next
 * attach can download firmware again.
 *
 * Mutex entry state: Locked. USB transfers must still be set up.
 */
static void
athn_usb_reboot(struct athn_usb_softc *usc)
{
	struct athn_softc *sc = &usc->sc_sc;
	struct athn_usb_tx_data *data = &usc->tx_cmd;
	uint32_t cmd = ATHN_USB_REBOOT_CMD;
	int ntries;

	ATHN_LOCK_ASSERT(sc);

	/* Do not clobber tx_cmd while a WMI command is still in flight. */
	for (ntries = 0; usc->wait_cmd_id != 0 && ntries < 10; ntries++)
		cv_timedwait(&usc->cv_cmd, &sc->sc_mtx, hz / 10);

	memcpy(data->buf, &cmd, sizeof(cmd));
	data->buflen = sizeof(cmd);

	usbd_transfer_start(usc->usc_xfer[ATHN_TX_INTR]);
	for (ntries = 0; ntries < 20 &&
	    usbd_transfer_pending(usc->usc_xfer[ATHN_TX_INTR]); ntries++) {
		ATHN_UNLOCK(sc);
		pause("athnrb", hz / 20);
		ATHN_LOCK(sc);
	}
	if (usbd_transfer_pending(usc->usc_xfer[ATHN_TX_INTR]))
		device_printf(sc->sc_dev, "firmware reboot command timed out\n");
	else
		device_printf(sc->sc_dev, "firmware reboot command sent\n");

	usc->flags &= ~ATHN_USB_FLAG_FW_RUNNING;
}

int
athn_usb_htc_setup(struct athn_usb_softc *usc)
{
	struct athn_softc *sc = &usc->sc_sc;
	struct ar_htc_msg_config_pipe cfg;
	int error;

	/*
	 * Connect WMI services to USB pipes.
	 */
	error = athn_usb_htc_connect_svc(usc, AR_SVC_WMI_CONTROL,
	    AR_PIPE_TX_INTR, AR_PIPE_RX_INTR, &usc->ep_ctrl);
	if (error != 0) {
		return (error);
	}
	error = athn_usb_htc_connect_svc(usc, AR_SVC_WMI_BEACON,
	    AR_PIPE_TX_DATA, AR_PIPE_RX_DATA, &usc->ep_bcn);
	if (error != 0)
		return (error);
	error = athn_usb_htc_connect_svc(usc, AR_SVC_WMI_CAB,
	    AR_PIPE_TX_DATA, AR_PIPE_RX_DATA, &usc->ep_cab);
	if (error != 0)
		return (error);
	error = athn_usb_htc_connect_svc(usc, AR_SVC_WMI_UAPSD,
	    AR_PIPE_TX_DATA, AR_PIPE_RX_DATA, &usc->ep_uapsd);
	if (error != 0)
		return (error);
	error = athn_usb_htc_connect_svc(usc, AR_SVC_WMI_MGMT,
	    AR_PIPE_TX_DATA, AR_PIPE_RX_DATA, &usc->ep_mgmt);
	if (error != 0)
		return (error);
	error = athn_usb_htc_connect_svc(usc, AR_SVC_WMI_DATA_BE,
	    AR_PIPE_TX_DATA, AR_PIPE_RX_DATA, &usc->ep_data[WME_AC_BE]);
	if (error != 0)
		return (error);
	error = athn_usb_htc_connect_svc(usc, AR_SVC_WMI_DATA_BK,
	    AR_PIPE_TX_DATA, AR_PIPE_RX_DATA, &usc->ep_data[WME_AC_BK]);
	if (error != 0)
		return (error);
	error = athn_usb_htc_connect_svc(usc, AR_SVC_WMI_DATA_VI,
	    AR_PIPE_TX_DATA, AR_PIPE_RX_DATA, &usc->ep_data[WME_AC_VI]);
	if (error != 0)
		return (error);
	error = athn_usb_htc_connect_svc(usc, AR_SVC_WMI_DATA_VO,
	    AR_PIPE_TX_DATA, AR_PIPE_RX_DATA, &usc->ep_data[WME_AC_VO]);
	if (error != 0)
		return (error);

	/* Set credits for WLAN Tx pipe. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.pipe_id = UE_GET_ADDR(AR_PIPE_TX_DATA);
	cfg.credits = (usc->flags & ATHN_USB_FLAG_AR7010) ? 45 : 33;
	usc->wait_msg_id = AR_HTC_MSG_CONF_PIPE_RSP;
	// XXX Come back to this maybe?
	ATHN_LOCK(sc);
	error = athn_usb_htc_msg(usc, AR_HTC_MSG_CONF_PIPE, &cfg, sizeof(cfg));
	if (error == 0 && usc->wait_msg_id != 0)
		error = cv_timedwait(&usc->cv_msg, &sc->sc_mtx, hz);
	ATHN_UNLOCK(sc);
	usc->wait_msg_id = 0;
	if (error != 0) {
		return (error);
	}

	ATHN_LOCK(sc);
	error = athn_usb_htc_msg(usc, AR_HTC_MSG_SETUP_COMPLETE, NULL, 0);
	ATHN_UNLOCK(sc);
	if (error != 0) {
		device_printf(sc->sc_dev, "could not complete setup\n");
		return (error);
	}
	return (0);
}

int
athn_usb_htc_connect_svc(struct athn_usb_softc *usc, uint16_t svc_id,
    uint8_t ul_pipe, uint8_t dl_pipe, uint8_t *endpoint_id)
{
	struct athn_softc *sc = &usc->sc_sc;
	struct ar_htc_msg_conn_svc msg;
	struct ar_htc_msg_conn_svc_rsp rsp;
	int error;

	memset(&msg, 0, sizeof(msg));
	msg.svc_id = htobe16(svc_id);
	msg.dl_pipeid = UE_GET_ADDR(dl_pipe);
	msg.ul_pipeid = UE_GET_ADDR(ul_pipe);
	usc->msg_conn_svc_rsp = &rsp;

	/*
	 * Diagnostic retry: after a warm reboot the target's EP4 data toggle
	 * may not match ours; the device then ACKs and silently drops the
	 * first OUT packet (which also re-syncs the toggle). If the first
	 * request gets no response, send it once more.
	 */
	ATHN_LOCK(sc);
	for (int try = 0; try < 2; try++) {
		usc->wait_msg_id = AR_HTC_MSG_CONN_SVC_RSP;
		error = athn_usb_htc_msg(usc, AR_HTC_MSG_CONN_SVC, &msg,
		    sizeof(msg));
		if (error == 0 && usc->wait_msg_id != 0)
			error = cv_timedwait(&usc->cv_msg, &sc->sc_mtx, 2 * hz);
		if (error != EWOULDBLOCK)
			break;
		device_printf(sc->sc_dev,
		    "no response to connect svc 0x%04x (try %d)\n", svc_id, try);
	}
	ATHN_UNLOCK(sc);
	usc->wait_msg_id = 0;
	if (error != 0) {
//		printf("%s: error waiting for service %d connection\n",
//		    usc->usb_dev.dv_xname, svc_id);
		return (error);
	}
	if (rsp.status != AR_HTC_SVC_SUCCESS) {
		device_printf(sc->sc_dev, "service %d connection failed, error %d\n",  svc_id, rsp.status);
		return (EIO);
	}
//	DPRINTF(("service %d successfully connected to endpoint %d\n",
//	    svc_id, rsp.endpoint_id));

	/* Return endpoint id. */
	*endpoint_id = rsp.endpoint_id;
	return (0);
#if 0
#endif
}

/*
 * Return WMI command string
 */
static char *
athn_usb_wmi_cmd_str(uint16_t cmd_id)
{
	char *cmd_str = NULL;

	switch(cmd_id) {
	case AR_WMI_CMD_ECHO:
		cmd_str = "AR_WMI_CMD_ECHO";
		break;
	case AR_WMI_CMD_ACCESS_MEMORY:
		cmd_str = "AR_WMI_CMD_ACCESS_MEMORY";
		break;
	case AR_WMI_GET_FW_VERSION:
		cmd_str = "AR_WMI_GET_FW_VERSION";
		break;
	case AR_WMI_CMD_DISABLE_INTR:
		cmd_str = "AR_WMI_CMD_DISABLE_INTR";
		break;
	case AR_WMI_CMD_ENABLE_INTR:
		cmd_str = "AR_WMI_CMD_ENABLE_INTR";
		break;
	case AR_WMI_CMD_ATH_INIT:
		cmd_str = "AR_WMI_CMD_ATH_INIT";
		break;
	case AR_WMI_CMD_ABORT_TXQ:
		cmd_str = "AR_WMI_CMD_ABORT_TXQ";
		break;
	case AR_WMI_CMD_STOP_TX_DMA:
		cmd_str = "AR_WMI_CMD_STOP_TX_DMA";
		break;
	case AR_WMI_CMD_ABORT_TX_DMA:
		cmd_str = "AR_WMI_CMD_ABORT_TX_DMA";
		break;
	case AR_WMI_CMD_DRAIN_TXQ:
		cmd_str = "AR_WMI_CMD_DRAIN_TXQ";
		break;
	case AR_WMI_CMD_DRAIN_TXQ_ALL:
		cmd_str = "AR_WMI_CMD_DRAIN_TXQ_ALL";
		break;
	case AR_WMI_CMD_START_RECV:
		cmd_str = "AR_WMI_CMD_START_RECV";
		break;
	case AR_WMI_CMD_STOP_RECV:
		cmd_str = "AR_WMI_CMD_STOP_RECV";
		break;
	case AR_WMI_CMD_FLUSH_RECV:
		cmd_str = "AR_WMI_CMD_FLUSH_RECV";
		break;
	case AR_WMI_CMD_SET_MODE:
		cmd_str = "AR_WMI_CMD_SET_MODE";
		break;
	case AR_WMI_CMD_NODE_CREATE:
		cmd_str = "AR_WMI_CMD_NODE_CREATE";
		break;
	case AR_WMI_CMD_NODE_REMOVE:
		cmd_str = "AR_WMI_CMD_NODE_REMOVE";
		break;
	case AR_WMI_CMD_VAP_REMOVE:
		cmd_str = "AR_WMI_CMD_VAP_REMOVE";
		break;
	case AR_WMI_CMD_VAP_CREATE:
		cmd_str = "AR_WMI_CMD_VAP_CREATE";
		break;
	case AR_WMI_CMD_REG_READ:
		cmd_str = "AR_WMI_CMD_REG_READ";
		break;
	case AR_WMI_CMD_REG_WRITE:
		cmd_str = "AR_WMI_CMD_REG_WRITE";
		break;
	case AR_WMI_CMD_RC_STATE_CHANGE:
		cmd_str = "AR_WMI_CMD_RC_STATE_CHANGE";
		break;
	case AR_WMI_CMD_RC_RATE_UPDATE:
		cmd_str = "AR_WMI_CMD_RC_RATE_UPDATE";
		break;
	case AR_WMI_CMD_TARGET_IC_UPDATE:
		cmd_str = "AR_WMI_CMD_TARGET_IC_UPDATE";
		break;
	case AR_WMI_CMD_TX_AGGR_ENABLE:
		cmd_str = "AR_WMI_CMD_TX_AGGR_ENABLE";
		break;
	case AR_WMI_CMD_TGT_DETACH:
		cmd_str = "AR_WMI_CMD_TGT_DETACH";
		break;
	case AR_WMI_CMD_NODE_UPDATE:
		cmd_str = "AR_WMI_CMD_NODE_UPDATE";
		break;
	case AR_WMI_CMD_INT_STATS:
		cmd_str = "AR_WMI_CMD_INT_STATS";
		break;
	case AR_WMI_CMD_TX_STATS:
		cmd_str = "AR_WMI_CMD_TX_STATS";
		break;
	case AR_WMI_CMD_RX_STATS:
		cmd_str = "AR_WMI_CMD_RX_STATS";
		break;
	case AR_WMI_CMD_BITRATE_MASK:
		cmd_str = "AR_WMI_CMD_BITRATE_MASK";
		break;
	case AR_WMI_CMD_REG_RMW:
		cmd_str = "AR_WMI_CMD_REG_RMW";
		break;
	default:
		cmd_str = "unknown";
		break;
	}

	return cmd_str;
}

/*
 * Mutex entry state: Locked
 */
int
athn_usb_wmi_xcmd(struct athn_usb_softc *usc, uint16_t cmd_id, void *ibuf,
    int ilen, void *obuf)
{
	struct athn_usb_tx_data *data = &usc->tx_cmd;
	struct athn_softc *sc = &usc->sc_sc;
	struct ar_htc_frame_hdr *htc;
	struct ar_wmi_cmd_hdr *wmi;
	int error;

	/* The device is gone, see athn_usb_gone(). */
	if (!sc->sc_attached)
		return (ENXIO);
	while (usc->wait_cmd_id) {
		/*
		 * The previous USB transfer is not done yet. We can't use
		 * data->xfer until it is done or we'll cause major confusion
		 * in the USB stack.
		 */
		/* Wait 1 second at most */
		error = cv_timedwait(&usc->cv_msg, &sc->sc_mtx, ATHN_USB_CMD_TIMEOUT);

		if (!sc->sc_attached)
			return (ENXIO);
	}

	htc = (struct ar_htc_frame_hdr *)data->buf;
	memset(htc, 0, sizeof(*htc));
	htc->endpoint_id = usc->ep_ctrl;
	htc->payload_len = htobe16(sizeof(*wmi) + ilen);

	wmi = (struct ar_wmi_cmd_hdr *)&htc[1];
	wmi->cmd_id = htobe16(cmd_id);
	usc->wmi_seq_no++;
	wmi->seq_no = htobe16(usc->wmi_seq_no);

	memcpy(&wmi[1], ibuf, ilen);

	data->buflen = sizeof(*htc) + sizeof(*wmi) + ilen;

	// Already locked
	usbd_transfer_start(usc->usc_xfer[ATHN_TX_INTR]);

	usc->obuf = obuf;
	usc->wait_cmd_id = cmd_id;
	/*
	 * Wait for WMI command complete interrupt. In case it does not fire
	 * wait until the USB transfer times out to avoid racing the transfer.
	 */
//	printf("msleep wait_cmd_id %d\n", __LINE__);
	error = cv_timedwait(&usc->cv_cmd, &sc->sc_mtx, ATHN_USB_CMD_TIMEOUT);
//	error = msleep(&usc->wait_cmd_id, &sc->sc_mtx, 0, "athnwmi", ATHN_USB_CMD_TIMEOUT);

	if (error == EWOULDBLOCK) {
		device_printf(sc->sc_dev, "firmware command time out: %s (0x%x)\n",
		    athn_usb_wmi_cmd_str(cmd_id),
		    cmd_id);
		error = ETIMEDOUT;
		athn_usb_gone(usc, "command time out");
	} else if (!sc->sc_attached) {
		/* athn_usb_gone() ended the wait, no reply came. */
		error = ENXIO;
	}

	/*
	 * Both the WMI command and transfer are done or have timed out.
	 * Allow other threads to enter this function and use data->xfer.
	 */
	usc->wait_cmd_id = 0;
	cv_broadcast(&usc->cv_cmd);

	return (error);
}

int
athn_usb_read_rom(struct athn_softc *sc)
{
	struct athn_usb_softc *usc = (struct athn_usb_softc *)sc;
	uint32_t addrs[8], vals[8], addr;
	uint16_t *eep;
	int i, j, error;

	/* Read EEPROM by blocks of 16 bytes. */
	eep = sc->eep;
	addr = AR_EEPROM_OFFSET(sc->eep_base);
	for (i = 0; i < sc->eep_size / 16; i++) {
		for (j = 0; j < 8; j++, addr += 4)
			addrs[j] = htobe32(addr);
		error = athn_usb_wmi_xcmd(usc, AR_WMI_CMD_REG_READ,
		    addrs, sizeof(addrs), vals);
		if (error != 0)
			break;
		for (j = 0; j < 8; j++)
			*eep++ = htobe32(vals[j]);
	}
	return (error);
}

uint32_t
athn_usb_read(struct athn_softc *sc, uint32_t addr)
{
	struct athn_usb_softc *usc = (struct athn_usb_softc *)sc;
	uint32_t val;
	int error;

	/* Flush pending writes for strict consistency. */
	athn_usb_write_barrier(sc);

	addr = htobe32(addr);
	error = athn_usb_wmi_xcmd(usc, AR_WMI_CMD_REG_READ,
	    &addr, sizeof(addr), &val);
	if (error != 0) {
		/*
		 * No print_kernel_stack() here: stack_print() resolves symbols
		 * under kld_sx (shared), which panics ("excl->share") when this
		 * runs from detach during kldunload, which holds kld_sx exclusively.
		 */
		if (sc->sc_attached)
			printf("Returning 0xdeadbeef\n");
		return (0xdeadbeef);
	}

	return (htobe32(val));
}

void
athn_usb_write(struct athn_softc *sc, uint32_t addr, uint32_t val)
{
	struct athn_usb_softc *usc = (struct athn_usb_softc *)sc;

	usc->wbuf[usc->wcount].addr = htobe32(addr);
	usc->wbuf[usc->wcount].val  = htobe32(val);
	if (++usc->wcount == AR_MAX_WRITE_COUNT)
		athn_usb_write_barrier(sc);
}

void
athn_usb_write_barrier(struct athn_softc *sc)
{
	struct athn_usb_softc *usc = (struct athn_usb_softc *)sc;

	if (usc->wcount == 0)
		return;	/* Nothing to write. */

	(void)athn_usb_wmi_xcmd(usc, AR_WMI_CMD_REG_WRITE,
	    usc->wbuf, usc->wcount * sizeof(usc->wbuf[0]), NULL);
	usc->wcount = 0;	/* Always flush buffer. */
}

#if 0
int
athn_usb_newstate(struct ieee80211vap *vap, enum ieee80211_state nstate,
    int arg)
{
	struct athn_usb_softc *usc = ic->ic_softc;
	struct athn_usb_cmd_newstate cmd;

	/* Do it in a process context. */
	//cmd.state = nstate;
	cmd.arg = arg;
	//athn_usb_do_async(usc, athn_usb_newstate_cb, &cmd, sizeof(cmd));
	return (0);
}
#endif

/*
 * The calibration timer cannot touch registers itself, because every USB
 * register access sleeps. It queues a task that does the work instead.
 */
void
athn_usb_calib_to(void *arg)
{
	struct athn_usb_softc *usc = arg;

	taskqueue_enqueue(taskqueue_thread, &usc->usc_calib_task);
}

void
athn_usb_calib_task(void *arg, int pending)
{
	struct athn_usb_softc *usc = arg;
	struct athn_softc *sc = &usc->sc_sc;
	struct ieee80211com *ic = &sc->sc_ic;

	ATHN_LOCK(sc);
	if (usc->usc_calib_on == 0) {
		ATHN_UNLOCK(sc);
		return;
	}
	/* Skip while scanning, since the radio may be on another channel. */
	if ((ic->ic_flags & IEEE80211_F_SCAN) == 0)
		athn_periodic_calib(sc);
	callout_reset(&sc->calib_to, ATHN_CALIB_INTERVAL, athn_usb_calib_to,
	    usc);
	ATHN_UNLOCK(sc);
}

/*
 * Start periodic calibration after association, as athn_newstate() does
 * for PCI devices.
 */
void
athn_usb_calib_start(struct athn_usb_softc *usc)
{
	struct athn_softc *sc = &usc->sc_sc;

	ATHN_LOCK_ASSERT(sc);

	if (sc->sup_calib_mask != 0) {
		memset(&sc->calib, 0, sizeof(sc->calib));
		sc->cur_calib_mask = sc->sup_calib_mask;
		sc->ops.do_calib(sc);
	}
	sc->iqcal_ticks = ticks;
	athn_start_noisefloor_calib(sc, 1);
	usc->usc_calib_on = 1;
	callout_reset(&sc->calib_to, ATHN_CALIB_INTERVAL, athn_usb_calib_to,
	    usc);
}

int
athn_usb_newstate(struct ieee80211vap *vap, enum ieee80211_state nstate,
    int arg)
{
	struct athn_vap *avp = (struct athn_vap *)vap;
	struct ieee80211com *ic = vap->iv_ic;
	struct athn_softc *sc = ic->ic_softc;
	struct athn_usb_softc *usc = (struct athn_usb_softc *)sc;
	enum ieee80211_state ostate;
	uint32_t reg, imask;
	int error = 0;

//	timeout_del(&sc->calib_to);

	IEEE80211_UNLOCK(ic);
	ATHN_LOCK(sc);
	ostate = vap->iv_state;

	/* Calibration only runs in RUN. A queued task sees this and exits. */
	usc->usc_calib_on = 0;
	callout_stop(&sc->calib_to);

	switch(ostate) {
	case IEEE80211_S_RUN:
		if (vap->iv_opmode == IEEE80211_M_STA) {
			athn_usb_remove_node(usc, vap->iv_bss);
			reg = AR_READ(sc, AR_RX_FILTER);
			reg = (reg & ~AR_RX_FILTER_MYBEACON) |
			    AR_RX_FILTER_BEACON;
			AR_WRITE(sc, AR_RX_FILTER, reg);
			AR_WRITE_BARRIER(sc);
		}
		break;
	case IEEE80211_S_INIT:
	case IEEE80211_S_SCAN:
	case IEEE80211_S_AUTH:
	case IEEE80211_S_ASSOC:
	case IEEE80211_S_CAC:
	case IEEE80211_S_SLEEP:
	default:
		break;
	}

	switch (nstate) {
	case IEEE80211_S_INIT:
		printf("nstate is IEEE80211_S_INIT\n");
		/*
		 * Vaps also go to INIT when they are deleted during detach,
		 * after athn_usb_stop() has powered the chip down. The LED is
		 * off then and the GPIO register cannot be read.
		 */
		if (sc->sc_running)
			athn_set_led(sc, 0);
		break;
	case IEEE80211_S_SCAN:
		printf("nstate is IEEE80211_S_SCAN\n");
		/* Make the LED blink while scanning. */
		athn_set_led(sc, !sc->led_state);
		printf("This is not complete IEEE80211_S_SCAN\n");
		error = athn_usb_switch_chan(sc, ic->ic_curchan, NULL);
		if (error)
			device_printf(sc->sc_dev, "could not switch to channel %d\n",
			    ieee80211_chan2ieee(ic, ic->ic_curchan));
		break;
	case IEEE80211_S_AUTH:
		printf("This is not complete IEEE80211_S_AUTH, but should at least trigger\n");
		athn_set_led(sc, 0);
		error = athn_usb_switch_chan(sc, ic->ic_curchan, NULL);
		if (error)
			device_printf(sc->sc_dev, "could not switch to channel %d\n",
			    ieee80211_chan2ieee(ic, ic->ic_curchan));
		break;
	case IEEE80211_S_ASSOC:
		break;
	case IEEE80211_S_RUN:

        	if (vap->iv_bss)
			printf("  Entering RUN with AP %6D\n", vap->iv_bss->ni_macaddr, ":");


		athn_set_led(sc, 1);

		if (vap->iv_opmode == IEEE80211_M_MONITOR)
			break;

		if (vap->iv_opmode == IEEE80211_M_STA) {
			/* Create node entry for our BSS */
			error = athn_usb_create_node(usc, vap->iv_bss);
			if (error)
				device_printf(sc->sc_dev, "could not update firmware station table\n");
		}
		athn_set_bss(sc, vap->iv_bss);
		athn_usb_wmi_cmd(usc, AR_WMI_CMD_DISABLE_INTR);
//#ifndef IEEE80211_STA_ONLY
		if (ic->ic_opmode == IEEE80211_M_HOSTAP) {
			printf("Not certain that this should be done here.\n");
			athn_usb_switch_chan(sc, ic->ic_curchan, NULL);
			athn_set_hostap_timers(sc);
			/* Enable software beacon alert interrupts. */
			imask = htobe32(AR_IMR_SWBA);
		} else
//#endif
		{
			athn_set_sta_timers(sc);
			/* Enable beacon miss interrupts. */
			imask = htobe32(AR_IMR_BMISS);

			/* Stop receiving beacons from other BSS. */
			reg = AR_READ(sc, AR_RX_FILTER);
			reg = (reg & ~AR_RX_FILTER_BEACON) |
			    AR_RX_FILTER_MYBEACON;
			AR_WRITE(sc, AR_RX_FILTER, reg);
			AR_WRITE_BARRIER(sc);
		}
		athn_usb_wmi_xcmd(usc, AR_WMI_CMD_ENABLE_INTR,
		    &imask, sizeof(imask), NULL);
		athn_usb_calib_start(usc);
		break;
	case IEEE80211_S_CSA:
	case IEEE80211_S_SLEEP:
	default:
		break;
	}

	ATHN_UNLOCK(sc);
	IEEE80211_LOCK(ic);

	return (avp->newstate(vap, nstate, arg));
}

void
athn_usb_newassoc(struct ieee80211_node *ni, int isnew)
{
	struct athn_node *an = (struct athn_node *)ni;
	struct ieee80211com *ic = ni->ni_ic;
	struct athn_usb_softc *usc = ic->ic_softc;
	struct ieee80211vap *vap = an->vap;
	printf("Working through %s...\n", __func__);

	if (vap->iv_opmode != IEEE80211_M_HOSTAP &&
	    vap->iv_state != IEEE80211_S_RUN)
		return;

	/* Update the node's supported rates in a process context. */
	ieee80211_ref_node(ni);
	athn_usb_do_async(usc, athn_usb_newassoc_cb, &ni, sizeof(ni));
}

void
athn_usb_newassoc_cb(struct athn_usb_softc *usc, void *arg)
{
	struct ieee80211_node *ni = *(void **)arg;
	struct athn_node *an = (struct athn_node *)ni;
	struct ieee80211vap *vap = an->vap;
	struct athn_softc *sc = &usc->sc_sc;

	ATHN_LOCK(sc);
	/* NB: Node may have left before we got scheduled. */
	if (sc->sc_running && vap->iv_state == IEEE80211_S_RUN &&
	    an->sta_index != ATHN_USB_NODE_NONE)
		(void)athn_usb_node_set_rates(usc, ni);
	ATHN_UNLOCK(sc);
	ieee80211_free_node(ni);
}

struct ieee80211_node *
athn_usb_node_alloc(struct ieee80211vap *vap, const uint8_t mac[IEEE80211_ADDR_LEN])
{
	struct ieee80211com *ic = vap->iv_ic;
	struct athn_softc *sc = ic->ic_softc;
	struct athn_node *an;

	an = malloc(sizeof(struct athn_node), M_80211_NODE, M_NOWAIT | M_ZERO);
	if (an == NULL) {
		device_printf(sc->sc_dev, "unable to allocate node\n");
		return NULL;
	}
	an->vap = vap;
	an->sta_index = ATHN_USB_NODE_NONE;
	return (struct ieee80211_node *)an;
}


#ifndef IEEE80211_STA_ONLY
void
athn_usb_count_active_sta(void *arg, struct ieee80211_node *ni)
{
	printf("%s unimplemented.\n", __func__);
#if 0
	int *nsta = arg;
	struct athn_node *an = (struct athn_node *)ni;

	if (an->sta_index == ATHN_USB_NODE_NONE)
		return;

	if ((ni->ni_state == IEEE80211_STA_AUTH ||
	    ni->ni_state == IEEE80211_STA_ASSOC) &&
	    ni->ni_inact < IEEE80211_INACT_MAX)
		(*nsta)++;
#endif
}

#endif

int
athn_usb_newauth(struct ieee80211com *ic, struct ieee80211_node *ni,
    int isnew, uint16_t seq)
{
	printf("%s unimplemented.\n", __func__);
	return 0;
#if 0
#ifndef IEEE80211_STA_ONLY
	struct athn_usb_softc *usc = ic->ic_softc;
	struct ifnet *ifp = &ic->ic_if;
	struct athn_node *an = (struct athn_node *)ni;
	int nsta;
	struct athn_usb_newauth_cb_arg arg;

	if (ic->ic_opmode != IEEE80211_M_HOSTAP)
		return 0;

	if (!isnew && an->sta_index != ATHN_USB_NODE_NONE) /* already in firmware table */
		return 0;

	/* Check if we have room in the firmware table. */
	nsta = 1; /* Account for default node. */
	ieee80211_iterate_nodes(ic, athn_usb_count_active_sta, &nsta);
	if (nsta >= AR_USB_MAX_STA) {
		if (ifp->if_flags & IFF_DEBUG)
			printf("%s: cannot authenticate station %s: firmware "
			    "table is full\n", usc->usb_dev.dv_xname,
			    ether_sprintf(ni->ni_macaddr));
		return ENOSPC;
	}

	/*
	 * In a process context, try to add this node to the
	 * firmware table and confirm the AUTH request.
	 */
	arg.ni = ieee80211_ref_node(ni);
	arg.seq = seq;
	athn_usb_do_async(usc, athn_usb_newauth_cb, &arg, sizeof(arg));
	return EBUSY;
#else
	return 0;
#endif /* IEEE80211_STA_ONLY */
#endif
}

void
athn_usb_node_free(struct ieee80211_node *ni)
{
	struct ieee80211com *ic = ni->ni_ic;
	struct athn_usb_softc *usc = ic->ic_softc;
	struct athn_node *an = (struct athn_node *)ni;

	/*
	 * Remove the node from the firmware table in a process context.
	 * Pass an index rather than the pointer which we will free.
	 */
	if (an->sta_index != ATHN_USB_NODE_NONE)
		athn_usb_do_async(usc, athn_usb_node_free_cb,
		    &an->sta_index, sizeof(an->sta_index));
	usc->node_free(ni);
}

void
athn_usb_node_free_cb(struct athn_usb_softc *usc, void *arg)
{
	printf("%s unimplemented.\n", __func__);
#if 0
	struct ieee80211com *ic = &usc->sc_sc.sc_ic;
	struct ifnet *ifp = &ic->ic_if;
	uint8_t sta_index = *(uint8_t *)arg;
	int error;

	error = athn_usb_wmi_xcmd(usc, AR_WMI_CMD_NODE_REMOVE,
	    &sta_index, sizeof(sta_index), NULL);
	if (error) {
		printf("%s: could not remove station %u from firmware table\n",
		    usc->usb_dev.dv_xname, sta_index);
		return;
	}
	usc->free_node_slots |= (1 << sta_index);
	if (ifp->if_flags & IFF_DEBUG)
		printf("%s: station %u removed from firmware table\n",
		    usc->usb_dev.dv_xname, sta_index);
#endif
}

int
athn_usb_ampdu_tx_start(struct ieee80211com *ic, struct ieee80211_node *ni,
    uint8_t tid)
{
	printf("%s unimplemented.\n", __func__);
	return 0;
#if 0
	struct athn_usb_softc *usc = ic->ic_softc;
	struct athn_node *an = (struct athn_node *)ni;
	struct athn_usb_aggr_cmd cmd;

	/* Do it in a process context. */
	cmd.sta_index = an->sta_index;
	cmd.tid = tid;
	athn_usb_do_async(usc, athn_usb_ampdu_tx_start_cb, &cmd, sizeof(cmd));
	return (0);
#endif
}

void
athn_usb_ampdu_tx_start_cb(struct athn_usb_softc *usc, void *arg)
{
	printf("%s unimplemented.\n", __func__);
#if 0
	struct athn_usb_aggr_cmd *cmd = arg;
	struct ar_htc_target_aggr aggr;

	memset(&aggr, 0, sizeof(aggr));
	aggr.sta_index = cmd->sta_index;
	aggr.tidno = cmd->tid;
	aggr.aggr_enable = 1;
	(void)athn_usb_wmi_xcmd(usc, AR_WMI_CMD_TX_AGGR_ENABLE,
	    &aggr, sizeof(aggr), NULL);
#endif
}

void
athn_usb_ampdu_tx_stop(struct ieee80211com *ic, struct ieee80211_node *ni,
    uint8_t tid)
{
	printf("%s unimplemented.\n", __func__);
#if 0
	struct athn_usb_softc *usc = ic->ic_softc;
	struct athn_node *an = (struct athn_node *)ni;
	struct athn_usb_aggr_cmd cmd;

	/* Do it in a process context. */
	cmd.sta_index = an->sta_index;
	cmd.tid = tid;
	athn_usb_do_async(usc, athn_usb_ampdu_tx_stop_cb, &cmd, sizeof(cmd));
#endif
}

void
athn_usb_ampdu_tx_stop_cb(struct athn_usb_softc *usc, void *arg)
{
	printf("%s unimplemented.\n", __func__);
#if 0
	struct athn_usb_aggr_cmd *cmd = arg;
	struct ar_htc_target_aggr aggr;

	memset(&aggr, 0, sizeof(aggr));
	aggr.sta_index = cmd->sta_index;
	aggr.tidno = cmd->tid;
	aggr.aggr_enable = 0;
	(void)athn_usb_wmi_xcmd(usc, AR_WMI_CMD_TX_AGGR_ENABLE,
	    &aggr, sizeof(aggr), NULL);
#endif
}

#ifndef IEEE80211_STA_ONLY
/* Try to find a node we can evict to make room in the firmware table. */
void
athn_usb_clean_nodes(void *arg, struct ieee80211_node *ni)
{
	printf("%s unimplemented.\n", __func__);
#if 0
	struct athn_usb_softc *usc = arg;
	struct ieee80211com *ic = &usc->sc_sc.sc_ic;
	struct athn_node *an = (struct athn_node *)ni;

	/*
	 * Don't remove the default node (used for management frames).
	 * Nodes which are not in the firmware table have ATHN_USB_NODE_NONE.
	 */
	if (an->sta_index == ATHN_USB_NODE_NONE)
		return;

	/* Remove non-associated nodes. */
	if (ni->ni_state != IEEE80211_STA_AUTH &&
	    ni->ni_state != IEEE80211_STA_ASSOC) {
		athn_usb_remove_node(usc, ni);
		return;
	}

	/*
	 * Kick off inactive associated nodes. This won't help
	 * immediately but will help if the new STA retries later.
	 */
	if (ni->ni_inact >= IEEE80211_INACT_MAX) {
		IEEE80211_SEND_MGMT(ic, ni, IEEE80211_FC0_SUBTYPE_DEAUTH,
		    IEEE80211_REASON_AUTH_EXPIRE);
		ieee80211_node_leave(ic, ni);
	}
#endif // End of the FreeBSD endif
}
#endif

int
athn_usb_create_node(struct athn_usb_softc *usc, struct ieee80211_node *ni)
{
	struct athn_softc *sc = &usc->sc_sc;
	struct athn_node *an = (struct athn_node *)ni;
	struct ar_htc_target_sta sta;
	int error, sta_index;

	ATHN_LOCK_ASSERT(sc);

	if (usc->free_node_slots == 0x00)
		return (ENOBUFS);

	sta_index = ffs(usc->free_node_slots) - 1;
	if (sta_index < 0 || sta_index >= AR_USB_MAX_STA)
		return (ENOSPC);

	/* Create node entry on target. */
	memset(&sta, 0, sizeof(sta));
	IEEE80211_ADDR_COPY(sta.macaddr, ni->ni_macaddr);
	IEEE80211_ADDR_COPY(sta.bssid, ni->ni_bssid);
	sta.sta_index = sta_index;
	sta.vif_index = ((struct athn_vap *)an->vap)->index;
	sta.maxampdu = 0xffff;
	if (ni->ni_flags & IEEE80211_NODE_HT)
		sta.flags |= htobe16(AR_HTC_STA_HT);
	error = athn_usb_wmi_xcmd(usc, AR_WMI_CMD_NODE_CREATE,
	    &sta, sizeof(sta), NULL);
	if (error != 0)
		return (error);
	an->sta_index = sta_index;
	usc->free_node_slots &= ~(1 << an->sta_index);

	device_printf(sc->sc_dev, "station %u (%6D) added to firmware table\n",
	    sta_index, ni->ni_macaddr, ":");

	return (athn_usb_node_set_rates(usc, ni));
}

int
athn_usb_node_set_rates(struct athn_usb_softc *usc, struct ieee80211_node *ni)
{
	struct athn_softc *sc = &usc->sc_sc;
	struct athn_node *an = (struct athn_node *)ni;
	struct ar_htc_target_rate rate;
	int i, j, maxmcs;

	ATHN_LOCK_ASSERT(sc);

	/* Setup supported rates, without the basic rate bit. */
	memset(&rate, 0, sizeof(rate));
	rate.sta_index = an->sta_index;
	rate.isnew = 1;
	for (i = 0, j = 0; i < ni->ni_rates.rs_nrates && j < AR_HTC_RATE_MAX;
	    i++)
		rate.lg_rates.rs_rates[j++] =
		    IEEE80211_RV(ni->ni_rates.rs_rates[i]);
	rate.lg_rates.rs_nrates = j;

	if (ni->ni_flags & IEEE80211_NODE_HT) {
		rate.capflags |= htobe32(AR_RC_HT_FLAG);
		/* Only offer MCS rates we have the Tx chains for. */
		maxmcs = 8 * sc->ntxchains;
		for (i = 0, j = 0; i < ni->ni_htrates.rs_nrates &&
		    j < AR_HTC_RATE_MAX; i++) {
			if (ni->ni_htrates.rs_rates[i] >= maxmcs)
				continue;
			rate.ht_rates.rs_rates[j++] = ni->ni_htrates.rs_rates[i];
		}
		rate.ht_rates.rs_nrates = j;

		if (maxmcs > 8 && j > 8)	/* dual-stream MIMO rates */
			rate.capflags |= htobe32(AR_RC_DS_FLAG);
		/* Use short GI if both sides support it, as Linux does. */
		if ((ni->ni_htcap & IEEE80211_HTCAP_SHORTGI20) &&
		    (ni->ni_vap->iv_flags_ht & IEEE80211_FHT_SHORTGI20))
			rate.capflags |= htobe32(AR_RC_SGI_FLAG);
	}

	return (athn_usb_wmi_xcmd(usc, AR_WMI_CMD_RC_RATE_UPDATE,
	    &rate, sizeof(rate), NULL));
}

int
athn_usb_remove_node(struct athn_usb_softc *usc, struct ieee80211_node *ni)
{
	struct athn_softc *sc = &usc->sc_sc;
	struct athn_node *an = (struct athn_node *)ni;
	int error;

	ATHN_LOCK_ASSERT(sc);

	/* Nothing to do for a node that is not in the firmware table. */
	if (an->sta_index == ATHN_USB_NODE_NONE)
		return (0);

	error = athn_usb_wmi_xcmd(usc, AR_WMI_CMD_NODE_REMOVE,
	    &an->sta_index, sizeof(an->sta_index), NULL);
	if (error != 0) {
		device_printf(sc->sc_dev, "could not remove station %u (%6D) "
		    "from firmware table\n", an->sta_index, ni->ni_macaddr, ":");
		return (error);
	}

	device_printf(sc->sc_dev, "station %u (%6D) removed from firmware table\n",
	    an->sta_index, ni->ni_macaddr, ":");

	usc->free_node_slots |= (1 << an->sta_index);
	an->sta_index = ATHN_USB_NODE_NONE;
	return (0);
}

void
athn_usb_rx_enable(struct athn_softc *sc)
{
	AR_WRITE(sc, AR_CR, AR_CR_RXE);
	AR_WRITE_BARRIER(sc);
}

/* I don't know what this does, but adding it here */
void
athn_usb_scan_mindwell(struct ieee80211_scan_state *ss)
{
}

/*
 * ic_set_channel handler. net80211 has already set ic_curchan.
 */
void
athn_usb_set_channel(struct ieee80211com *ic)
{
	struct athn_softc *sc = ic->ic_softc;
	int error;

	ATHN_LOCK(sc);
	/* athn_usb_init() tunes the radio when the device comes up. */
	if (sc->sc_running == 0) {
		ATHN_UNLOCK(sc);
		return;
	}
	error = athn_usb_switch_chan(sc, ic->ic_curchan, NULL);
	ATHN_UNLOCK(sc);
	if (error != 0)
		device_printf(sc->sc_dev, "could not switch to channel %d, "
		    "error %d\n", ieee80211_chan2ieee(ic, ic->ic_curchan), error);
}

/*
 * The firmware must stop Tx and Rx first, otherwise the RF bus grant
 * fails while frames are queued. If retuning fails, fall back
 * to a full reset. An error is returned only if the reset fails too.
 */
int
athn_usb_switch_chan(struct athn_softc *sc, struct ieee80211_channel *c,
    struct ieee80211_channel *extc)
{
	struct athn_usb_softc *usc = (struct athn_usb_softc *)sc;
	uint16_t mode;
	int error;

	ATHN_LOCK_ASSERT(sc);

	/* Nothing to do if the radio is already on this channel. */
	if (c == usc->sc_curchan && extc == sc->curchanext)
		return (0);

	/* The radio state is unknown until this function succeeds. */
	usc->sc_curchan = NULL;

	/* Disable interrupts. */
	error = athn_usb_wmi_cmd(usc, AR_WMI_CMD_DISABLE_INTR);
	if (error != 0)
		goto reset;
	/* Stop all Tx queues. */
	error = athn_usb_wmi_cmd(usc, AR_WMI_CMD_DRAIN_TXQ_ALL);
	if (error != 0)
		goto reset;
	/* Stop Rx. */
	error = athn_usb_wmi_cmd(usc, AR_WMI_CMD_STOP_RECV);
	if (error != 0)
		goto reset;

	/* If band or bandwidth changes, we need to do a full reset. */
	if (usc->sc_lastchanflags == 0 ||
	    c->ic_flags != usc->sc_lastchanflags ||
	    ((extc != NULL) ^ (sc->curchanext != NULL)))
		goto reset;

	error = athn_set_chan(sc, c, extc);
	if (error != 0)
		goto reset;
	if (AR_SREV_9271(sc))
		ar9271_load_ani(sc);
	goto tuned;

 reset:
	/* Retuning failed or is not possible, do a full reset. */
	device_printf(sc->sc_dev, "channel %d: full reset (error %d)\n",
	    ieee80211_chan2ieee(&sc->sc_ic, c), error);
	error = athn_hw_reset(sc, c, extc, 0);
	if (error != 0)
		return (error);
	error = athn_set_chan(sc, c, extc);
	if (error != 0)
		return (error);
	if (AR_SREV_9271(sc))
		ar9271_load_ani(sc);

 tuned:
	/* athn_set_chan() has already set the Tx power for this channel. */
	error = athn_usb_wmi_cmd(usc, AR_WMI_CMD_START_RECV);
	if (error != 0)
		return (error);
	athn_rx_start(sc);

	mode = htobe16(IEEE80211_IS_CHAN_2GHZ(c) ?
	    AR_HTC_MODE_11NG : AR_HTC_MODE_11NA);
	error = athn_usb_wmi_xcmd(usc, AR_WMI_CMD_SET_MODE,
	    &mode, sizeof(mode), NULL);
	if (error != 0)
		return (error);

	/* Re-enable interrupts. */
	error = athn_usb_wmi_cmd(usc, AR_WMI_CMD_ENABLE_INTR);
	if (error != 0)
		return (error);

	usc->sc_curchan = c;
	usc->sc_lastchanflags = c->ic_flags;
	return (0);
}

void
athn_usb_updateedca(struct ieee80211com *ic)
{
	printf("%s unimplemented.\n", __func__);
#if 0
	struct athn_usb_softc *usc = ic->ic_softc;

	/* Do it in a process context. */
	athn_usb_do_async(usc, athn_usb_updateedca_cb, NULL, 0);
#endif
}

void
athn_usb_updateedca_cb(struct athn_usb_softc *usc, void *arg)
{
	printf("%s unimplemented.\n", __func__);
#if 0
	int s;

	s = splnet();
	athn_updateedca(&usc->sc_sc.sc_ic);
	splx(s);
#endif
}

void
athn_usb_updateslot(struct ieee80211com *ic)
{
	printf("%s unimplemented.\n", __func__);
#if 0
	struct athn_usb_softc *usc = ic->ic_softc;

	return;	/* XXX */
	/* Do it in a process context. */
	athn_usb_do_async(usc, athn_usb_updateslot_cb, NULL, 0);
#endif
}

void
athn_usb_updateslot_cb(struct athn_usb_softc *usc, void *arg)
{
	printf("%s unimplemented.\n", __func__);
#if 0
	int s;

	s = splnet();
	athn_updateslot(&usc->sc_sc.sc_ic);
	splx(s);
#endif
}

CTASSERT(sizeof(struct athn_usb_cmd_key) <=
    sizeof(((struct athn_usb_host_cmd *)NULL)->data));

/*
 * Pick the key cache entry of a key, with the rules of OpenBSD
 * athn_set_key(). As in OpenBSD, only CCMP keys go to the hardware. net80211
 * already marks keys of other ciphers for software crypto, because
 * ic_cryptocaps only has CCMP.
 */
int
athn_usb_key_alloc(struct ieee80211vap *vap, struct ieee80211_key *k,
    ieee80211_keyix *keyix, ieee80211_keyix *rxkeyix)
{
	struct athn_usb_softc *usc = vap->iv_ic->ic_softc;
	struct athn_softc *sc = &usc->sc_sc;
	struct athn_vap *avp = (struct athn_vap *)vap;
	struct ieee80211_node *ni;
	int global;

	global = ieee80211_is_key_global(vap, k);

	/*
	 * OpenBSD has a single vap. These key cache entries are not per vap,
	 * so the keys of a second vap use software crypto.
	 */
	if (avp->index != 0)
		k->wk_flags |= IEEE80211_KEY_SWCRYPT;

	if (global)
		*keyix = ieee80211_crypto_get_key_wepidx(vap, k);
	else if (k->wk_flags & IEEE80211_KEY_SWCRYPT)
		*keyix = 0;
	else if (vap->iv_opmode == IEEE80211_M_HOSTAP) {
		/* A pairwise key is the ni_ucastkey of its node. */
		ni = __containerof(k, struct ieee80211_node, ni_ucastkey);
		*keyix = IEEE80211_WEP_NKID + IEEE80211_AID(ni->ni_associd);
	} else
		*keyix = IEEE80211_WEP_NKID;

	/* OpenBSD fails the key with ENOSPC here. Use software crypto. */
	if (!global && !(k->wk_flags & IEEE80211_KEY_SWCRYPT) &&
	    *keyix >= sc->kc_entries - IEEE80211_WEP_NKID) {
		k->wk_flags |= IEEE80211_KEY_SWCRYPT;
		*keyix = 0;
	}
	*rxkeyix = *keyix;
	return (1);
}

int
athn_usb_key_set(struct ieee80211vap *vap, const struct ieee80211_key *k)
{
	struct athn_usb_softc *usc = vap->iv_ic->ic_softc;
	struct athn_softc *sc = &usc->sc_sc;
	struct athn_usb_cmd_key cmd;

	/* Software crypto, nothing to do in the hardware. */
	if (k->wk_flags & IEEE80211_KEY_SWCRYPT)
		return (1);

	/* Defer setting of keys until the device is up. */
	if (!sc->sc_running)
		return (1);

	/*
	 * Writing the key cache sleeps and net80211
	 * may call this with a lock held.
	 */
	memset(&cmd, 0, sizeof(cmd));
	cmd.key = *k;
	cmd.opmode = vap->iv_opmode;
	IEEE80211_ADDR_COPY(cmd.myaddr, vap->iv_myaddr);
	cmd.group = ieee80211_is_key_global(vap, k);
	athn_usb_do_async(usc, athn_usb_key_set_cb, &cmd, sizeof(cmd));
	explicit_bzero(&cmd, sizeof(cmd));
	return (1);
}

void
athn_usb_key_set_cb(struct athn_usb_softc *usc, void *arg)
{
	struct athn_softc *sc = &usc->sc_sc;
	struct athn_usb_cmd_key *cmd = arg;
	int error;

	ATHN_LOCK(sc);
	if (sc->sc_running) {
		error = athn_set_key(sc, cmd->opmode, cmd->myaddr, &cmd->key,
		    cmd->group);
		if (error != 0)
			device_printf(sc->sc_dev,
			    "could not set key cache entry %d, error %d\n",
			    cmd->key.wk_keyix, error);
	}
	ATHN_UNLOCK(sc);
	explicit_bzero(cmd, sizeof(*cmd));
}

int
athn_usb_key_delete(struct ieee80211vap *vap, const struct ieee80211_key *k)
{
	struct athn_usb_softc *usc = vap->iv_ic->ic_softc;
	struct athn_softc *sc = &usc->sc_sc;
	int entry;

	if (k->wk_flags & IEEE80211_KEY_SWCRYPT)
		return (1);

	/* Nothing to do. athn_usb_init() clears the key cache. */
	if (!sc->sc_running || k->wk_keyix >= sc->kc_entries)
		return (1);

	entry = k->wk_keyix;
	athn_usb_do_async(usc, athn_usb_key_delete_cb, &entry, sizeof(entry));
	return (1);
}

void
athn_usb_key_delete_cb(struct athn_usb_softc *usc, void *arg)
{
	struct athn_softc *sc = &usc->sc_sc;

	ATHN_LOCK(sc);
	if (sc->sc_running)
		athn_delete_key(sc, *(int *)arg);
	ATHN_UNLOCK(sc);
}

#ifndef IEEE80211_STA_ONLY
void
athn_usb_bcneof(struct usbd_xfer *xfer, void *priv)
{
	printf("%s unimplemented.\n", __func__);
#if 0
	struct athn_usb_tx_data *data = priv;
	struct athn_usb_softc *usc = data->sc;

	if (__predict_false(status == USBD_STALLED))
		usbd_clear_endpoint_stall_async(usc->tx_data_pipe);
	usc->tx_bcn = data;
#endif
}

/*
 * Process Software Beacon Alert interrupts.
 */
void
athn_usb_swba(struct athn_usb_softc *usc)
{
	printf("%s unimplemented.\n", __func__);
#if 0
	struct athn_softc *sc = &usc->sc_sc;
	struct ieee80211com *ic = &sc->sc_ic;
	struct athn_usb_tx_data *data;
	struct ieee80211_frame *wh;
	struct ar_stream_hdr *hdr;
	struct ar_htc_frame_hdr *htc;
	struct ar_tx_bcn *bcn;
	struct mbuf *m;
	int error;

	if (ic->ic_dtim_count == 0)
		ic->ic_dtim_count = ic->ic_dtim_period - 1;
	else
		ic->ic_dtim_count--;

	/* Make sure previous beacon has been sent. */
	if (usc->tx_bcn == NULL)
		return;
	data = usc->tx_bcn;

	/* Get new beacon. */
	m = ieee80211_beacon_alloc(ic, ic->ic_bss);
	if (__predict_false(m == NULL))
		return;
	/* Assign sequence number. */
	wh = mtod(m, struct ieee80211_frame *);
	*(uint16_t *)&wh->i_seq[0] =
	    htole16(ic->ic_bss->ni_txseq << IEEE80211_SEQ_SEQ_SHIFT);
	ic->ic_bss->ni_txseq++;

	hdr = (struct ar_stream_hdr *)data->buf;
	hdr->tag = htole16(AR_USB_TX_STREAM_TAG);
	hdr->len = htole16(sizeof(*htc) + sizeof(*bcn) + m->m_pkthdr.len);

	htc = (struct ar_htc_frame_hdr *)&hdr[1];
	memset(htc, 0, sizeof(*htc));
	htc->endpoint_id = usc->ep_bcn;
	htc->payload_len = htobe16(sizeof(*bcn) + m->m_pkthdr.len);

	bcn = (struct ar_tx_bcn *)&htc[1];
	memset(bcn, 0, sizeof(*bcn));
	bcn->vif_idx = 0;

	m_copydata(m, 0, m->m_pkthdr.len, &bcn[1]);

	usbd_setup_xfer(data->xfer, usc->tx_data_pipe, data, data->buf,
	    sizeof(*hdr) + sizeof(*htc) + sizeof(*bcn) + m->m_pkthdr.len,
	    USBD_SHORT_XFER_OK | USBD_NO_COPY, ATHN_USB_TX_TIMEOUT,
	    athn_usb_bcneof);

	m_freem(m);
	usc->tx_bcn = NULL;
	error = usbd_transfer(data->xfer);
	if (__predict_false(error != USBD_IN_PROGRESS && error != 0))
		usc->tx_bcn = data;
#endif
}
#endif

/*
 * Firmware Tx status, as Linux ath9k_htc. When the USB transfer of a frame
 * completes, the frame waits in its status slot until the firmware report
 * with its cookie arrives, and is then completed with the result. A report
 * can arrive before the USB completion, so it is kept in the slot until
 * then.
 *
 * The firmware drops reports when its report buffers are full. Each
 * hardware queue completes its frames in order and the firmware reports
 * them in that order, so a report also shows that every frame sent before
 * it on the same endpoint is done. Such a frame without a report counts as
 * sent, as all frames did before the reports were used. Linux instead
 * waits for these frames until its timeout. A frame that has no later
 * report either counts as sent after ATHN_USB_TXS_TIMEOUT.
 */

/* Legacy rates in 500 kb/s units, in the order of the firmware rate table. */
static const uint8_t athn_usb_txs_rates[] = {
	2, 4, 11, 22, 12, 18, 24, 36, 48, 72, 96, 108
};

/*
 * Take a free status slot for a frame on endpoint epid. Start after the
 * slot taken last, so a late report does not find a new frame in its slot.
 */
uint8_t
athn_usb_txs_alloc(struct athn_usb_softc *usc, uint8_t epid)
{
	struct athn_usb_txs *txs;
	int i, slot;

	ATHN_LOCK_ASSERT(&usc->sc_sc);

	for (i = 0; i < ATHN_USB_TXS_SLOTS; i++) {
		slot = (usc->txs_next + i) % ATHN_USB_TXS_SLOTS;
		txs = &usc->txs[slot];
		if (txs->state != ATHN_USB_TXS_FREE)
			continue;
		txs->state = ATHN_USB_TXS_QUEUED;
		txs->epid = epid & 0x0f;
		txs->have_status = 0;
		txs->lost = 0;
		TAILQ_INSERT_TAIL(&usc->txs_q[txs->epid], txs, q);
		usc->txs_next = (slot + 1) % ATHN_USB_TXS_SLOTS;
		return (slot);
	}
	usc->txs_stats.noslot++;
	return (ATHN_USB_TXS_NONE);
}

/* Free a status slot. Its frame must have been taken out of it. */
static void
athn_usb_txs_free(struct athn_usb_softc *usc, struct athn_usb_txs *txs)
{
	TAILQ_REMOVE(&usc->txs_q[txs->epid], txs, q);
	txs->m = NULL;
	txs->ni = NULL;
	txs->state = ATHN_USB_TXS_FREE;
}

/* Set the Tx rate of a node from the rate in a firmware report. */
void
athn_usb_txs_rate(struct athn_usb_softc *usc, struct ieee80211_node *ni,
    const struct ar_wmi_evt_txstatus *ts)
{
	struct ieee80211com *ic = &usc->sc_sc.sc_ic;
	int idx = ts->rate & AR_HTC_TXSTAT_RATE;

	/* HT rates are MCS indices, legacy rates are rate table indices. */
	if (ts->flags & AR_HTC_TXSTAT_MCS) {
		ieee80211_node_set_txrate_ht_mcsrate(ni, idx);
		return;
	}
	/* The 5 GHz rate table has no CCK rates, as Linux. */
	if (IEEE80211_IS_CHAN_5GHZ(ic->ic_curchan))
		idx += 4;
	if (idx < nitems(athn_usb_txs_rates))
		ieee80211_node_set_txrate_dot11rate(ni, athn_usb_txs_rates[idx]);
}

/*
 * Complete a frame with its firmware report, or as sent if ts is NULL.
 * This frees the mbuf and releases the node reference.
 */
void
athn_usb_txs_complete(struct athn_usb_softc *usc, struct ieee80211_node *ni,
    struct mbuf *m, const struct ar_wmi_evt_txstatus *ts)
{
	struct ieee80211_frame *wh = mtod(m, struct ieee80211_frame *);
	int status = 0;

	if (ts == NULL) {
		/* No report. The caller counted the frame. */
	} else if (IEEE80211_IS_MULTICAST(wh->i_addr1))
		usc->txs_stats.mcast++;
	else if (ts->flags & AR_HTC_TXSTAT_FILT) {
		usc->txs_stats.filtered++;
		status = 1;
	} else if (ts->flags & AR_HTC_TXSTAT_ACK) {
		usc->txs_stats.acked++;
		athn_usb_txs_rate(usc, ni, ts);
	} else {
		usc->txs_stats.noack++;
		status = 1;
	}
	ieee80211_tx_complete(ni, m, status);
}

/* The USB transfer of a frame with a status slot completed. */
void
athn_usb_txs_sent(struct athn_usb_softc *usc, struct athn_usb_tx_data *data,
    int status)
{
	struct athn_usb_txs *txs = &usc->txs[data->txs];
	struct ar_wmi_evt_txstatus ts;

	if (status != 0) {
		/* The frame did not reach the device. */
		athn_usb_txs_free(usc, txs);
		ieee80211_tx_complete(data->ni, data->m, status);
	} else if (txs->have_status) {
		ts = txs->ts;
		athn_usb_txs_free(usc, txs);
		athn_usb_txs_complete(usc, data->ni, data->m, &ts);
	} else if (txs->lost) {
		athn_usb_txs_free(usc, txs);
		usc->txs_stats.lost++;
		athn_usb_txs_complete(usc, data->ni, data->m, NULL);
	} else {
		txs->m = data->m;
		txs->ni = data->ni;
		txs->ticks = ticks;
		txs->state = ATHN_USB_TXS_WAIT;
		if (!callout_pending(&usc->txs_to))
			callout_reset(&usc->txs_to, ATHN_USB_TXS_INTERVAL,
			    athn_usb_txs_to, usc);
	}
}

/* Complete frames that waited too long for their report. */
void
athn_usb_txs_to(void *arg)
{
	struct athn_usb_softc *usc = arg;
	struct athn_usb_txs *txs;
	struct ieee80211_node *ni;
	struct mbuf *m;
	int i, waiting = 0;

	ATHN_LOCK_ASSERT(&usc->sc_sc);

	for (i = 0; i < ATHN_USB_TXS_SLOTS; i++) {
		txs = &usc->txs[i];
		if (txs->state != ATHN_USB_TXS_WAIT)
			continue;
		if (ticks - txs->ticks < ATHN_USB_TXS_TIMEOUT) {
			waiting = 1;
			continue;
		}
		m = txs->m;
		ni = txs->ni;
		athn_usb_txs_free(usc, txs);
		usc->txs_stats.timeout++;
		athn_usb_txs_complete(usc, ni, m, NULL);
	}
	if (waiting && !callout_pending(&usc->txs_to))
		callout_reset(&usc->txs_to, ATHN_USB_TXS_INTERVAL,
		    athn_usb_txs_to, usc);
}

/*
 * Complete every frame that waits for a report and free all slots. Frames
 * still in a USB transfer must be completed before this.
 */
void
athn_usb_txs_flush(struct athn_usb_softc *usc)
{
	struct athn_usb_txs *txs;
	struct ieee80211_node *ni;
	struct mbuf *m;
	int i;

	ATHN_LOCK_ASSERT(&usc->sc_sc);

	callout_stop(&usc->txs_to);
	for (i = 0; i < ATHN_USB_TXS_SLOTS; i++) {
		txs = &usc->txs[i];
		m = txs->m;
		ni = txs->ni;
		txs->m = NULL;
		txs->ni = NULL;
		txs->state = ATHN_USB_TXS_FREE;
		if (m != NULL)
			ieee80211_tx_complete(ni, m, 0);
	}
	for (i = 0; i < nitems(usc->txs_q); i++)
		TAILQ_INIT(&usc->txs_q[i]);
}

/*
 * Firmware counters, as the tgt_int_stats, tgt_tx_stats and tgt_rx_stats
 * files of Linux ath9k_htc in debugfs. The firmware sends them big endian.
 */
static int
athn_usb_fw_stats_sysctl(SYSCTL_HANDLER_ARGS)
{
	struct athn_usb_softc *usc = arg1;
	struct athn_softc *sc = &usc->sc_sc;
	uint32_t is[16], ts[16], rs[16];
	struct sbuf sb;
	int error;

	memset(is, 0, sizeof(is));
	memset(ts, 0, sizeof(ts));
	memset(rs, 0, sizeof(rs));
	ATHN_LOCK(sc);
	if (!sc->sc_running) {
		ATHN_UNLOCK(sc);
		return (ENXIO);
	}
	error = athn_usb_wmi_xcmd(usc, AR_WMI_CMD_INT_STATS, NULL, 0, is);
	if (error == 0)
		error = athn_usb_wmi_xcmd(usc, AR_WMI_CMD_TX_STATS, NULL, 0,
		    ts);
	if (error == 0)
		error = athn_usb_wmi_xcmd(usc, AR_WMI_CMD_RX_STATS, NULL, 0,
		    rs);
	ATHN_UNLOCK(sc);
	if (error != 0)
		return (error);

	sbuf_new_for_sysctl(&sb, NULL, 512, req);
	sbuf_printf(&sb, "int: rx %u rxorn %u rxeol %u txurn %u txto %u "
	    "cst %u\n", be32toh(is[0]), be32toh(is[1]), be32toh(is[2]),
	    be32toh(is[3]), be32toh(is[4]), be32toh(is[5]));
	sbuf_printf(&sb, "tx: xretries %u fifoerr %u filtered %u "
	    "timer_exp %u shortretry %u longretry %u qnull %u noskbs %u "
	    "nobufs %u\n", be32toh(ts[0]), be32toh(ts[1]), be32toh(ts[2]),
	    be32toh(ts[3]), be32toh(ts[4]), be32toh(ts[5]), be32toh(ts[6]),
	    be32toh(ts[7]), be32toh(ts[8]));
	sbuf_printf(&sb, "rx: nobuf %u send %u done %u", be32toh(rs[0]),
	    be32toh(rs[1]), be32toh(rs[2]));
	error = sbuf_finish(&sb);
	sbuf_delete(&sb);
	return (error);
}

void
athn_usb_txs_sysctl(struct athn_usb_softc *usc, device_t dev)
{
	struct sysctl_ctx_list *ctx = device_get_sysctl_ctx(dev);
	struct sysctl_oid_list *child =
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev));
	struct athn_usb_txs_stats *st = &usc->txs_stats;

	SYSCTL_ADD_U64(ctx, child, OID_AUTO, "txs_acked", CTLFLAG_RD,
	    &st->acked, 0, "Tx frames acknowledged");
	SYSCTL_ADD_U64(ctx, child, OID_AUTO, "txs_noack", CTLFLAG_RD,
	    &st->noack, 0, "Tx frames not acknowledged after all retries");
	SYSCTL_ADD_U64(ctx, child, OID_AUTO, "txs_filtered", CTLFLAG_RD,
	    &st->filtered, 0, "Tx frames filtered by the hardware");
	SYSCTL_ADD_U64(ctx, child, OID_AUTO, "txs_mcast", CTLFLAG_RD,
	    &st->mcast, 0, "Tx group frames reported");
	SYSCTL_ADD_U64(ctx, child, OID_AUTO, "txs_lost", CTLFLAG_RD,
	    &st->lost, 0, "Tx frames whose report the firmware dropped");
	SYSCTL_ADD_U64(ctx, child, OID_AUTO, "txs_timeout", CTLFLAG_RD,
	    &st->timeout, 0, "Tx frames without a report, counted as sent");
	SYSCTL_ADD_U64(ctx, child, OID_AUTO, "txs_unmatched", CTLFLAG_RD,
	    &st->unmatched, 0, "Tx reports without a waiting frame");
	SYSCTL_ADD_U64(ctx, child, OID_AUTO, "txs_noslot", CTLFLAG_RD,
	    &st->noslot, 0, "Tx frames sent without a status slot");
	SYSCTL_ADD_PROC(ctx, child, OID_AUTO, "fw_stats",
	    CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_MPSAFE, usc, 0,
	    athn_usb_fw_stats_sysctl, "A",
	    "Firmware interrupt, Tx and Rx counters");
}

/* Handle one firmware Tx status report. */
void
athn_usb_tx_status(struct athn_usb_softc *usc,
    const struct ar_wmi_evt_txstatus *ts)
{
	struct athn_usb_txs *txs, *t, *tnext;
	struct ar_wmi_evt_txstatus tsc;
	struct ieee80211_node *ni;
	struct mbuf *m;
	uint8_t epid;

	ATHN_LOCK_ASSERT(&usc->sc_sc);

	epid = (ts->rate & AR_HTC_TXSTAT_EPID) >> AR_HTC_TXSTAT_EPID_SHIFT;
	if (ts->cookie >= ATHN_USB_TXS_SLOTS) {
		usc->txs_stats.unmatched++;
		return;
	}
	txs = &usc->txs[ts->cookie];
	if (txs->state == ATHN_USB_TXS_FREE || txs->epid != epid ||
	    txs->have_status) {
		usc->txs_stats.unmatched++;
		return;
	}

	/*
	 * Frames sent before this one on the same endpoint are done, so the
	 * firmware dropped their reports. Those still in a USB transfer are
	 * completed when the transfer completes.
	 */
	TAILQ_FOREACH_SAFE(t, &usc->txs_q[epid], q, tnext) {
		if (t == txs)
			break;
		if (t->state == ATHN_USB_TXS_QUEUED) {
			if (!t->have_status)
				t->lost = 1;
			continue;
		}
		m = t->m;
		ni = t->ni;
		athn_usb_txs_free(usc, t);
		usc->txs_stats.lost++;
		athn_usb_txs_complete(usc, ni, m, NULL);
	}

	if (txs->state == ATHN_USB_TXS_QUEUED) {
		/* The USB completion has not run yet. */
		txs->ts = *ts;
		txs->have_status = 1;
		return;
	}
	m = txs->m;
	ni = txs->ni;
	tsc = *ts;
	athn_usb_txs_free(usc, txs);
	athn_usb_txs_complete(usc, ni, m, &tsc);
}

void
athn_usb_rx_wmi_ctrl(struct athn_usb_softc *usc, uint8_t *buf, int len)
{
	struct ar_wmi_cmd_hdr *wmi;
	uint16_t cmd_id;

	if (__predict_false(len < sizeof(*wmi)))
		return;
	wmi = (struct ar_wmi_cmd_hdr *)buf;
	cmd_id = be16toh(wmi->cmd_id);

	if (!(cmd_id & AR_WMI_EVT_FLAG)) {
		if (usc->wait_cmd_id != cmd_id) {
			device_printf(usc->sc_sc.sc_dev,
			    "unexpected WMI reply: cmd 0x%04x (%s) seq %u len %d, "
			    "waiting for cmd 0x%04x, our last seq %u\n",
			    cmd_id, athn_usb_wmi_cmd_str(cmd_id),
			    be16toh(wmi->seq_no), len,
			    usc->wait_cmd_id, usc->wmi_seq_no);
			return;	/* Unexpected reply. */
		}
		if (usc->obuf != NULL) {
			/* Copy answer into caller supplied buffer. */
			memcpy(usc->obuf, &wmi[1], len - sizeof(*wmi));
		}
		/* Notify caller of completion. */
		cv_broadcast(&usc->cv_cmd);
		return;
	}
	switch (cmd_id & 0xfff) {
#ifndef IEEE80211_STA_ONLY
	case AR_WMI_EVT_SWBA:
		athn_usb_swba(usc);
		break;
#endif
	case AR_WMI_EVT_TXSTATUS: {
		struct ar_wmi_evt_txstatus_list *tsl;
		int i, n;

		if (len < (int)(sizeof(*wmi) + 1))
			break;
		tsl = (struct ar_wmi_evt_txstatus_list *)&wmi[1];
		/* Only use the reports that fit in the event. */
		n = (len - (int)sizeof(*wmi) - 1) / (int)sizeof(tsl->ts[0]);
		n = MIN(n, MIN(tsl->count, nitems(tsl->ts)));
		for (i = 0; i < n; i++)
			athn_usb_tx_status(usc, &tsl->ts[i]);
		break;
	}
	case AR_WMI_EVT_FATAL:
		device_printf(usc->sc_sc.sc_dev, "fatal firmware error\n");
		break;
	default:
		DPRINTF(("WMI event %d ignored\n", cmd_id));
		break;
	}
}

void
athn_usb_intr_rx_callback(struct usb_xfer *xfer, usb_error_t usb_error)
{
	int actlen;
	struct athn_usb_softc *usc = usbd_xfer_softc(xfer);
	struct ar_htc_frame_hdr *htc;
	struct ar_htc_msg_hdr *msg;
	uint8_t *buf = usc->ibuf;
	struct usb_page_cache *pc = NULL;
	int len;
	uint16_t msg_id;

	usbd_xfer_status(xfer, &actlen, NULL, NULL, NULL);

	switch(USB_GET_STATE(xfer)) {
	case USB_ST_TRANSFERRED:
		pc = usbd_xfer_get_frame(xfer, 0);
		usbd_copy_out(pc, 0, usc->ibuf, actlen);
		len = actlen;

		/* DEBUG: dump everything EP3 delivers while firmware boots. */
		if (usc->wait_msg_id == AR_HTC_MSG_READY) {
			device_printf(usc->sc_sc.sc_dev,
			    "intr rx during fw boot, %d bytes:\n", actlen);
			print_hex(usc->ibuf, MIN(actlen, 64));
		}

		/* Skip watchdog pattern if present. */
		if (len >= 4 && *(uint32_t *)buf == htobe32(0x00c60000)) {
			buf += 4;
			len -= 4;
		}

		htc = (struct ar_htc_frame_hdr *)buf;
		buf += sizeof(*htc);
		len -= sizeof(*htc);

		if (htc->endpoint_id != 0) {
//			if (__predict_false(htc->endpoint_id != usc->ep_ctrl))
//				return;
			/* Remove trailer if present .*/
			if (htc->flags & AR_HTC_FLAG_TRAILER) {
				if (__predict_false(len < htc->control[0]))
					goto TR_SETUP;
		//			return;
				len -= htc->control[0];
			}
			athn_usb_rx_wmi_ctrl(usc, buf, len);
			goto TR_SETUP;
//			return;
		}

		// XXX put this back in
		if (__predict_false(len < sizeof(*msg))) {
			goto TR_SETUP;
		//	return;
		}
		msg = (struct ar_htc_msg_hdr *)buf;
		msg_id = be16toh(msg->msg_id);

		switch (msg_id) {
		case AR_HTC_MSG_READY:
			if (usc->wait_msg_id != msg_id) {
				break;
			}
			usc->wait_msg_id = 0;
			cv_broadcast(&usc->cv_msg);
			break;
		case AR_HTC_MSG_CONN_SVC_RSP:
			if (usc->wait_msg_id != msg_id) {
				break;
			}
			if (usc->msg_conn_svc_rsp != NULL) {
				memcpy(usc->msg_conn_svc_rsp, &msg[1],
					sizeof(struct ar_htc_msg_conn_svc_rsp));
			}
			usc->wait_msg_id = 0;
			cv_broadcast(&usc->cv_msg);
			break;
		case AR_HTC_MSG_CONF_PIPE_RSP:
			if (usc->wait_msg_id != msg_id)
				break;
			usc->wait_msg_id = 0;
			cv_broadcast(&usc->cv_msg);
			break;
		default:
			printf("====HTC message %d ignored\n", msg_id); // This should be a debug message?
			cv_broadcast(&usc->cv_msg); // Should this happen if its truly ignored?
			break;
		}


//		break; /* No fallthrough */
		/* XXX Fallthrough */
	case USB_ST_SETUP:
	TR_SETUP:
		usbd_xfer_set_frame_len(xfer, 0, usbd_xfer_max_len(xfer));
		usbd_xfer_set_frames(xfer, 1);
		usbd_transfer_submit(xfer);
		break;
	case USB_ST_ERROR:
	default:
		if (usb_error == USB_ERR_CANCELLED)
			break;		/* normal on drain/detach */
		device_printf(usc->sc_sc.sc_dev,
		    "intr rx error: %s (waiting for msg 0x%x)\n",
		    usbd_errstr(usb_error), usc->wait_msg_id);
		/*
		 * Clear the halt (this also resets the data toggle on both
		 * ends) and keep listening, instead of silently dying.
		 */
		usbd_xfer_set_stall(xfer);
		goto TR_SETUP;
	}

	return;
}

void
athn_usb_rx_radiotap(struct athn_softc *sc, struct mbuf *m,
    struct ar_rx_status *rs)
{
	printf("%s unimplemented.\n", __func__);
#if 0

#define IEEE80211_RADIOTAP_F_SHORTGI	0x80	/* XXX from FBSD */

	struct athn_rx_radiotap_header *tap = &sc->sc_rxtap;
	struct ieee80211com *ic = &sc->sc_ic;
	struct mbuf mb;
	uint8_t rate;

	tap->wr_flags = IEEE80211_RADIOTAP_F_FCS;
	tap->wr_tsft = htole64(betoh64(rs->rs_tstamp));
	tap->wr_chan_freq = htole16(ic->ic_bss->ni_chan->ic_freq);
	tap->wr_chan_flags = htole16(ic->ic_bss->ni_chan->ic_flags);
	tap->wr_dbm_antsignal = rs->rs_rssi;
	/* XXX noise. */
	tap->wr_antenna = rs->rs_antenna;
	tap->wr_rate = 0;	/* In case it can't be found below. */
	rate = rs->rs_rate;
	if (rate & 0x80) {		/* HT. */
		/* Bit 7 set means HT MCS instead of rate. */
		tap->wr_rate = rate;
		if (!(rs->rs_flags & AR_RXS_FLAG_GI))
			tap->wr_flags |= IEEE80211_RADIOTAP_F_SHORTGI;

	} else if (rate & 0x10) {	/* CCK. */
		if (rate & 0x04)
			tap->wr_flags |= IEEE80211_RADIOTAP_F_SHORTPRE;
		switch (rate & ~0x14) {
		case 0xb: tap->wr_rate =   2; break;
		case 0xa: tap->wr_rate =   4; break;
		case 0x9: tap->wr_rate =  11; break;
		case 0x8: tap->wr_rate =  22; break;
		}
	} else {			/* OFDM. */
		switch (rate) {
		case 0xb: tap->wr_rate =  12; break;
		case 0xf: tap->wr_rate =  18; break;
		case 0xa: tap->wr_rate =  24; break;
		case 0xe: tap->wr_rate =  36; break;
		case 0x9: tap->wr_rate =  48; break;
		case 0xd: tap->wr_rate =  72; break;
		case 0x8: tap->wr_rate =  96; break;
		case 0xc: tap->wr_rate = 108; break;
		}
	}
	mb.m_data = (caddr_t)tap;
	mb.m_len = sc->sc_rxtap_len;
	mb.m_next = m;
	mb.m_nextpkt = NULL;
	mb.m_type = 0;
	mb.m_flags = 0;
	bpf_mtap(sc->sc_drvbpf, &mb, BPF_DIRECTION_IN);
#endif
}

void
athn_usb_rx_frame(struct athn_usb_softc *usc, struct mbuf *m, struct mbufq *ml)
{
	struct ieee80211_frame *wh;
	struct ieee80211_rx_stats rxi;
	struct ar_htc_frame_hdr *htc;
	struct ar_rx_status *rs;
	uint16_t datalen;

	if (__predict_false(m->m_len < sizeof(*htc)))
		goto skip;
	htc = mtod(m, struct ar_htc_frame_hdr *);
//	printf("htc: endpoint_id=%d, flags=%d, payload_len=%d\n",
//	    htc->endpoint_id, htc->flags, be16toh(htc->payload_len));

	if (__predict_false(htc->endpoint_id == 0)) {
		DPRINTF(("bad endpoint %d\n", htc->endpoint_id));
		goto skip;
	}
	if (htc->flags & AR_HTC_FLAG_TRAILER) {
		if (m->m_len < htc->control[0])
			goto skip;
		m_adj(m, -(int)htc->control[0]);
	}
	m_adj(m, sizeof(*htc));	/* Strip HTC header. */

	if (__predict_false(m->m_len < sizeof(*rs)))
		goto skip;
	rs = mtod(m, struct ar_rx_status *);

	/* Make sure that payload fits. */
	datalen = htobe16(rs->rs_datalen);
	if (__predict_false(m->m_len < sizeof(*rs) + datalen))
		goto skip;

	if (__predict_false(datalen < sizeof(*wh) + IEEE80211_CRC_LEN))
		goto skip;

	if (rs->rs_status != 0) {
		/* Frame was damaged in transmission or in the chip, discard it. */
		counter_u64_add(usc->sc_sc.sc_ic.ic_ierrors, 1);
		goto skip;
	}
	m_adj(m, sizeof(*rs));	/* Strip Rx status. */

	/* Grab a reference to the source node. */
	wh = mtod(m, struct ieee80211_frame *);
//	ni = ieee80211_find_rxnode(ic, (struct ieee80211_frame_min *)wh);

	/* Remove any HW padding after the 802.11 header. */
	if (!(wh->i_fc[0] & IEEE80211_FC0_TYPE_CTL)) {
		u_int hdrlen = ieee80211_hdrsize(wh);
		if (hdrlen & 3) {
			memmove((caddr_t)wh + 2, wh, hdrlen);
			m_adj(m, 2);
		}
		wh = mtod(m, struct ieee80211_frame *);
	}
#if 0
#if NBPFILTER > 0
	if (__predict_false(sc->sc_drvbpf != NULL))
		athn_usb_rx_radiotap(sc, m, rs);
#endif
#else
//	printf("Re-implement this later\n");
#endif
	/* Trim 802.11 FCS after radiotap. */
	m_adj(m, -IEEE80211_CRC_LEN);

	/*
	 * Send the frame to the 802.11 layer with its signal values, as Linux
	 * ath9k_cmn_process_rssi(). rs_rssi is in dB above the noise floor.
	 * The Rx status has no noise field, so the noise floor comes from
	 * calibration (athn_update_noise()). Only the last subframe of an
	 * A-MPDU has a valid RSSI. The others get ATHN_RSSI_BAD, the value the
	 * chip itself uses when it has no measurement. net80211 leaves values
	 * below -20 out of its RSSI average.
	 */
	memset(&rxi, 0, sizeof(rxi));
	rxi.r_flags = IEEE80211_R_NF | IEEE80211_R_RSSI;
	rxi.c_nf = usc->sc_sc.noise;
	rxi.c_rssi = rs->rs_moreaggr ? ATHN_RSSI_BAD : rs->rs_rssi;

//	rxi.rxi_rssi = rs->rs_rssi + AR_USB_DEFAULT_NF;
//	rxi.rxi_tstamp = betoh64(rs->rs_tstamp);
/*
	if (!(wh->i_fc[0] & IEEE80211_FC0_TYPE_CTL) &&
	    (wh->i_fc[1] & IEEE80211_FC1_PROTECTED) &&
	    (ic->ic_flags & IEEE80211_F_RSNON) &&
	    (ni->ni_flags & IEEE80211_NODE_RXPROT) &&
	    (ni->ni_rsncipher == IEEE80211_CIPHER_CCMP ||
	    (IEEE80211_IS_MULTICAST(wh->i_addr1) &&
	    ni->ni_rsngroupcipher == IEEE80211_CIPHER_CCMP))) {
		if (ar5008_ccmp_decap(sc, m, ni) != 0) {
			ifp->if_ierrors++;
			ieee80211_release_node(ic, ni);
			splx(s);
			goto skip;
		}
		rxi.rxi_flags |= IEEE80211_RXI_HWDEC;
	}
*/

	if (!ieee80211_add_rx_params(m, &rxi)) {
		printf("Failure to add add rx params\n");
		goto skip;
	}

//	printf("ieee80211_add_rx_params succeeded, rssi=%d, nf=%d\n", rxi.c_rssi, rxi.c_nf);

	if (mbufq_enqueue(ml, m)) {
		printf("Unable to queue mbuf\n");
		goto skip;
	}

	return;
 skip:
	m_freem(m);
}

/*
 * I found this function confusing after going through it, so here are some notes.
 * The first time this function is run, stream->left is 0, so the first if-condition
 * will not be run, so you go to the while-statement.
 * `len` is is the bytes we received from the raw wire
 * The while loop will:
 * 1) Verify that the raw frame is set to AR_USB_RX_STREAM_TAG or die
 * 2) Set some lengths
 * 3) If the pktlen (from the device) is <= to MCLBYTES, then
 *    - Allocate a new mbuf and assign pkthdr values
 *    - If pktlen exceeds MHLEN (160), increase its size
 *    Or else set m to NULL
 * 4) If pktlen is above the length of bytes we have (len, the bytes over USB)
 *    this means we need more data and our packet is incomplete (more data coming).
 *    So stream's m (mbuf) is set to m;
 *    If the value is null, then...
 *    Update stream->left (bytes remaining) to bytes size of the total packet minus
 *    bytes received.
 *    Exit early and 'goto submit', to setup another xfer.
 * 5) Otherwise, update the offsets:
 *    Update the pktlen by 0-3 bytes (not sure why)
 *    Update the buffer by that offset and subtract `len` (USB length) by that
 *
 */
void
athn_usb_rxeof(struct athn_usb_bulk_rx_data *data, int len, struct mbufq *ml)
{
	struct athn_usb_softc *usc = data->usc;
	struct athn_usb_rx_stream *stream = &usc->rx_stream;
	uint8_t *buf = data->buf;
	struct ar_stream_hdr *hdr;
	struct mbuf *m;
	uint16_t pktlen;
	int off;

/*
	if (__predict_false(status != USBD_NORMAL_COMPLETION)) {
		DPRINTF(("RX status=%d\n", status));
		if (status == USBD_STALLED)
			usbd_clear_endpoint_stall_async(usc->rx_data_pipe);
		if (status != USBD_CANCELLED)
			goto resubmit;
		return;
	}
*/
//	usbd_get_xfer_status(xfer, NULL, NULL, &len, NULL);

	if (stream->left > 0) {
		if (len >= stream->left) {
			/* We have all our pktlen bytes now. */
			if (__predict_true(stream->m != NULL)) {
				memcpy(mtod(stream->m, uint8_t *) +
				    stream->moff, buf, stream->left);
				athn_usb_rx_frame(usc, stream->m, ml);
				stream->m = NULL;
			}
			/*
			 * Next header is 32-bit aligned. The padding comes from
			 * the full frame length, as Linux does, because the
			 * previous transfer may not have ended on a 4-byte
			 * boundary.
			 */
			off = stream->left + stream->pad;
			buf += off;
			len -= off;
			stream->left = 0;
		} else {
			/* Still need more bytes, save what we have. */
			if (__predict_true(stream->m != NULL)) {
				memcpy(mtod(stream->m, uint8_t *) +
				    stream->moff, buf, len);
				stream->moff += len;
			}
			stream->left -= len;
			goto resubmit;
		}
	}
	KASSERT(stream->left == 0, ("stream->left is not 0"));
	/*
	 * len goes negative when the padding of the last frame runs past the
	 * end of the transfer. Compare as int so that ends the loop.
	 */
	while (len >= (int)sizeof(*hdr)) {
		hdr = (struct ar_stream_hdr *)buf;


		// XXX Debug: print stream header values
		DPRINTF(("tag : %.8x htole16(AR_USB_RX_STREAM_TAG):%.8x hdr->len:%d\n",hdr->tag ,htole16(AR_USB_RX_STREAM_TAG),hdr->len));
		if (hdr->tag != htole16(AR_USB_RX_STREAM_TAG)) {
			DPRINTF(("invalid tag 0x%x\n", hdr->tag));
			break;
		}
		pktlen = htole16(hdr->len);
		buf += sizeof(*hdr);
		len -= sizeof(*hdr);

		if (__predict_true(pktlen <= MCLBYTES)) {
			/* Allocate an mbuf to store the next pktlen bytes. */
			m = m_get2(pktlen, M_NOWAIT, MT_DATA, M_PKTHDR);
			if (__predict_true(m != NULL)) {
				m->m_pkthdr.len = pktlen;
				m->m_len = pktlen;
			}
		} else {
			m = NULL;
		}



//		if (m == NULL)
//			ifp->if_ierrors++;

		/*
		 * NB: m can be NULL, in which case the next pktlen bytes
		 * will be discarded from the Rx stream.
		 */
		if (pktlen > len) {
			/* Need more bytes, save what we have. */
			stream->m = m;	/* NB: m can be NULL. */
			if (__predict_true(stream->m != NULL)) {
				memcpy(mtod(stream->m, uint8_t *), buf, len);
				stream->moff = len;
			}
			stream->left = pktlen - len;
			stream->pad = ((pktlen + 3) & ~3) - pktlen;
			goto resubmit;
		}
		if (__predict_true(m != NULL)) {
			/* We have all the pktlen bytes in this xfer. */
			memcpy(mtod(m, uint8_t *), buf, pktlen);

//			printf("Frame received, pktlen=%d, first 32 bytes: ", pktlen);
//			uint8_t *dbg = mtod(m, uint8_t *);
//			for(int i=0;i<min(32, pktlen);i++)
//				printf("%02x ", dbg[i]);
//			printf("\n");

			athn_usb_rx_frame(usc, m, ml);
		}

		/* Next header is 32-bit aligned. */
		off = (pktlen + 3) & ~3;
		buf += off;
		len -= off;
	} // end of while loop
//	if_input(ifp, &ml);

 resubmit:
	/* Setup a new transfer. */
//	usbd_setup_xfer(xfer, usc->rx_data_pipe, data, data->buf,
//	    ATHN_USB_RXBUFSZ, USBD_SHORT_XFER_OK | USBD_NO_COPY,
//	    USBD_NO_TIMEOUT, athn_usb_rxeof);
//	(void)usbd_transfer(xfer);
	return;
}

void
athn_usb_txeof(struct usbd_xfer *xfer, void *priv)
{
	printf("%s unimplemented.\n", __func__);
#if 0
	struct athn_usb_tx_data *data = priv;
	struct athn_usb_softc *usc = data->sc;
	struct athn_softc *sc = &usc->sc_sc;
	struct ifnet *ifp = &sc->sc_ic.ic_if;
	int s;

	s = splnet();
	/* Put this Tx buffer back to our free list. */
	STAILQ_INSERT_TAIL(&usc->tx_free_list, data, next);

	if (__predict_false(status != USBD_NORMAL_COMPLETION)) {
		DPRINTF(("TX status=%d\n", status));
		if (status == USBD_STALLED)
			usbd_clear_endpoint_stall_async(usc->tx_data_pipe);
		ifp->if_oerrors++;
		splx(s);
		/* XXX Why return? */
		return;
	}
	sc->sc_tx_timer = 0;

	/* We just released a Tx buffer, notify Tx. */
	if (ifq_is_oactive(&ifp->if_snd)) {
		ifq_clr_oactive(&ifp->if_snd);
		ifp->if_start(ifp);
	}
	splx(s);
#endif
}

int
athn_usb_tx(struct athn_usb_softc *usc, struct ieee80211_node *ni, struct mbuf *m,
    struct athn_usb_tx_data *data, const struct ieee80211_bpf_params *params)
{
	struct athn_softc *sc = (struct athn_softc *)usc;
	struct athn_node *an = (struct athn_node *)ni;
	struct ieee80211vap *vap = an->vap;
	struct ieee80211com *ic = &sc->sc_ic;
	struct ieee80211_frame *wh;
	struct ieee80211_key *k = NULL;
	struct ar_stream_hdr *hdr;
	struct ar_htc_frame_hdr *htc;
	struct ar_tx_frame *txf;
	struct ar_tx_mgmt *txm;
	uint8_t *frm;
	uint16_t qos;
	uint8_t qid, tid = 0;
	int hdrlen, padsize;
	struct athn_vap *avp = (struct athn_vap *)vap;
	uint8_t node_idx, epid;
//	int hasqos, xferlen, error;

	ATHN_LOCK_ASSERT(sc);

	wh = mtod(m, struct ieee80211_frame *);

	if (wh->i_fc[1] & IEEE80211_FC1_PROTECTED) {
		k = ieee80211_crypto_encap(ni, m);
		if (k == NULL)
			return (ENOBUFS);
		if (k->wk_flags & IEEE80211_KEY_SWCRYPT) {
//			printf("DEBUG: We are doing software encryption\n");
			k = NULL;	/* encrypted in software, no hardware key */
		}
		/* in case packet header moved, reset pointer */
		wh = mtod(m, struct ieee80211_frame *);
	}
	if (IEEE80211_QOS_HAS_SEQ(wh)) {
//		printf("Has QOS\n");
		qos = ((const struct ieee80211_qosframe *)wh)->i_qos[0];
		tid = qos & IEEE80211_QOS_TID;
		qid = TID_TO_WME_AC(tid);
	} else {
		qid = WME_AC_BE;
	}

	/* Grab a Tx buffer from our free list. */
//	data = STAILQ_FIRST(&usc->usc_tx_inactive);
//	STAILQ_REMOVE(&usc->usc_tx_inactive, data, athn_usb_tx_data, next);

//#if NBPFILTER > 0
#if 0
	/* XXX Change radiotap Tx header for USB (no txrate). */
	if (__predict_false(sc->sc_drvbpf != NULL)) {
		struct athn_tx_radiotap_header *tap = &sc->sc_txtap;
		struct mbuf mb;

		tap->wt_flags = 0;
		//tap->wt_chan_freq = htole16(ic->ic_bss->ni_chan->ic_freq);
		tap->wt_chan_freq = htole16(ic->ic_curchan->ic_freq);
		//tap->wt_chan_flags = htole16(ic->ic_bss->ni_chan->ic_flags);
		tap->wt_chan_flags = htole16(ic->ic_curchan->ic_flags);
		mb.m_data = (caddr_t)tap;
		mb.m_len = sc->sc_txtap_len;
		mb.m_next = m;
		mb.m_nextpkt = NULL;
		mb.m_type = 0;
		mb.m_flags = 0;
		bpf_mtap(sc->sc_drvbpf, &mb, BPF_DIRECTION_OUT);
	}
#endif
//#endif

	/* NB: We don't take advantage of USB Tx stream mode for now. */
	hdr = (struct ar_stream_hdr *)data->buf;
	hdr->tag = htole16(AR_USB_TX_STREAM_TAG);

	/*
	 * A peer that is not in the firmware table yet uses the own node of
	 * its vap, as Linux does with vif_sta_pos.
	 */
	if (an->sta_index != ATHN_USB_NODE_NONE)
		node_idx = an->sta_index;
	else
		node_idx = usc->vif_sta[avp->index];

	/*
	 * Take a Tx status slot. Its number goes in the cookie, which the
	 * firmware returns in the Tx status report of the frame.
	 */
	if ((wh->i_fc[0] & IEEE80211_FC0_TYPE_MASK) == IEEE80211_FC0_TYPE_DATA)
		epid = usc->ep_data[qid];
	else
		epid = usc->ep_mgmt;
	data->txs = athn_usb_txs_alloc(usc, epid);

	htc = (struct ar_htc_frame_hdr *)&hdr[1];
	memset(htc, 0, sizeof(*htc));
	if ((wh->i_fc[0] & IEEE80211_FC0_TYPE_MASK) == IEEE80211_FC0_TYPE_DATA) {
//		printf("Enters condition 1\n");
		htc->endpoint_id = usc->ep_data[qid];

		txf = (struct ar_tx_frame *)&htc[1];
		memset(txf, 0, sizeof(*txf));
		txf->data_type = AR_HTC_NORMAL;
		txf->node_idx = node_idx;
		txf->vif_idx = avp->index;
		txf->tid = tid;
		if (m->m_pkthdr.len + IEEE80211_CRC_LEN > vap->iv_rtsthreshold) {
//			printf("Enters condition 2\n");
			txf->flags |= htobe32(AR_HTC_TX_RTSCTS);
		}
		else if (ic->ic_flags & IEEE80211_F_USEPROT) {
			if (ic->ic_protmode == IEEE80211_PROT_CTSONLY) {
//				printf("Enters condition 3\n");
				txf->flags |= htobe32(AR_HTC_TX_CTSONLY);
			}
			else if (ic->ic_protmode == IEEE80211_PROT_RTSCTS) {
//				printf("Enters condition 4\n");
				txf->flags |= htobe32(AR_HTC_TX_RTSCTS);
			}
		}

		if (k != NULL) {
			/*
			 * Map 802.11 cipher to hardware encryption type. Only
			 * CCMP keys are in the hardware, see
			 * athn_usb_key_alloc(). The firmware writes the packet
			 * number into the CCMP header that net80211 added.
			 */
			txf->key_type = AR_ENCR_TYPE_AES;
			/* NB: The key cache entry index is the key index. */
			txf->key_idx = k->wk_keyix;
		} else {
//			printf("Condition %d\n", __LINE__);
			txf->key_idx = 0xff;
		}

		txf->cookie = data->txs;
		frm = (uint8_t *)&txf[1];
	} else {
//		printf("Last condition\n");
		htc->endpoint_id = usc->ep_mgmt;

		if (wassent == 0) {
//			printf("usc->ep_mgmt: %x\n", usc->ep_mgmt);
		}

		txm = (struct ar_tx_mgmt *)&htc[1];
		memset(txm, 0, sizeof(*txm));
		txm->node_idx = node_idx;
		txm->vif_idx = avp->index;
		txm->key_idx = 0xff;
		txm->cookie = data->txs;
		frm = (uint8_t *)&txm[1];
	}
	/*
	 * Copy the frame. The hardware expects the payload to start on a
	 * 4-byte boundary and strips the padding after the 802.11 header
	 * before transmitting. QoS data headers are 26 bytes, so they need 2
	 * bytes of padding. Linux ath9k_htc pads the same way.
	 */
	hdrlen = ieee80211_anyhdrsize(wh);
	padsize = hdrlen & 3;
	if (padsize != 0 && m->m_pkthdr.len > hdrlen) {
		m_copydata(m, 0, hdrlen, frm);
		frm += hdrlen;
		memset(frm, 0, padsize);
		frm += padsize;
		m_copydata(m, hdrlen, m->m_pkthdr.len - hdrlen, frm);
		frm += m->m_pkthdr.len - hdrlen;
	} else {
		m_copydata(m, 0, m->m_pkthdr.len, frm);
		frm += m->m_pkthdr.len;
	}
//	m_freem(m); // Done in athn_usb_raw_xmit <-- Wait, do I need this??

	/* Finalize headers. */
	htc->payload_len = htobe16(frm - (uint8_t *)&htc[1]);
	hdr->len = htole16(frm - (uint8_t *)&hdr[1]);

//	xferlen = frm - data->buf;
	data->buflen = frm - data->buf;

	/* Keep the frame until its USB transfer completes. */
	data->m = m;
	data->ni = ni;

//	printf("Before Tx Transfer\n");
	STAILQ_INSERT_TAIL(&usc->usc_tx_pending, data, next);
	usbd_transfer_start(usc->usc_xfer[ATHN_TX_DATA]);

#if 0
	usbd_setup_xfer(data->xfer, usc->tx_data_pipe, data, data->buf,
	    xferlen, USBD_FORCE_SHORT_XFER | USBD_NO_COPY, ATHN_USB_TX_TIMEOUT,
	    athn_usb_txeof);
	error = usbd_transfer(data->xfer);
	if (__predict_false(error != USBD_IN_PROGRESS && error != 0)) {
		/* Put this Tx buffer back to our free list. */
		STAILQ_INSERT_TAIL(&usc->usc_tx_inactive, data, next);
		return (error);
	}
	ieee80211_release_node(ic, ni);
#endif
	return (0);
}

void
athn_usb_start(struct athn_softc *sc)
{
	struct athn_usb_softc *usc = (struct athn_usb_softc *)sc;
	struct athn_usb_tx_data *bf;
//	struct ieee80211com *ic = &sc->sc_ic;
	struct ieee80211_node *ni;
	struct mbuf *m;

//	if (!(ifp->if_flags & IFF_RUNNING) || ifq_is_oactive(&ifp->if_snd))
//		return;

	if (sc->sc_running == 0) {
		printf("sc_running is 0, not transmitting\n");
		return;
	}

	while ((m = mbufq_dequeue(&sc->sc_snd)) != NULL) {

		/* Buffer taken out here */
		bf = athn_usb_tx_getbuf(usc);
		if (bf == NULL) {
			// Failed to start buffer, prepending
			mbufq_prepend(&sc->sc_snd, m);
//			printf("unable to get buffer, breaking in athn_usb_start\n");
//			printf("tx_inactive count before loop:\n");
			int cnt = 0;
			struct athn_usb_tx_data *iter;
			STAILQ_FOREACH(iter, &usc->usc_tx_inactive, next) cnt++;
//			printf("Inactive: %d\n", cnt);
			cnt = 0;
			STAILQ_FOREACH(iter, &usc->usc_tx_active, next) cnt++;
//			printf("Active: %d\n", cnt);
			cnt = 0;
			STAILQ_FOREACH(iter, &usc->usc_tx_pending, next) cnt++;
//			printf("Pending: %d\n", cnt);
			break;
		}

		ni = (struct ieee80211_node *)m->m_pkthdr.rcvif;

		if (athn_usb_tx(usc, ni, m, bf, NULL) != 0) {
			athn_usb_tx_freebuf(usc, bf);
			/* Frees the mbuf and releases the node reference. */
			ieee80211_tx_complete(ni, m, 1);
			continue;
		}
	}

#if 0
	for (;;) {
		if (TAILQ_EMPTY(&usc->tx_free_list)) {
			ifq_set_oactive(&ifp->if_snd);
			break;
		}
		/* Send pending management frames first. */
		m = mq_dequeue(&ic->ic_mgtq);
		if (m != NULL) {
			ni = m->m_pkthdr.ph_cookie;
			goto sendit;
		}
		if (ic->ic_state != IEEE80211_S_RUN)
			break;

		/* Encapsulate and send data frames. */
		m = ifq_dequeue(&ifp->if_snd);
		if (m == NULL)
			break;
#if NBPFILTER > 0
		if (ifp->if_bpf != NULL)
			bpf_mtap(ifp->if_bpf, m, BPF_DIRECTION_OUT);
#endif
		if ((m = ieee80211_encap(ifp, m, &ni)) == NULL)
			continue;
 sendit:
#if NBPFILTER > 0
		if (ic->ic_rawbpf != NULL)
			bpf_mtap(ic->ic_rawbpf, m, BPF_DIRECTION_OUT);
#endif
		if (athn_usb_tx(sc, m, ni) != 0) {
			ieee80211_release_node(ic, ni);
			ifp->if_oerrors++;
			continue;
		}

		sc->sc_tx_timer = 5;
		ifp->if_timer = 1;
	}
#endif
}

#if 0
int
athn_usb_ioctl(struct ieee80211com *ic, u_long cmd, void *data)
{
//	struct athn_softc *sc = ic->ic_softc;
///	struct ifreq *ifr = (struct ifreq *)data;
//	struct athn_usb_softc *usc = (struct athn_usb_softc *)sc;
//	struct ieee80211com *ic = &sc->sc_ic;
	int error = 0;

//	usbd_ref_incr(usc->sc_udev);

	switch (cmd) {
	case SIOCSIFADDR:
		printf("SIOCIFADDR not implemented!\n");
//		ifp->if_flags |= IFF_UP;
		/* FALLTHROUGH */
	case SIOCSIFFLAGS:
		printf("SIOCSIFFLAGS not implemented!\n");
/*
		if (ifp->if_flags & IFF_UP) {
			if (!(ifp->if_flags & IFF_RUNNING))
				error = athn_usb_init(ifp);
		} else {
			if (ifp->if_flags & IFF_RUNNING)
				athn_usb_stop(ifp);
		}
*/
		break;
	case IEEE80211_IOC_CHANNEL:
//	case SIOCS80211CHANNEL: // OpenBSD version
		printf("SIOCS80211CHANNEL not implemented!\n");
/*
		error = ieee80211_ioctl(ifp, cmd, data);
		if (error == ENETRESET &&
		    ic->ic_opmode == IEEE80211_M_MONITOR) {
			if ((ifp->if_flags & (IFF_UP | IFF_RUNNING)) ==
			    (IFF_UP | IFF_RUNNING)) {
				athn_usb_switch_chan(sc, ic->ic_ibss_chan,
				    NULL);
			}
			error = 0;
		}
*/
		break;
	default: {
		struct ieee80211vap *vap;
//		struct ifnet *ifp;
		printf("default not implemented! cmd = %lu\n", cmd);
		TAILQ_FOREACH(vap, &ic->ic_vaps, iv_next) {
			printf("A VAP failed\n");
//			ifp = vap->iv_ifp;
//			printf("ifp->if_xname: %s\n", ic->ic_name);
		}
		error = ENOTTY;
//		error = ieee80211_ioctl(ifp, cmd, data);
	}

	/*
	if (error == ENETRESET) {
		error = 0;
		if ((ifp->if_flags & (IFF_UP | IFF_RUNNING)) ==
		    (IFF_UP | IFF_RUNNING)) {
			athn_usb_stop(ifp);
			error = athn_usb_init(ifp);
		}
	}
	*/

//	usbd_ref_decr(usc->sc_udev);

	return (error);
}
#endif

int
athn_usb_init(struct athn_softc *sc)
{
	struct athn_usb_softc *usc = (struct athn_usb_softc *)sc;
	struct athn_ops *ops = &sc->ops;
	struct ieee80211com *ic = &sc->sc_ic;
	struct ieee80211_channel *c, *extc;
	struct ieee80211vap *vap;
	struct ar_htc_cap_target hic;
	uint16_t mode;
	int error;

	sc->sc_running = 1;
	usc->flags &= ~ATHN_USB_FLAG_HW_ASLEEP;

	/* Init host async commands ring. */
	ATHN_LOCK(sc);
	usc->cmdq.cur = usc->cmdq.next = usc->cmdq.queued = 0;

	/* Reset RX queue state. */
/*
	STAILQ_INIT(&usc->usc_rx_active);
	STAILQ_INIT(&usc->usc_rx_inactive);
	for (i = 0; i < ATHN_USB_RX_LIST_COUNT; i++) {
	    STAILQ_INSERT_HEAD(&usc->usc_rx_inactive, &usc->rx_data[i], next);
	}
*/
	/* RX_DATA may already be running (started at firmware load). */
	usbd_transfer_stop(usc->usc_xfer[ATHN_RX_DATA]);
	STAILQ_CONCAT(&usc->usc_rx_inactive, &usc->usc_rx_active);
	STAILQ_CONCAT(&usc->usc_tx_inactive, &usc->usc_tx_active);
	STAILQ_CONCAT(&usc->usc_tx_inactive, &usc->usc_tx_pending);

	/* Steal one buffer for beacons.  Only do this if we don't already
	 * own one from a previous init; otherwise we'd leak it. */
	if (usc->tx_bcn == NULL) {
		usc->tx_bcn = STAILQ_FIRST(&usc->usc_tx_inactive);
		STAILQ_REMOVE(&usc->usc_tx_inactive, usc->tx_bcn,
		    athn_usb_tx_data, next);
	}

	/* Reset ATHN_RX_INTR interrupt */
	usbd_transfer_start(usc->usc_xfer[ATHN_RX_INTR]);

	c = ic->ic_curchan;
	extc = NULL;
//	DEBUG_PRINTF("temporarily cutting out iv_bss->ni_chan, DEFINITELY do not ignore this\n");

	/* In case a new MAC address has been configured. */
//	IEEE80211_ADDR_COPY(ic->ic_myaddr, LLADDR(ifp->if_sadl));

	printf("pre swt awake\n");
	error = athn_set_power_awake(sc);
	if (error != 0)
		goto fail;
	printf("post swt awake\n");

	error = athn_usb_wmi_cmd(usc, AR_WMI_CMD_FLUSH_RECV);
	if (error != 0)
		goto fail;

	/* athn_hw_reset() programs the MAC address and BSSID mask. */
	athn_usb_update_macaddr(usc);
	error = athn_hw_reset(sc, c, extc, 1);
	if (error != 0)
		goto fail;
	usc->sc_curchan = c;
	usc->sc_lastchanflags = c->ic_flags;

	printf("life \n");
	ops->set_txpower(sc, c, extc);
	printf("fe1 \n");

	mode = htobe16(IEEE80211_IS_CHAN_2GHZ(c) ?
	    AR_HTC_MODE_11NG : AR_HTC_MODE_11NA);

	error = athn_usb_wmi_xcmd(usc, AR_WMI_CMD_SET_MODE,
	    &mode, sizeof(mode), NULL);
	if (error != 0)
		goto fail;

	error = athn_usb_wmi_cmd(usc, AR_WMI_CMD_ATH_INIT);
	if (error != 0)
		goto fail;

	error = athn_usb_wmi_cmd(usc, AR_WMI_CMD_START_RECV);
	if (error != 0)
		goto fail;

	printf("aaaabbbbb\n");
	athn_rx_start(sc);
	printf("ccccc aaaabbbbb\n");

	/*
	 * Create a firmware VAP with its own node for every vap, as Linux
	 * ath9k_htc_add_interface() does when an interface comes up.
	 */
	usc->free_node_slots = 0xff;
	usc->fw_vif_slots = 0;
	TAILQ_FOREACH(vap, &ic->ic_vaps, iv_next) {
		error = athn_usb_vap_fw_create(usc, (struct athn_vap *)vap);
		if (error != 0)
			goto fail;
	}

	/* Update target capabilities. */
	memset(&hic, 0, sizeof(hic));
	hic.ampdu_limit = htobe32(0x0000ffff);
	hic.ampdu_subframes = 20;
	hic.txchainmask = sc->txchainmask;
	DPRINTF(("updating target configuration\n"));
	error = athn_usb_wmi_xcmd(usc, AR_WMI_CMD_TARGET_IC_UPDATE,
	    &hic, sizeof(hic), NULL);
	if (error != 0)
		goto fail;

	/* Queue Rx xfers. */
	usbd_transfer_start(usc->usc_xfer[ATHN_RX_DATA]);

	/* Enable interrupts on the target.  Without this the firmware
	 * never signals events and the device appears dead after an
	 * ifconfig down/up cycle. */
	error = athn_usb_wmi_cmd(usc, AR_WMI_CMD_ENABLE_INTR);
	if (error != 0)
		goto fail;

	/* We're ready to go. */
	sc->sc_running = 1;
	printf("Setting sc->sc_running = 1\n");

	printf("Stuff below this needs to be updated...\n");
	ATHN_UNLOCK(sc);
	return (0);
#if 0
	/* We're ready to go. */
	ifp->if_flags |= IFF_RUNNING;
	ifq_clr_oactive(&ifp->if_snd);

#ifdef notyet
	if (ic->ic_flags & IEEE80211_F_WEPON) {
		/* Install WEP keys. */
		for (i = 0; i < IEEE80211_WEP_NKID; i++)
			athn_usb_set_key(ic, NULL, &ic->ic_nw_keys[i]);
	}
#endif
	if (ic->ic_opmode == IEEE80211_M_MONITOR)
		ieee80211_new_state(ic, IEEE80211_S_RUN, -1);
	else
		ieee80211_new_state(ic, IEEE80211_S_SCAN, -1);
#endif
//	athn_usb_wait_async(usc);
 fail:
	/* sc_running was set at the top; do not leave it set on failure,
	 * or detach/athn_usb_start() treat a half-initialized target as up. */
	sc->sc_running = 0;
	ATHN_UNLOCK(sc);
	printf("Device failed to load, athn_usb_init\n");
//	athn_usb_stop(ifp);
	return (error);
}

static int
athn_usb_suspend(device_t self)
{
#if 0
	int error;
	struct athn_usb_softc *usc = device_get_softc(self);
	// Transparent handler
	error = athn_usb_stop(sc);

	return (error);
#endif
	printf("Currently athn_usb_suspend disabled\n");
	return 1;
}


void
athn_usb_stop(struct athn_softc *sc)
{
	struct athn_usb_softc *usc = (struct athn_usb_softc *)sc;
	int i;
	uint8_t sta_index;
	struct athn_usb_tx_data *data;

	printf("Calling athn_usb_stop\n");
	if (sc->sc_attached == 0) {
		printf("Exiting athn_usb_stop because already detached...\n");
		return;
	}

	/*
	 * net80211 stops the device when the last vap goes down, and detach
	 * stops it too, so two stops can overlap while one of them sleeps.
	 * One would then power the chip down while the other still sends
	 * firmware commands, after which the firmware no longer answers.
	 * Wait for a stop in progress, which leaves nothing to do here.
	 */
	ATHN_LOCK(sc);
	if (usc->stopping) {
		while (usc->stopping)
			mtx_sleep(&usc->stopping, &sc->sc_mtx, 0, "athnstop",
			    hz);
		ATHN_UNLOCK(sc);
		return;
	}
	usc->stopping = 1;

	/*
	 * Stop transmitting before the firmware is told to stop, as
	 * mac80211 stops its queues before ath9k_htc_stop(). Clearing
	 * sc_running makes athn_usb_start() and athn_usb_raw_xmit() refuse
	 * new frames. Frames still queued here are dropped, and the transfer
	 * in flight is allowed to complete, since cancelling it could leave
	 * a partial frame in the firmware.
	 */
	sc->sc_running = 0;
	while ((data = STAILQ_FIRST(&usc->usc_tx_pending)) != NULL) {
		STAILQ_REMOVE_HEAD(&usc->usc_tx_pending, next);
		athn_usb_tx_done(usc, data, 1);
	}
	for (i = 0; i < 100 && !STAILQ_EMPTY(&usc->usc_tx_active); i++)
		mtx_sleep(&usc->usc_tx_active, &sc->sc_mtx, 0, "athntxw",
		    MAX(1, hz / 100));
	ATHN_UNLOCK(sc);
	/*
	sc->sc_tx_timer = 0;
	ifp->if_timer = 0;
	ifp->if_flags &= ~IFF_RUNNING;
	ifq_clr_oactive(&ifp->if_snd);
	*/

//	ieee80211_new_state(ic, IEEE80211_S_INIT, -1);

	/* Keep the calibration task from starting the timer again. */
	ATHN_LOCK(sc);
	usc->usc_calib_on = 0;
	ATHN_UNLOCK(sc);

	/* Drain callouts before lock */
	callout_drain(&sc->scan_to);
	callout_drain(&sc->calib_to);
	taskqueue_drain(taskqueue_thread, &usc->usc_calib_task);

	/* Wait for all async commands to complete. They take the lock. */
	athn_usb_wait_async(usc);

	ATHN_LOCK(sc);

	/* Disable interrupts, drain, stop recv and flush pending actions */
	(void)athn_usb_wmi_cmd(usc, AR_WMI_CMD_DISABLE_INTR);
	(void)athn_usb_wmi_cmd(usc, AR_WMI_CMD_DRAIN_TXQ_ALL);
	(void)athn_usb_wmi_cmd(usc, AR_WMI_CMD_STOP_RECV);
	(void)athn_usb_wmi_cmd(usc, AR_WMI_CMD_FLUSH_RECV);

	/* Remove the peer nodes, then every firmware VAP with its own node. */
	for (sta_index = 0; sta_index < AR_USB_MAX_STA; sta_index++) {
		if (usc->free_node_slots & (1 << sta_index))
			continue;
		if (athn_usb_is_vif_sta(usc, sta_index))
			continue;
		(void)athn_usb_wmi_xcmd(usc, AR_WMI_CMD_NODE_REMOVE,
		    &sta_index, sizeof(sta_index), NULL);
	}
	for (i = 0; i < ATHN_USB_MAX_VAP; i++)
		athn_usb_vap_fw_remove(usc, i);

	usc->free_node_slots = 0xff;

	/*
	 * Power down exactly like ath9k_htc_stop() (and OpenBSD's
	 * athn_usb_stop()); this is not a redundant "double reset":
	 *
	 * ath9k_hw_phy_disable(): reset_reg(WARM) + init_pll
	 * ath9k_hw_disable(): setpower(AWAKE) + reset_reg(COLD) + init_pll
	 * ath9k_htc_setpower(FULL_SLEEP)
	 */
	athn_reset(sc, 0);
	athn_init_pll(sc, NULL);
	(void)athn_set_power_awake(sc);
	athn_reset(sc, 1);
	athn_init_pll(sc, NULL);
	athn_set_power_sleep(sc);
	usc->flags |= ATHN_USB_FLAG_HW_ASLEEP;

	ATHN_UNLOCK(sc);

	/* Drain remaining interrupts */
	usbd_transfer_drain(usc->usc_xfer[ATHN_TX_DATA]);
	ATHN_LOCK(sc);
	athn_usb_tx_flush(usc);
	ATHN_UNLOCK(sc);
	usbd_transfer_drain(usc->usc_xfer[ATHN_RX_DATA]);
	usbd_transfer_drain(usc->usc_xfer[ATHN_TX_INTR]);
	usbd_transfer_drain(usc->usc_xfer[ATHN_RX_INTR]);

	/* Flush Rx stream. */
	m_freem(usc->rx_stream.m);
	usc->rx_stream.m = NULL;
	usc->rx_stream.left = 0;

	/* Return beacon to inactive pool */
	if (usc->tx_bcn != NULL) {
		STAILQ_INSERT_TAIL(&usc->usc_tx_inactive, usc->tx_bcn, next);
		usc->tx_bcn = NULL;
	}

	usc->sc_curchan = NULL;
	sc->sc_running = 0;
	printf("Setting sc->sc_running = 0\n");

	ATHN_LOCK(sc);
	usc->stopping = 0;
	wakeup(&usc->stopping);
	ATHN_UNLOCK(sc);
}

static device_method_t athn_usb_methods[] = {
	/* Device interface */
	DEVMETHOD(device_probe,		athn_usb_match),
	DEVMETHOD(device_attach,	athn_usb_attach),
	DEVMETHOD(device_detach,	athn_usb_detach),
	DEVMETHOD(device_suspend,	athn_usb_suspend),
	DEVMETHOD(device_resume,	athn_usb_resume),

	DEVMETHOD_END
};

static driver_t athn_usb_driver = {
	.name = "athn",
	.methods = athn_usb_methods,
	.size = sizeof(struct athn_usb_softc)
};

DRIVER_MODULE(athn_usb, uhub, athn_usb_driver, NULL, NULL);
MODULE_VERSION(athn_usb, 1);
MODULE_DEPEND(athn_usb, usb, 1, 1, 1);
MODULE_DEPEND(athn_usb, wlan, 1, 1, 1);
MODULE_DEPEND(athn_usb, athn, 1, 1, 1);
//MODULE_DEPEND(athn_usb, athn-ar9271fw, 0f, 1, 1);

USB_PNP_HOST_INFO(athn_devs);
