/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * HiSilicon HiSTB transport stream demultiplexer internal definitions.
 */
#ifndef _HISTB_DMX_INTERNAL_H
#define _HISTB_DMX_INTERNAL_H

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/dvb/ca.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/mutex.h>
#include <linux/reset.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include <media/dmxdev.h>
#include <media/dvb_demux.h>
#include <media/dvb_frontend.h>
#include <media/dvbdev.h>

#define HISTB_DMX_MAX_INPUTS		6
#define HISTB_DMX_MAX_FILTERS		256
#define HISTB_DMX_HW_CHANNELS		96
#define HISTB_DMX_CA_SLOTS		32
#define HISTB_DMX_CA_ALIASES		4

#define HISTB_TS_PACKET_SIZE		188
/* Generic full-multiplex mode keeps large blocks to absorb IRQ latency. */
#define HISTB_TS_PACKETS_PER_BLOCK	256
#define HISTB_TS_BLOCK_SIZE		(HISTB_TS_PACKET_SIZE * \
					 HISTB_TS_PACKETS_PER_BLOCK)
#define HISTB_TS_BLOCK_COUNT		32
#define HISTB_TS_DEFAULT_BLOCK_COUNT	16
#define HISTB_TS_LEGACY_BLOCK_COUNT	32
#define HISTB_FQ_DEPTH			(HISTB_TS_BLOCK_COUNT + 1)
#define HISTB_OQ_DEPTH			HISTB_TS_BLOCK_COUNT
#define HISTB_IRQ_DRAIN_PASSES		HISTB_OQ_DEPTH
#define HISTB_QUEUE_RECOVERY_LIMIT	3
#define HISTB_DMX_FLUSH_POLL_ATTEMPTS	0x1000
#define HISTB_DMX_CLEAR_TIMEOUT_US	100000
#define HISTB_PARTIAL_POLL_MS		20

#define HISTB_FQ_REC_BASE		2
#define HISTB_FQ_ALMOST_FULL		4
#define HISTB_OQ_ALMOST_FULL		4
#define HISTB_OQ_IRQ_THRESHOLD		1

#define GK6323_DMX_POWER		0x0a30
#define GK6323_DMX_CLK_DVB		BIT(14)
#define GK6323_DMX_POWER_MASK		(GENMASK(9, 0) | GENMASK(15, 14) | GENMASK(25, 24))
#define GK6323_DMX_POWER_DEFAULT	(GENMASK(2, 1) | GENMASK(25, 24))
#define GK6323_DMX_RAM_CLK_AUTO0	0x0a38
#define GK6323_DMX_RAM_CLK_AUTO1	0xc158

#define HISTB_TS_INTERFACE(port)	(0x1100 + (port) * 0x100)
#define HISTB_TS_DUMMY_FORCE(port)	(0x11d0 + (port) * 0x100)
#define HISTB_TS_COUNT(port)		(0x1104 + (port) * 0x100)
#define HISTB_TS_COUNT_CTRL(port)	(0x1108 + (port) * 0x100)
#define HISTB_TS_ERROR_COUNT(port)	(0x110c + (port) * 0x100)
#define HISTB_TS_ERROR_CTRL(port)	(0x1110 + (port) * 0x100)
#define HISTB_TS_AFIFO_STATUS(port)	(0x1118 + (port) * 0x100)
#define HISTB_TS_SYNCON_TH		GENMASK(2, 0)
#define HISTB_TS_SYNCOFF_TH		GENMASK(5, 4)
#define HISTB_TS_FIFO_RATE		GENMASK(10, 8)
#define HISTB_TS_FIFO_MODE		BIT(11)
#define HISTB_TS_SERIAL_2BIT		BIT(12)
#define HISTB_TS_SERIAL_NOSYNC		BIT(14)
#define HISTB_TS_SERIAL_NOVALID		BIT(15)
#define HISTB_TS_NOSYNC_204		BIT(16)
#define HISTB_TS_DUMMY_SYNC		BIT(19)
#define HISTB_TS_SYNC_MODE		GENMASK(21, 20)
#define HISTB_TS_SYNC_CLEAR		BIT(28)
#define HISTB_TS_SERIAL			BIT(29)
#define HISTB_TS_DATA_LINE_0		BIT(30)
#define HISTB_TS_PORT_ENABLE		BIT(31)
#define HISTB_TS_COUNTER_START		1


#define HISTB_SWITCH_IP0		0x10
#define HISTB_SWITCH_CFG0		0x3a00
#define HISTB_SWITCH_CFG1		0x3a04
#define HISTB_SWITCH_FAKE_ENABLE		0x3a10
#define HISTB_SWITCH_FAKE_ENABLE_BIT	BIT(31)
#define HISTB_DMX_CTRL_FUNC		0x3a30
#define HISTB_DMX_GLB_CTRL2(id)		(0x3b04 + (id) * 0x10)
#define HISTB_DMX_GLB_CTRL3(id)		(0x3b08 + (id) * 0x10)
#define HISTB_DMX_GLB_FLUSH		0x3a80
#define HISTB_DMX_FLUSH_CHANNEL		GENMASK(6, 0)
#define HISTB_DMX_FLUSH_TYPE		GENMASK(9, 8)
#define HISTB_DMX_FLUSH_COMMAND		BIT(12)
#define HISTB_DMX_FLUSH_DONE		BIT(16)
#define HISTB_DMX_FLUSH_TYPE_RECORD	2
#define HISTB_DMX_SPS_REF_REC_CHANNEL	GENMASK(15, 8)
#define HISTB_DMX_SPS_REF_REC_INVALID	0xff
#define HISTB_DMX_SPS_PAUSE_TS_TAIL	BIT(20)
#define HISTB_DMX_MODE0			0x3e40
#define HISTB_DMX_MODE0_PID_COPY	BIT(0)
#define HISTB_DMX_REC_TYPE_DESCRAM_TS	1
#define HISTB_DMX_REC_TYPE_SCRAM_TS	3
#define HISTB_DMX_REC_TYPE_ALL_TS	4
#define HISTB_DMX_REC_BUF		GENMASK(14, 8)
#define HISTB_DMX_REC_BUF_ENABLE	BIT(16)
#define HISTB_DMX_REC_BUF_INVALID	FIELD_MAX(HISTB_DMX_REC_BUF)

#define HISTB_DMX_PID_CTRL(id)		(0x3000 + (id) * 4)
#define HISTB_DMX_PID_EN(id)		(0x3200 + (id) * 4)
#define HISTB_DMX_PID_VALUE(id)		(0x3400 + (id) * 4)
#define HISTB_DMX_PID_REC_BUF(id)	(0x3600 + (id) * 4)
#define HISTB_DMX_CHANNEL_TS_COUNT(id)	(0xda00 + (id) * 4)
#define HISTB_DMX_PID_DATA_TYPE		GENMASK(1, 0)
#define HISTB_DMX_PID_CW_INDEX		GENMASK(6, 2)
#define HISTB_DMX_PID_DESCRAMBLE	BIT(7)
#define HISTB_DMX_PID_AF_MODE		GENMASK(9, 8)
#define HISTB_DMX_PID_PUSI_DISABLE	BIT(14)
#define HISTB_DMX_PID_CC_REPEAT		BIT(15)
#define HISTB_DMX_PID_TS_POST		BIT(16)
#define HISTB_DMX_PID_REC_DMX		GENMASK(6, 4)
#define HISTB_DMX_PID_VALUE_MASK	GENMASK(12, 0)
#define HISTB_DMX_PID_REC_OQ		GENMASK(6, 0)

#define HISTB_DMX_CW_SET		0x3b80
#define HISTB_DMX_CW_DATA		0x3b84
#define HISTB_DMX_CA_INFO0		0x3b90
#define HISTB_DMX_CA_ENTROPY		0x3ba8
#define HISTB_DMX_CHAN_CW_TAB(id)	(0x3be0 + ((id) / 16) * 4)
#define HISTB_DMX_CW_WORD		GENMASK(1, 0)
#define HISTB_DMX_CW_PARITY		BIT(8)
#define HISTB_DMX_CW_GROUP		GENMASK(13, 9)
#define HISTB_DMX_CW_TYPE		GENMASK(23, 16)
#define HISTB_DMX_CW_IV		BIT(24)
#define HISTB_DMX_CA_HARDONLY_CSA2	BIT(0)
#define HISTB_DMX_CA_DISABLE_CSA2	BIT(8)

/* CA_SET_PID was removed from current UAPI, but OSCam still uses its ABI. */
struct histb_ca_pid {
	u32 pid;
	s32 index;
};

#define HISTB_CA_SET_PID	_IOW('o', 135, struct histb_ca_pid)

/* Secure (encrypted) CW descriptor for ADVCA hardware. */
struct histb_ca_descr_enc {
	u32 index;
	u32 parity;
	u8 cw[8];
	u32 ca_type;
	u32 keyladder_level;
	u32 encrypted;
};

#define HISTB_CA_SET_DESCR_ENC	_IOW('o', 136, struct histb_ca_descr_enc)

/* 16-byte smartcard session key (SK) loaded into the ADVCA key ladder. */
struct histb_ca_sk {
	u8 sk[16];
};

#define HISTB_CA_SET_SK		_IOW('o', 137, struct histb_ca_sk)

/*
 * ADVCA key-ladder and secure key-group SiP SMC service (EL3):
 *   cmd 1: load 16-byte session key in a3..a6; returns status in a0
 *          (zero on success) and CW_SECURE_FLAG readback in a1.
 *   cmd 2: decrypt 8-byte cipher CW (a3..a4, zero-padded in a5..a6) into
 *          demux key group key_addr = slot * 2 + parity (a2).
 *   cmd 3: clear secure key group (a2 = slot, a3 = HISTB_ADVCA_CLEAR_MAGIC).
 */
#define HISTB_ADVCA_SIP		0xc200a001UL
#define HISTB_ADVCA_CMD_SK	1
#define HISTB_ADVCA_CMD_CW	2
#define HISTB_ADVCA_CMD_CLEAR	3
#define HISTB_ADVCA_CLEAR_MAGIC	0x434c5247U	/* "CLRG" */

#define HISTB_REC_BUF_SET(id)		(0x8400 + (id) * 4)
#define HISTB_DMX_REC_SET(id)		(0x84d0 + (id) * 4)
#define HISTB_REC_BUF_ID			GENMASK(7, 0)
#define HISTB_REC_BUF_VALID		BIT(12)
#define HISTB_REC_BUF_INVALID		FIELD_MAX(HISTB_REC_BUF_ID)

#define HISTB_PVR_INT_SCAN		0x0000
#define HISTB_ENA_PVR_INT		0x0004
#define HISTB_PVR_INT_DATA_AVAILABLE	BIT(8)
#define HISTB_INT_FQ_CHANNEL0		0xc028
#define HISTB_RAW_FQ_CHANNEL0		0xc020
#define HISTB_ENA_FQ_CHANNEL0		0xc030
#define HISTB_TYPE_FQ_CHANNEL0		0xc038
#define HISTB_RAW_OQ_DESC0		0xc040
#define HISTB_INT_OQ_DESC0		0xc050
#define HISTB_ENA_OQ_DESC0		0xc060
#define HISTB_CLR_OQ_SMMU0		0xcf10
#define HISTB_ENA_OQ_SMMU0		0xcf30
#define HISTB_RAW_CLEAR_CHANNEL		0xc0e0
#define HISTB_CLEAR_CHANNEL_COMMAND	0xc184
#define HISTB_CLEAR_CHANNEL_ID		GENMASK(7, 0)
#define HISTB_CLEAR_CHANNEL_START	BIT(8)
#define HISTB_CLEAR_CHANNEL_TYPE		GENMASK(10, 9)
#define HISTB_CLEAR_CHANNEL_DONE	BIT(0)
#define HISTB_CLEAR_CHANNEL_RECORD	1
#define HISTB_INT_STA_TYPE		0xc100
#define HISTB_ENA_INT_TYPE		0xc104
#define HISTB_INT_STA_ALL		0xc110
#define HISTB_ENA_INT_ALL		0xc114
#define HISTB_OQ_ENABLE0			0xc130
#define HISTB_FQ_ENABLE0			0xc140
#define HISTB_REC_TSCNT_CFG0		0xc1e0
#define HISTB_SCD_TSCNT_ENABLE		0xc1f0
#define HISTB_FQ_INIT_DONE		0xc160
#define HISTB_OQ_INIT_DONE		0xc164
#define HISTB_DESC_O_IRQ_REGION0	BIT(4)
#define HISTB_FQ_IRQ_REGION0		BIT(2)
#define HISTB_INT_ALL			BIT(0)
#define HISTB_INT_TYPE_REGION0		(HISTB_FQ_IRQ_REGION0 | \
					 HISTB_DESC_O_IRQ_REGION0)
#define HISTB_DMX_CLR_WAIT_TIME		0xc180
#define HISTB_DMX_CLR_WAIT_DEFAULT	0x2400

#define HISTB_FQ_WORD0(id)		(0xd000 + (id) * 0x10)
#define HISTB_FQ_WORD1(id)		(0xd004 + (id) * 0x10)
#define HISTB_FQ_WORD2(id)		(0xd008 + (id) * 0x10)
#define HISTB_FQ_WORD3(id)		(0xd00c + (id) * 0x10)

#define HISTB_OQ_WORD0(id)		(0xe000 + (id) * 0x10)
#define HISTB_OQ_WORD1(id)		(0xe004 + (id) * 0x10)
#define HISTB_OQ_WORD2(id)		(0xe008 + (id) * 0x10)
#define HISTB_OQ_WORD3(id)		(0xe00c + (id) * 0x10)
#define HISTB_OQ_WORD4(id)		(0xe800 + (id) * 0x10)
#define HISTB_OQ_WORD5(id)		(0xe804 + (id) * 0x10)
#define HISTB_OQ_WORD6(id)		(0xe808 + (id) * 0x10)
#define HISTB_OQ_WORD7(id)		(0xe80c + (id) * 0x10)
#define HISTB_OQ_INTERRUPT_COUNT(id)	(0xd800 + (id) * 0x4)
#define HISTB_OQ_WRITE_PTR		GENMASK(9, 0)
#define HISTB_OQ_BUFFER_VALID		BIT(7)

enum histb_ts_mode {
	HISTB_TS_PARALLEL_VALID,
	HISTB_TS_PARALLEL_NOSYNC_188,
	HISTB_TS_PARALLEL_NOSYNC_204,
	HISTB_TS_PARALLEL_NOSYNC_AUTO,
	HISTB_TS_SERIAL_SYNC,
	HISTB_TS_SERIAL_NOSYNC_MODE,
	HISTB_TS_SERIAL_NOSYNC_NOVALID_MODE,
};

struct histb_fq_desc {
	__le32 start_addr;
	__le32 buf_len;
};

struct histb_oq_desc {
	__le32 start_addr;
	__le32 ca_ctrl_buf_len;
	__le32 pvr_ctrl_data_len;
	__le32 reserved;
};

struct histb_ts_buffer {
	void *cpu;
	dma_addr_t dma;
};

struct histb_dmx;

struct histb_dmx_ram {
	struct histb_ip_desc *ring;
	dma_addr_t dma;
	struct histb_ts_buffer data;
	u32 write;
	u32 fill;
};

struct histb_dmx_channel {
	bool used;
	u8 input;
	u16 pid;
	unsigned int refs;
};

struct histb_dmx_input {
	struct histb_dmx *dmx;
	u32 port;
	enum histb_ts_mode mode;
	bool clock_inverted;
	bool legacy_ts_tuning;
	bool hardware_pid_filtering;
	unsigned int block_count;
	unsigned int fq_depth;
	unsigned int oq_depth;
	u32 serial_data_line;
	struct clk *clk;
	struct histb_dmx_ram *ram;

	struct mutex lock; /* Serializes feed state and queue processing. */
	unsigned int feed_count;
	unsigned int bound_feed_count; /* Feeds owning a hardware TS path. */
	unsigned int memory_writers;
	unsigned int all_pid_count;
	unsigned int software_feed_count;
	DECLARE_BITMAP(software_feeds, HISTB_DMX_MAX_FILTERS);
	bool running;
	bool record_enabled;
	bool selected_pid_mode;
	bool descrambled_record_mode;
	bool queue_faulted;
	bool flush_faulted;
	s8 ca_pid_slot[DMX_MAX_PID];
	s8 ca_slot_hw[HISTB_DMX_CA_SLOTS];
	u8 ca_cw[HISTB_DMX_CA_SLOTS][2][8];
	bool ca_cw_valid[HISTB_DMX_CA_SLOTS][2];
	bool ca_cw_encrypted[HISTB_DMX_CA_SLOTS][2];

	struct histb_ts_buffer buffers[HISTB_TS_BLOCK_COUNT];
	struct histb_fq_desc *fq_desc;
	dma_addr_t fq_dma;
	struct histb_oq_desc *oq_desc;
	dma_addr_t oq_dma;
	u16 fq_write;
	u16 oq_read;
	u32 partial_addr;
	u32 partial_len;
	u8 fq_id;
	u8 oq_id;
	u8 rec_id;

	struct dvb_adapter adapter;
	char adapter_name[32];
	struct dvb_device *ca_devs[HISTB_DMX_CA_ALIASES];
	struct dvb_demux demux;
	struct dmxdev dmxdev;
	struct dmx_frontend hw_frontend;
	struct dmx_frontend mem_frontend;
	struct i2c_client *frontend_client;
	struct dvb_frontend *frontend;
	void (*frontend_release)(struct dvb_frontend *frontend);
	bool adapter_registered;
	unsigned int ca_registered;
	unsigned int ca_open_count;
	bool demux_registered;
	bool dmxdev_registered;
	bool hw_frontend_registered;
	bool mem_frontend_registered;
	bool frontend_registered;

	/* Updated by the threaded drain path. */
	u64 irq_events;
	u64 blocks_done;
	u64 bytes_done;
	u64 partial_reads;
	u64 invalid_desc;
	u64 misaligned_desc;
	u64 queue_recoveries;
	u64 queue_recovery_failures;
	u64 flush_failures;
	u64 clear_commands;
	u64 clear_pre_busy;
	u64 clear_slow_completions;
	u64 clear_timeouts;
	u64 fq_almost_full;
	u64 fq_overflows;
	unsigned int queue_recovery_attempts;
};

struct histb_dmx_soc {
	unsigned int inputs;
	unsigned int demuxes;
	bool has_advca;
	bool has_power_control;
	bool has_ram_input;
	bool oq_smmu_bypass_active_high;
};

enum histb_dmx_hw_state {
	HISTB_DMX_HW_OFF = 0,
	HISTB_DMX_HW_READY,
	HISTB_DMX_HW_FAULTED,
	HISTB_DMX_HW_REMOVED,
};

struct histb_dmx {
	const struct histb_dmx_soc *soc;
	struct kref ref;
	struct device *dev;
	struct delayed_work partial_work;
	void __iomem *regs;
	struct reset_control *reset;
	struct clk_bulk_data core_clks[3];
	struct histb_dmx_input inputs[HISTB_DMX_MAX_INPUTS];
	unsigned int input_count;
	int irq;
	spinlock_t reg_lock; /* Protects shared register updates. */
	struct mutex ca_lock; /* Serializes PID channels and clear-CW slots. */
	struct histb_dmx_channel channels[HISTB_DMX_HW_CHANNELS];
	DECLARE_BITMAP(ca_slots, HISTB_DMX_CA_SLOTS);
	DECLARE_BITMAP(ca_slots_quarantined, HISTB_DMX_CA_SLOTS);
	pid_t ca_owner; /* tgid allowed to hold CA nodes when exclusive. */
	pid_t ca_reject_logged;
	bool sec_flag_logged;
	u32 ca_info;
	bool normal_csa2;
	u32 irq_pending;
	u32 fq_pending;
	u32 fq_overflow_pending;
	u32 active_oqs;
	bool irq_live;
	bool clear_engine_faulted;
	bool clocks_enabled;
	enum histb_dmx_hw_state hw_state; /* Serialized by ca_lock. */
};

static inline bool histb_dmx_hw_ready(const struct histb_dmx *dmx)
{
	return READ_ONCE(dmx->hw_state) == HISTB_DMX_HW_READY;
}

static inline int histb_dmx_hw_error(const struct histb_dmx *dmx)
{
	return READ_ONCE(dmx->hw_state) == HISTB_DMX_HW_REMOVED ?
		-ENODEV : -EIO;
}


static inline bool histb_dmx_select_pid(const struct histb_dmx_input *input)
{
	return input->hardware_pid_filtering && !input->all_pid_count &&
	       !input->software_feed_count;
}

static inline unsigned int histb_dmx_channel_id(struct histb_dmx *dmx,
						struct histb_dmx_channel *channel)
{
	return channel - dmx->channels;
}

/* Context reference counting (histb-dmx-core.c). */
void histb_dmx_put_context(void *data);

/* Hardware register, port, record, flush & IRQ helpers (histb-dmx-hw.c). */
void histb_dmx_update_bits(struct histb_dmx *dmx, u32 offset,
			   u32 mask, u32 value);
void histb_dmx_set_pvr_irq_locked(struct histb_dmx *dmx, bool enable);
void histb_dmx_set_oq_irq_locked(struct histb_dmx *dmx, u32 mask, u32 value);
void histb_dmx_set_fq_irq_locked(struct histb_dmx *dmx, u32 mask, u32 value);
bool histb_dmx_irq_owned_locked(struct histb_dmx *dmx);
u32 histb_dmx_capture_fq_locked(struct histb_dmx *dmx);
u32 histb_dmx_capture_oq_locked(struct histb_dmx *dmx,
				bool preserve_active, u32 *orphan);
void histb_dmx_set_irq_live(struct histb_dmx *dmx, bool live);
void histb_dmx_mask_all_interrupts(struct histb_dmx *dmx);
int histb_dmx_init_original(struct histb_dmx *dmx);
void histb_dmx_set_oq_irq(struct histb_dmx_input *input, bool enable);
void histb_dmx_configure_port(struct histb_dmx_input *input);
void histb_dmx_route_input(struct histb_dmx_input *input, u32 source);
struct histb_ts_buffer *histb_dmx_find_buffer(struct histb_dmx_input *input,
					      u32 dma);
void histb_dmx_set_record(struct histb_dmx_input *input, bool enable,
			  u32 record_type);
void histb_dmx_sync_record_mode_locked(struct histb_dmx_input *input);
void histb_dmx_init_descriptors(struct histb_dmx_input *input);
void histb_dmx_set_dummy_sync(struct histb_dmx_input *input, bool enable);
void histb_dmx_log_stream_state(struct histb_dmx_input *input);
void histb_dmx_log_channel_state_locked(struct histb_dmx_input *input, u16 pid);
int histb_dmx_flush_channel(struct histb_dmx *dmx, unsigned int channel_id);
int histb_dmx_flush_record_path_locked(struct histb_dmx_input *input);

/* PID channel & ADVCA/CSA2 key management (histb-dmx-ca.c). */
extern const struct dvb_device histb_dmx_ca_device;

struct histb_dmx_channel *
histb_dmx_find_channel_locked(struct histb_dmx_input *input, u16 pid);
int histb_dmx_clear_cw_locked(struct histb_dmx *dmx, unsigned int slot);
int histb_dmx_replay_cw_locked(struct histb_dmx *dmx,
			       struct histb_dmx_input *input,
			       unsigned int index, unsigned int slot);
void histb_dmx_set_channel_ca_locked(struct histb_dmx_input *input,
				     unsigned int channel_id, int slot);
void histb_dmx_set_channel_record_locked(struct histb_dmx_input *input,
					 unsigned int channel_id, bool enable);
void histb_dmx_program_channel_locked(struct histb_dmx_input *input,
				      unsigned int channel_id, u16 pid);
int histb_dmx_get_channel_locked(struct histb_dmx_input *input, u16 pid);
int histb_dmx_put_channel_locked(struct histb_dmx_input *input, u16 pid);
bool histb_dmx_uses_hardware_ca_locked(const struct histb_dmx_input *input);

/* Memory-fed transport stream input. */
int histb_dmx_ram_alloc(struct histb_dmx_input *input);
void histb_dmx_ram_start(struct histb_dmx_input *input);
void histb_dmx_ram_stop(struct histb_dmx_input *input);
int histb_dmx_ram_write(struct dmx_demux *dmx, const char __user *buf, size_t len);

/* Stream lifecycle, feeds, ring drain & IRQ handler (histb-dmx-stream.c). */
void histb_dmx_restart_streams(struct histb_dmx *dmx);
bool histb_dmx_has_active_readers(struct histb_dmx_input *input);
void histb_dmx_report_queue_error(struct histb_dmx_input *input);
int histb_dmx_stop_stream(struct histb_dmx_input *input);
int histb_dmx_drain_stream_locked(struct histb_dmx_input *input);
int histb_dmx_update_stream_mode_locked(struct histb_dmx_input *input);
int histb_dmx_connect_frontend(struct dmx_demux *demux, struct dmx_frontend *frontend);
int histb_dmx_disconnect_frontend(struct dmx_demux *demux);
int histb_dmx_start_feed(struct dvb_demux_feed *feed);
int histb_dmx_stop_feed(struct dvb_demux_feed *feed);
void histb_dmx_partial_work(struct work_struct *work);
irqreturn_t histb_dmx_irq(int irq, void *data);
irqreturn_t histb_dmx_irq_thread(int irq, void *data);

#endif /* _HISTB_DMX_INTERNAL_H */
