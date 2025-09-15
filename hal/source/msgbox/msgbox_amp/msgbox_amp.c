/*
 * this is only for , adopt to other must change the m and n.
 */
#include "../platform-msgbox.h"
#include "hal_msgbox.h"
#include "hal_interrupt.h"
#ifdef CONFIG_ARCH_SUN20IW2
#ifdef CONFIG_ARCH_XTENXA /* only for dsp */
#include "aw_io.h"
#endif
#endif
#include "hal_clk.h"
#include "hal_reset.h"
#include "hal_mutex.h"
#include "hal_log.h"
#include <hal_time.h>
#ifdef CONFIG_DRIVERS_MSGBOX_SUPPORT_TXDONE_IRQ
#include <hal_sem.h>
#endif
#ifdef CONFIG_STANDBY
#include <standby/standby.h>
#endif

#ifdef CONFIG_COMPONENTS_PM
#include "pm_devops.h"
#endif

static hal_spinlock_t msgbox_lock;
static LIST_HEAD(msgbox_list_head);

#define MSGBOX_IRQ_UNHANDLED_LIMIT	(10)
#define MSGBOX_MAX_QUEUE		(8)

/* irq will occurred if msg cnt < threshold */
#define MSGBOX_TX_FIFO_THRESHOLD	MSGBOX_MAX_QUEUE
#define MSGBOX_TX_WAIT_MS		(2000)

#ifdef MSGBOX_BEBUG
#define mb_dbg(fmt, arg...)		hal_log_err(fmt, ##arg)
#else
#define mb_dbg(fmt, arg...)		hal_log_debug(fmt, ##arg)
#endif
#define mb_info(fmt, arg...)		hal_log_err(fmt, ##arg)
#define mb_warn(fmt, arg...)		hal_log_err(fmt, ##arg)
#define mb_err(fmt, arg...)		hal_log_err(fmt, ##arg)
#define mb_warn_once(fmt, arg...) \
	do { \
		static int is_print = 0; \
		if (is_print) \
			break; \
		is_print = 1; \
		mb_warn(fmt, ##arg); \
	} while (0)
#define mb_err_cond(_cond, fmt, arg...) \
	do { \
		if (!(_cond)) \
			break; \
		mb_err(fmt, ##arg); \
	} while (0)

#ifdef MSGBOX_BEBUG
#define mb_assert(_x)		hal_assert(_x)
#else
#define mb_assert(_x)		mb_err_cond(!(_x), "msgbox error at %s() %u", __func__, __LINE__)
#endif

#define reg_read_bits(_addr, _bits)	(hal_readl((_addr)) & (_bits))
#define reg_write_bits(_addr, _bits)	hal_writel((_bits), (_addr))
#define reg_clear_bits(_addr, _bits)	hal_writel(hal_readl((_addr)) & (~(_bits)), (_addr))
#define reg_set_bits(_addr, _bits)	hal_writel(hal_readl((_addr)) | (_bits), (_addr))

/* specific return value */
#define MSGBOX_PM_ERR			(-2)
#define MSGBOX_TX_RES_PUT_LATER		(1)

/* compatible with header file definitions */
#ifndef MSGBOX_MAX_M
#define MSGBOX_MAX_M			(4)
#endif
#ifndef MSGBOX_MAX_N
#define MSGBOX_MAX_N			(3)
#endif
#if defined(MSGBOX_ARM) && (MSGBOX_ARM < 0)
#undef MSGBOX_ARM
#elif defined(MSGBOX_ARM) && (MSGBOX_ARM >= MSGBOX_MAX_M)
#error "MSGBOX_ARM >= MSGBOX_MAX_M, MSGBOX_ARM or MSGBOX_MAX_M error ?"
#endif
#if defined(MSGBOX_CPUS) && (MSGBOX_CPUS < 0)
#undef MSGBOX_CPUS
#elif defined(MSGBOX_CPUS) && (MSGBOX_CPUS >= MSGBOX_MAX_M)
#error "MSGBOX_CPUS >= MSGBOX_MAX_M, MSGBOX_CPUS or MSGBOX_MAX_M error ?"
#endif
#if defined(MSGBOX_RISCV) && (MSGBOX_RISCV < 0)
#undef MSGBOX_RISCV
#elif defined(MSGBOX_RISCV) && (MSGBOX_RISCV >= MSGBOX_MAX_M)
#error "MSGBOX_RISCV >= MSGBOX_MAX_M, MSGBOX_RISCV or MSGBOX_MAX_M error ?"
#endif
#if defined(MSGBOX_DSP) && (MSGBOX_DSP < 0)
#undef MSGBOX_DSP
#elif defined(MSGBOX_DSP) && (MSGBOX_DSP >= MSGBOX_MAX_M)
#error "MSGBOX_DSP >= MSGBOX_MAX_M, MSGBOX_DSP or MSGBOX_MAX_M error ?"
#endif

#if defined(CONFIG_DRIVERS_MSGBOX_SUPPORT_TXDONE_IRQ) \
	&& !(defined(IRQ_MSGBOX_TO_ARM) && defined(MSGBOX_ARM)) \
	&& !(defined(IRQ_MSGBOX_TO_RV) && defined(MSGBOX_RISCV)) \
	&& !(defined(IRQ_MSGBOX_TO_CPUS) && defined(MSGBOX_CPUS)) \
	&& !(defined(IRQ_MSGBOX_TO_DSP) && defined(MSGBOX_DSP))
#error "defined TXDONE_IRQ but not defined any IRQ_MSGBOX_TO_XXX ?"
#endif

static void * const msgbox_base_table[MSGBOX_MAX_M] = {
#if defined(CONFIG_ARCH_ARM)
	[MSGBOX_CORE0] = (void *)MSGBOX_CORE0_BASE,
	[MSGBOX_CORE1] = (void *)MSGBOX_CORE1_BASE,
	[MSGBOX_CORE2] = (void *)MSGBOX_CORE2_BASE,
	[MSGBOX_CORE3] = (void *)MSGBOX_CORE3_BASE,
#else
#if defined(MSGBOX_ARM) && defined(MSGBOX_ARM_BASE)
	[MSGBOX_ARM] = (void *)MSGBOX_ARM_BASE,
#endif
#if defined(MSGBOX_CPUS) && defined(MSGBOX_CPUS_BASE)
	[MSGBOX_CPUS] = (void *)MSGBOX_CPUS_BASE,
#endif
#if defined(MSGBOX_RISCV) && defined(MSGBOX_RISCV_BASE)
	[MSGBOX_RISCV] = (void *)MSGBOX_RISCV_BASE,
#endif
#if defined(MSGBOX_DSP) && defined(MSGBOX_DSP_BASE)
	[MSGBOX_DSP] = (void *)MSGBOX_DSP_BASE,
#endif
#endif
};

static inline void *msgbox_base_get(int *m)
{
	mb_assert(*m >= 0 && *m < MSGBOX_MAX_M && msgbox_base_table[*m]);
	return msgbox_base_table[*m];
}

static inline void *MSGBOX_VER_REG(int m, int n)
{
	void *msgbox_base = msgbox_base_get(&m);

	return (msgbox_base + 0x10 + (n)*0x100);
}

static inline void *MSGBOX_RD_IRQ_EN_REG(int m, int n)
{
	void *msgbox_base = msgbox_base_get(&m);

	return (msgbox_base + 0x20 + (n)*0x100);
}

static inline void *MSGBOX_RD_IRQ_STA_REG(int m, int n)
{
	void *msgbox_base = msgbox_base_get(&m);

	return (msgbox_base + 0x24 + (n)*0x100);
}

static inline void *MSGBOX_WR_IRQ_EN_REG(int m, int n)
{
	void *msgbox_base = msgbox_base_get(&m);

	return (msgbox_base + 0x30 + (n)*0x100);
}

static inline void *MSGBOX_WR_IRQ_STA_REG(int m, int n)
{
	void *msgbox_base = msgbox_base_get(&m);

	return (msgbox_base + 0x34 + (n)*0x100);
}

static inline void *MSGBOX_DEBUG_REG(int m, int n)
{
	void *msgbox_base = msgbox_base_get(&m);

	return (msgbox_base + 0x40 + (n)*0x100);
}

static inline void *MSGBOX_FIFO_STA_REG(int m, int n, int p)
{
	void *msgbox_base = msgbox_base_get(&m);

	return (msgbox_base + 0x50 + (n)*0x100 + (p)*0x4);
}

static inline void *MSGBOX_MSG_STA_REG(int m, int n, int p)
{
	void *msgbox_base = msgbox_base_get(&m);

	return (msgbox_base + 0x60 + (n)*0x100 + (p)*0x4);
}

static inline void *MSGBOX_MSG_REG(int m, int n, int p)
{
	void *msgbox_base = msgbox_base_get(&m);

	return (msgbox_base + 0x70 + (n)*0x100 + (p)*0x4);
}

static inline void *MSGBOX_WR_INIT_THRESHOLD_REG(int m, int n, int p)
{
	void *msgbox_base = msgbox_base_get(&m);

	return (msgbox_base + 0x80 + (n)*0x100 + (p)*0x4);
}

static inline void *MSGBOX_VERSION_REG(int m, int n)
{
	void *msgbox_base = msgbox_base_get(&m);

	return (msgbox_base + 0x10 + (n)*0x100);
}

static inline int calculte_n(int local, int remote)
{
#if defined(CONFIG_ARCH_SUN8IW20)|| defined(CONFIG_ARCH_SUN20IW1) \
               || defined(CONFIG_ARCH_SUN20IW3) || defined(CONFIG_ARCH_SUN55IW6)
#if defined CONFIG_ARCH_ARM_CORTEX_A55
/*
 *                 | remote core (send)   |
 *                 | ARM:0 | DSP:1 | RV:2 |
 * local  |  ARM:0 |   /   |   0   |  1   |
 * core   |  DSP:1 |   0   |   /   |  1   |
 * (recv) |  RV :2 |   0   |   1   |  /   |
*/
static int to_coef_n[4][4] = {
	{-1, 0, 1, 2},
	{0, -1, 1, 2},
	{0, 1, -1, 2},
	{0, 1, 2, -1}
};
#else
/*
 *                   | remote core (send)   |
 *                   | core0:0 | core1:1 | core3:2 | core4:3 |
 * local  |  core0:0 |    /    |    0    |    1    |    2    |
 * core   |  core1:1 |    0    |    /    |    1    |    2    |
 * (recv) |  core3:2 |    0    |    1    |    /    |    2    |
 *        |  core3:3 |    0    |    1    |    2    |    /    |
*/
static int to_coef_n[4][4] = {
	{-1, 0, 1, -1},
	{0, -1, 1, -1},
	{0, 1, -1, -1},
	{-1, -1, -1, -1}
};
#endif
	return to_coef_n[local][remote];
#elif defined(CONFIG_ARCH_SUN20IW2)
/*
 *                 | remote core (send)   |
 *                 | ARM:0 | DSP:1 | RV:2 |
 * local  |  ARM:0 |   /   |   1   |  0   |
 * core   |  DSP:1 |   0   |   /   |  1   |
 * (recv) |  RV :2 |   0   |   1   |  /   |
*/
static int to_coef_n[4][4] = {
	{-1, 1, 0, -1},
	{0, -1, 1, -1},
	{0, 1, -1, -1},
	{-1, -1, -1, -1},
};
	return to_coef_n[local][remote];

#elif defined(CONFIG_ARCH_SUN55IW3)
/*
 *                 | remote core (send)            |
 *                 | ARM:0 | DSP:1 | CPUS:2 | RV:3 |
 * local  | ARM:0  |   /   |   1   |  0     |  2   |
 * core   | DSP:1  |   0   |   /   |  1     |  2   |
 * (recv) | CPUS:2 |   0   |   1   |  /     |  2   |
 *	  | RV:3   |   2   |   1   |  0     |  /   |
*/
static int to_coef_n[4][4] = {
	{-1, 1, 0, 2},
	{0, -1, 1, 2},
	{0, 1, -1, 2},
	{2, 1, 0, -1}
};
	return to_coef_n[local][remote];

#elif defined(CONFIG_ARCH_SUN60IW1)
/*
 *                 | remote core (send)            |
 *                 | ARM:0 | CPUS:1 | DSP:2 | RV:3 |
 * local  | ARM:0  |   /   |   0   |  1     |  2   |
 * core   | CPUS:1 |   0   |   /   |  1     |  2   |
 * (recv) | DSP:2  |   0   |   1   |  /     |  2   |
 *	  | RV:3   |   0   |   1   |  2     |  /   |
*/
static int to_coef_n[4][4] = {
	{-1, 0, 1, 2},
	{0, -1, 1, 2},
	{0, 1, -1, 2},
	{0, 1, 2, -1}
};
	return to_coef_n[local][remote];

#elif defined(CONFIG_ARCH_SUN300IW1)

/*
 *					| remote core (send) |
 *					| RISCV:0 | ARM:1	 |
 * local  | RISCV:0	|	/	  |	   0	 |
 * core   | ARM:1   |	0	  |	   /	 |
 * (recv)
*/
static int to_coef_n[4][4] = {
	{-1, 0, -1, -1},
	{0, -1, -1, -1},
	{-1, -1, -1, -1},
	{-1, -1, -1, -1}
};
	return to_coef_n[local][remote];

#endif
}

#define msgbox_disable_rx_irq(_reg)	reg_clear_bits((_reg)->read_irq_en, (_reg)->read_bits)
#define msgbox_enable_rx_irq(_reg)	reg_set_bits((_reg)->read_irq_en, (_reg)->read_bits)
#define msgbox_get_rx_irq_status(_reg)	reg_read_bits((_reg)->read_irq_en, (_reg)->read_bits)
#define msgbox_clear_rx_irq_flag(_reg)	reg_write_bits((_reg)->read_irq_pend, (_reg)->read_bits)
#define msgbox_get_rx_irq_flag(_reg)	reg_read_bits((_reg)->read_irq_pend, (_reg)->read_bits)
#define msgbox_data_in_read_fifo(_reg)	hal_readl((_reg)->read_msg_status)

#define msgbox_get_write_version(_reg)	hal_readl((_reg)->write_version)
#define msgbox_writable(_reg)		(msgbox_get_write_version(_reg) ? 1 : 0)
#define msgbox_disable_tx_irq(_reg)	reg_clear_bits((_reg)->write_irq_en, (_reg)->write_bits)
#define msgbox_enable_tx_irq(_reg)	reg_set_bits((_reg)->write_irq_en, (_reg)->write_bits)
#define msgbox_get_tx_irq_status(_reg)	reg_read_bits((_reg)->write_irq_en, (_reg)->write_bits)
#define msgbox_clear_tx_irq_flag(_reg)	reg_write_bits((_reg)->write_irq_pend, (_reg)->write_bits)
#define msgbox_get_tx_irq_flag(_reg)	reg_read_bits((_reg)->write_irq_pend, (_reg)->write_bits)
#define msgbox_data_in_write_fifo(_reg)	hal_readl((_reg)->write_msg_status)

static inline void msgbox_disable_rx_irq_with_lock(struct msg_edp_reg *reg)
{
	unsigned long flags = hal_spin_lock_irqsave(&msgbox_lock);

	msgbox_disable_rx_irq(reg);
	hal_spin_unlock_irqrestore(&msgbox_lock, flags);
}

static inline void msgbox_enable_rx_irq_with_lock(struct msg_edp_reg *reg)
{
	unsigned long flags = hal_spin_lock_irqsave(&msgbox_lock);

	msgbox_enable_rx_irq(reg);
	hal_spin_unlock_irqrestore(&msgbox_lock, flags);
}

static inline int msgbox_read_data(struct msg_edp_reg *reg, u32 *data)
{
	if (msgbox_data_in_read_fifo(reg) == 0)
		return -1;

	*data = hal_readl(reg->read_msg);
	return 0;
}

static inline u32 msgbox_threshold_to_bits(u32 threshold)
{
	switch (threshold) {
	case 1: return 0x3;
	case 2: return 0x2;
	case 4: return 0x1;
	case 8: return 0x0;
	default:
		mb_err("invalid threshold (%d). Use 1 instead\n", threshold);
		return 0x0;
	}
}

static inline void msgbox_set_write_irq_threshold(struct msg_edp_reg *reg, u32 threshold)
{
	u32 val = msgbox_threshold_to_bits(threshold);

	hal_writel(val, reg->write_irq_threshold);
}

static inline void msgbox_disable_tx_irq_with_lock(struct msg_edp_reg *reg)
{
	unsigned long flags = hal_spin_lock_irqsave(&msgbox_lock);

	msgbox_disable_tx_irq(reg);
	hal_spin_unlock_irqrestore(&msgbox_lock, flags);
}

static inline void msgbox_enable_tx_irq_with_lock(struct msg_edp_reg *reg)
{
	unsigned long flags = hal_spin_lock_irqsave(&msgbox_lock);

	msgbox_enable_tx_irq(reg);
	hal_spin_unlock_irqrestore(&msgbox_lock, flags);
}

static inline int msgbox_write_data(struct msg_edp_reg *reg, u32 data)
{
	if (msgbox_data_in_write_fifo(reg) >= MSGBOX_MAX_QUEUE)
		return -1;

	hal_writel(data, reg->write_msg);
	return 0;
}

#ifdef CONFIG_DRIVERS_MSGBOX_SUPPORT_TXDONE_IRQ
static inline int msgbox_tx_res_init(struct msg_endpoint *edp)
{
	edp->tx_res = hal_sem_create(1);
	return edp->tx_res ? 0 : 1;
}

static inline void msgbox_tx_res_deinit(struct msg_endpoint *edp)
{
	hal_sem_delete((hal_sem_t)edp->tx_res);
	edp->tx_res = NULL;
}

static inline int msgbox_tx_res_get(struct msg_endpoint *edp)
{
#ifdef MSGBOX_TX_WAIT_MS
	return hal_sem_timedwait((hal_sem_t)edp->tx_res, MSGBOX_TX_WAIT_MS);
#else
	return hal_sem_wait((hal_sem_t)edp->tx_res);
#endif
}

static inline int msgbox_tx_res_put(struct msg_endpoint *edp)
{
	int val = -1;

	if (msgbox_data_in_write_fifo(&edp->reg) >= MSGBOX_TX_FIFO_THRESHOLD) {
		// tx put later (in tx irq)
		msgbox_set_write_irq_threshold(&edp->reg, MSGBOX_TX_FIFO_THRESHOLD);
		msgbox_clear_tx_irq_flag(&edp->reg);
		msgbox_enable_tx_irq_with_lock(&edp->reg);
		return MSGBOX_TX_RES_PUT_LATER;
	} else {
		// tx put now (with out tx irq)
		msgbox_disable_tx_irq_with_lock(&edp->reg);
		msgbox_clear_tx_irq_flag(&edp->reg);
		hal_sem_getvalue((hal_sem_t)(edp->tx_res), &val);
		mb_assert(val == 0);
		if (val > 0)
			return 0;
		return hal_sem_post((hal_sem_t)(edp->tx_res));
	}
}

#ifndef ARRAY_SIZE
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#endif

static const int msgbox_tx_irq_table[MSGBOX_MAX_M] = {
#if defined(MSGBOX_ARM) && defined(IRQ_MSGBOX_TO_ARM)
	[MSGBOX_ARM] = IRQ_MSGBOX_TO_ARM,
#endif
#if defined(MSGBOX_RISCV) && defined(IRQ_MSGBOX_TO_RV)
	[MSGBOX_RISCV] = IRQ_MSGBOX_TO_RV,
#endif
#if defined(MSGBOX_CPUS) && defined(IRQ_MSGBOX_TO_CPUS)
	[MSGBOX_CPUS] = IRQ_MSGBOX_TO_CPUS,
#endif
#if defined(MSGBOX_DSP) && defined(IRQ_MSGBOX_TO_DSP)
	[MSGBOX_DSP] = IRQ_MSGBOX_TO_DSP,
#endif
};

static unsigned long msgbox_tx_irq_unhandled_cnt[MSGBOX_MAX_M];

static inline void msgbox_tx_irq_enable_all(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(msgbox_tx_irq_table); i++) {
		if (msgbox_tx_irq_table[i] == 0)
			continue;
		msgbox_tx_irq_unhandled_cnt[i] = 0;
		hal_enable_irq(msgbox_tx_irq_table[i]);
	}
}

static inline void msgbox_tx_irq_disable_all(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(msgbox_tx_irq_table); i++) {
		if (msgbox_tx_irq_table[i] == 0)
			continue;
		hal_disable_irq(msgbox_tx_irq_table[i]);
	}
}

static hal_irqreturn_t irq_msgbox_tx_handler(void *p);
static inline void msgbox_tx_irq_request_all(void)
{
	unsigned int i;
	const int *t = msgbox_tx_irq_table;
	char name[12];

	memcpy(name, "msgbox_0", 9);
	for (i = 0; i < ARRAY_SIZE(msgbox_tx_irq_table); i++) {
		if (t[i] == 0)
			continue;
		name[7] = '0' + i;
		hal_request_irq(t[i], irq_msgbox_tx_handler, name, (void *)i);
	}
}

static inline void msgbox_tx_irq_free_all(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(msgbox_tx_irq_table); i++) {
		if (msgbox_tx_irq_table[i] == 0)
			continue;
		hal_free_irq(msgbox_tx_irq_table[i]);
	}
}

static inline void msgbox_tx_irq_disable(int m)
{
	mb_assert(m >= 0 && m < ARRAY_SIZE(msgbox_tx_irq_table));
	mb_assert(msgbox_tx_irq_table[m] != 0);
	hal_disable_irq(msgbox_tx_irq_table[m]);
}

static uint32_t msgbox_unregister_ch_tx_irq_disable(int m)
{
	struct msg_endpoint *edp;
	struct list_head *entry;
	unsigned long flags;
	int n;
	void *write_irq_en;
	void *write_irq_pend;
	uint32_t ch_mask[MSGBOX_MAX_N]; // record the registered channel
	uint32_t mask;
	uint32_t ret = 0;

	memset(ch_mask, 0, sizeof(ch_mask));

	flags = hal_spin_lock_irqsave(&msgbox_lock);
	list_for_each(entry, &msgbox_list_head) {
		edp = list_entry(entry, struct msg_endpoint, list);
		if (m != edp->remote_amp)
			continue;

		n = calculte_n(edp->remote_amp, edp->local_amp);
		mb_assert(n < MSGBOX_MAX_N);
		ch_mask[n] |= edp->reg.write_bits;
	}

	for (n = 0; n < MSGBOX_MAX_N; n++) {
		write_irq_en = (void *)MSGBOX_WR_IRQ_EN_REG(m, n);
		write_irq_pend = (void *)MSGBOX_WR_IRQ_STA_REG(m, n);

		mask = hal_readl(write_irq_en) & hal_readl(write_irq_pend);
		mask &= ~ch_mask[n];
		if (!mask)
			continue;

		reg_clear_bits(write_irq_en, mask);

		// return it for debug, it may not be enough on some platforms
		ret |= (mask & 0xf) << (n * 8);
	}
	hal_spin_unlock_irqrestore(&msgbox_lock, flags);

	return ret;
}

static hal_irqreturn_t irq_msgbox_tx_handler(void *p)
{
	struct msg_endpoint *edp;
	struct list_head *entry;
	int32_t remote_amp = (int32_t)p;
	unsigned int handled = 0;
	unsigned long flags;

	flags = hal_spin_lock_irqsave(&msgbox_lock);
	list_for_each(entry, &msgbox_list_head) {
		edp = list_entry(entry, struct msg_endpoint, list);
		if (remote_amp != edp->remote_amp)
			continue;

		if (!msgbox_get_tx_irq_status(&edp->reg))
			continue;

		if (!msgbox_get_tx_irq_flag(&edp->reg))
			continue;

		msgbox_disable_tx_irq(&edp->reg);
		msgbox_clear_rx_irq_flag(&edp->reg);

		hal_spin_unlock_irqrestore(&msgbox_lock, flags);
		mb_assert(msgbox_tx_res_put(edp) == 0);
		flags = hal_spin_lock_irqsave(&msgbox_lock);
		handled++;
	}
	hal_spin_unlock_irqrestore(&msgbox_lock, flags);

	if (handled == 0) {
		msgbox_tx_irq_unhandled_cnt[remote_amp]++;
		handled = msgbox_unregister_ch_tx_irq_disable(remote_amp);
		if (handled)
			mb_err("msgbox %d ch(%x) tx irq occurred, but nobody cares! disabled",
				remote_amp, handled);
	}

	if (handled == 0 || msgbox_tx_irq_unhandled_cnt[remote_amp] >= MSGBOX_IRQ_UNHANDLED_LIMIT) {
		msgbox_tx_irq_disable(remote_amp);
		mb_err("msgbox %d tx irq occurred, but nobody cares! disabled", remote_amp);
	}

	return HAL_IRQ_OK;
}
#endif

static uint32_t msgbox_unregister_ch_rx_irq_disable(void)
{
	struct msg_endpoint *edp;
	struct list_head *entry;
	unsigned long flags;
	int n, m = THIS_MSGBOX_USE;
	void *read_irq_en;
	void *read_irq_pend;
	uint32_t ch_mask[MSGBOX_MAX_N]; // record the registered channel
	uint32_t mask;
	uint32_t ret = 0;

	memset(ch_mask, 0, sizeof(ch_mask));

	flags = hal_spin_lock_irqsave(&msgbox_lock);
	list_for_each(entry, &msgbox_list_head) {
		edp = list_entry(entry, struct msg_endpoint, list);
		if (m != edp->local_amp)
			continue;

		n = calculte_n(edp->local_amp, edp->remote_amp);
		mb_assert(n < MSGBOX_MAX_N);
		ch_mask[n] |= edp->reg.read_bits;
	}

	for (n = 0; n < MSGBOX_MAX_N; n++) {
		read_irq_en = (void *)MSGBOX_RD_IRQ_EN_REG(m, n);
		read_irq_pend = (void *)MSGBOX_RD_IRQ_STA_REG(m, n);

		mask = hal_readl(read_irq_en) & hal_readl(read_irq_pend);
		mask &= ~ch_mask[n];
		if (!mask)
			continue;

		reg_clear_bits(read_irq_en, mask);

		// return it for debug, it may not be enough on some platforms
		ret |= (mask & 0xf) << (n * 8);
	}
	hal_spin_unlock_irqrestore(&msgbox_lock, flags);

	return ret;
}

static unsigned long msgbox_rx_irq_unhandled_cnt;
static hal_irqreturn_t irq_msgbox_rx_handler(void *p)
{
	struct msg_endpoint *edp;
	struct list_head *entry;
	unsigned int handled = 0;
	unsigned long flags;
	u32 data;

	flags = hal_spin_lock_irqsave(&msgbox_lock);
	list_for_each(entry, &msgbox_list_head) {
		edp = list_entry(entry, struct msg_endpoint, list);

		if (!msgbox_get_rx_irq_status(&edp->reg))
			continue;

		if (!msgbox_get_rx_irq_flag(&edp->reg))
			continue;

		while (msgbox_read_data(&edp->reg, &data) == 0) {
			hal_spin_unlock_irqrestore(&msgbox_lock, flags);
			if (edp->rec)
				edp->rec(data, edp->private);
			flags = hal_spin_lock_irqsave(&msgbox_lock);
		}
		msgbox_clear_rx_irq_flag(&edp->reg);
		handled++;
	}
	hal_spin_unlock_irqrestore(&msgbox_lock, flags);

	if (handled == 0) {
		msgbox_rx_irq_unhandled_cnt++;
		handled = msgbox_unregister_ch_rx_irq_disable();
		if (handled)
			mb_err("msgbox ch(%x) rx irq occurred, but nobody cares! disabled",
				handled);
	}

	if (handled == 0 || msgbox_rx_irq_unhandled_cnt >= MSGBOX_IRQ_UNHANDLED_LIMIT) {
		hal_disable_irq(IRQ_MSGBOX);
		mb_err("msgbox rx irq occurred, but nobody cares! disabled");
	}

	return HAL_IRQ_OK;
}

#ifndef RST_MSGBOX_TYPE
#define RST_MSGBOX_TYPE		HAL_SUNXI_RESET
#endif
#ifndef CLK_MSGBOX_TYPE
#define CLK_MSGBOX_TYPE		HAL_SUNXI_CCU
#endif
static int msgbox_clk_init(void)
{
#if defined (CONFIG_FPGA_PLATFORM)
	hal_writel(0, MBOX_BGR_REG);
	hal_writel(R_MBOX_RST | R_MBOX_GATINGA, MBOX_BGR_REG);
#elif defined (CONFIG_ARCH_ARM_CORTEX_A55)
	hal_writel(0, 0x02002764);
	hal_writel(R_MBOX_RST | R_MBOX_GATINGA, 0x02002764);
#else
	struct reset_control *rst;
	hal_clk_t clk;

	rst = hal_reset_control_get(RST_MSGBOX_TYPE, RST_MSGBOX);
	if (!rst)
		return -1;

	hal_reset_control_assert(rst);
	hal_reset_control_deassert(rst);
	hal_reset_control_put(rst);

	clk = hal_clock_get(CLK_MSGBOX_TYPE, CLK_MSGBOX);
	if (!clk)
		return -1;

	hal_clock_enable(clk);
	hal_clock_put(clk);
#endif
	return 0;
}

#if defined(CONFIG_STANDBY) || defined(CONFIG_COMPONENTS_PM)
static int msgbox_clk_deinit(void)
{
#if defined (CONFIG_FPGA_PLATFORM)
	// TODO
#else
	struct reset_control *rst;
	hal_clk_t clk;

	rst = hal_reset_control_get(RST_MSGBOX_TYPE, RST_MSGBOX);
	if (!rst)
		return -1;

	hal_reset_control_assert(rst);
	hal_reset_control_put(rst);

	clk = hal_clock_get(CLK_MSGBOX_TYPE, CLK_MSGBOX);
	if (!clk)
		return -1;

	hal_clock_disable(clk);
	hal_clock_put(clk);
#endif
	return 0;
}
#endif

static int msgbox_wait_writable(struct msg_endpoint *edp)
{
	unsigned long wait_ms = 0;
	while (!msgbox_writable(&edp->reg)) {
		mb_warn("msgbox wait writable...");
#ifdef MSGBOX_TX_WAIT_MS
		if (wait_ms >= MSGBOX_TX_WAIT_MS) {
			mb_err("msgbox wait writable failed!");
			return -1;
		}
#endif
		hal_msleep(5);
		wait_ms += 5;
	}
	if (wait_ms) {
		// init specific config, if not default
		mb_warn("msgbox writable now");
	}
	return 0;
}

#if defined(CONFIG_STANDBY) || defined(CONFIG_COMPONENTS_PM)
static int msgbox_suspend(void *data)
{
	struct msg_endpoint *edp;
	struct list_head *entry;
	unsigned long flags;

	mb_dbg("msgbox suspend\r\n");

	hal_disable_irq(IRQ_MSGBOX);
#ifdef CONFIG_DRIVERS_MSGBOX_SUPPORT_TXDONE_IRQ
	msgbox_tx_irq_disable_all();
#endif

	// stop tx & rx
	// TODO: wait fifo empty
	flags = hal_spin_lock_irqsave(&msgbox_lock);
	list_for_each(entry, &msgbox_list_head) {
		edp = list_entry(entry, struct msg_endpoint, list);
		if (edp->read_ch >= 0)
			msgbox_disable_rx_irq(&edp->reg);

#ifdef CONFIG_DRIVERS_MSGBOX_SUPPORT_TXDONE_IRQ
		if (edp->write_ch >= 0) {
			hal_spin_unlock_irqrestore(&msgbox_lock, flags);
			mb_assert(msgbox_tx_res_get(edp) == 0);
			flags = hal_spin_lock_irqsave(&msgbox_lock);
		}
#endif
	}
	hal_spin_unlock_irqrestore(&msgbox_lock, flags);

	if (msgbox_clk_deinit())
		return -1;

	return 0;
}

static int msgbox_resume(void *data)
{
	struct msg_endpoint *edp;
	struct list_head *entry;
	unsigned long flags;

	mb_dbg("msgbox resume\r\n");

	if (msgbox_clk_init())
		return -1;

	// resume tx & rx
	flags = hal_spin_lock_irqsave(&msgbox_lock);
	/* reinit all msgbox channel in resume */
	list_for_each(entry, &msgbox_list_head) {
		edp = list_entry(entry, struct msg_endpoint, list);
		if (edp->read_ch >= 0)
			msgbox_enable_rx_irq(&edp->reg);
#ifdef CONFIG_DRIVERS_MSGBOX_SUPPORT_TXDONE_IRQ
		if (edp->write_ch >= 0) {
			hal_spin_unlock_irqrestore(&msgbox_lock, flags);
			mb_assert(msgbox_tx_res_put(edp) == 0);
			flags = hal_spin_lock_irqsave(&msgbox_lock);
		}
#endif
	}
	hal_spin_unlock_irqrestore(&msgbox_lock, flags);

	hal_enable_irq(IRQ_MSGBOX);
#ifdef CONFIG_DRIVERS_MSGBOX_SUPPORT_TXDONE_IRQ
	msgbox_tx_irq_enable_all();
#endif

	return 0;
}
#endif

#ifdef CONFIG_COMPONENTS_PM
static int hal_msgbox_suspend(struct pm_device *dev, suspend_mode_t mode)
{
	if (mode == PM_MODE_SLEEP)
		return 0;

	if (msgbox_suspend(NULL))
		return MSGBOX_PM_ERR;

	return 0;
}

static int hal_msgbox_resume(struct pm_device *dev, suspend_mode_t mode)
{
	if (mode == PM_MODE_SLEEP)
		return 0;

	if (msgbox_resume(NULL))
		return MSGBOX_PM_ERR;

	return 0;
}

static struct pm_devops msgbox_devops = {
	.suspend = hal_msgbox_suspend,
	.resume = hal_msgbox_resume,
};

static struct pm_device msgbox_dev = {
	.name = "msgbox",
	.ops = &msgbox_devops,
};
#endif

uint32_t hal_msgbox_init(void)
{
	INIT_LIST_HEAD(&msgbox_list_head);
	hal_spin_lock_init(&msgbox_lock);

	if (msgbox_clk_init())
		mb_err("%s msgbox_clk_init failed\n", __func__);

	msgbox_rx_irq_unhandled_cnt = 0;
	hal_request_irq(IRQ_MSGBOX, irq_msgbox_rx_handler, "msgbox", NULL);
	// TODO: disable ch rx irq
	hal_enable_irq(IRQ_MSGBOX);

#ifdef CONFIG_DRIVERS_MSGBOX_SUPPORT_TXDONE_IRQ
	msgbox_tx_irq_request_all();
	// TODO: disable ch tx irq
	msgbox_tx_irq_enable_all();
#endif

#ifdef CONFIG_COMPONENTS_PM
	pm_devops_register(&msgbox_dev);
#endif

#ifdef CONFIG_STANDBY
	register_pm_dev_notify(msgbox_suspend, msgbox_resume, NULL);
#endif
	return 0;
}

uint32_t hal_msgbox_alloc_channel(struct msg_endpoint *edp, int32_t remote,
			      int32_t read, int32_t write)
{
	int m, n;
	unsigned long flags;

	mb_assert(edp);

	edp->local_amp = THIS_MSGBOX_USE;
	edp->remote_amp = remote;
	edp->read_ch = read;
	edp->write_ch = write;

	// cache them, no need to calculate every time when used
	m = edp->local_amp;
	n = calculte_n(edp->local_amp, edp->remote_amp);
	edp->reg.read_msg_status = (void *)MSGBOX_MSG_STA_REG(m, n, edp->read_ch);
	edp->reg.read_msg = (void *)MSGBOX_MSG_REG(m, n, edp->read_ch);
	edp->reg.read_irq_en = (void *)MSGBOX_RD_IRQ_EN_REG(m, n);
	edp->reg.read_irq_pend = (void *)MSGBOX_RD_IRQ_STA_REG(m, n);
	edp->reg.read_bits = 1 << (edp->read_ch * 2);

	m = edp->remote_amp;
	n = calculte_n(edp->remote_amp, edp->local_amp);
	edp->reg.write_version = (void *)MSGBOX_VERSION_REG(m, n);
	edp->reg.write_msg_status = (void *)MSGBOX_MSG_STA_REG(m, n, edp->write_ch);
	edp->reg.write_msg = (void *)MSGBOX_MSG_REG(m, n, edp->write_ch);
	edp->reg.write_irq_threshold = (void *)MSGBOX_WR_INIT_THRESHOLD_REG(m, n, edp->write_ch);
	edp->reg.write_irq_en = (void *)MSGBOX_WR_IRQ_EN_REG(m, n);
	edp->reg.write_irq_pend = (void *)MSGBOX_WR_IRQ_STA_REG(m, n);
	edp->reg.write_bits = 1 << (edp->write_ch * 2 + 1);

#ifdef CONFIG_DRIVERS_MSGBOX_SUPPORT_TXDONE_IRQ
	if (write >= 0) {
		if (msgbox_tx_res_init(edp)) {
			printf("%s msgbox tx_res init failed!\n", __func__);
			return -1;
		}
		// enable irq when send
		msgbox_disable_tx_irq_with_lock(&edp->reg);
	}
#endif

	flags = hal_spin_lock_irqsave(&msgbox_lock);
	/* add to global list */
	list_add(&edp->list, &msgbox_list_head);
	hal_spin_unlock_irqrestore(&msgbox_lock, flags);

	if (read >= 0)
		msgbox_enable_rx_irq_with_lock(&edp->reg);

	return 0;
}

void hal_msgbox_free_channel(struct msg_endpoint *edp)
{
	unsigned long flags;

	mb_assert(edp);

	// remove from msgbox_list_head
	flags = hal_spin_lock_irqsave(&msgbox_lock);
	list_del(&edp->list);
	hal_spin_unlock_irqrestore(&msgbox_lock, flags);

	if (edp->read_ch >= 0)
		msgbox_disable_rx_irq_with_lock(&edp->reg);

#ifdef CONFIG_DRIVERS_MSGBOX_SUPPORT_TXDONE_IRQ
	if (edp->write_ch >= 0) {
		msgbox_disable_tx_irq_with_lock(&edp->reg);
		msgbox_tx_res_deinit(edp);
	}
#endif
	return ;
}

#define MAX_MSGBOX_TRY_SEND_CNT 10000000
static int msgbox_channel_send_data(struct msg_endpoint *edp, u32 *data, u32 cnt)
{
	u32 i = 0;
	int ret;

#ifdef CONFIG_DRIVERS_MSGBOX_SUPPORT_TXDONE_IRQ
retry:
	ret = msgbox_tx_res_get(edp);
	if (ret) {
		mb_err("msgbox tx res get failed!");
		return ret;
	}
	// here means that irq disabled and msg < MSGBOX_MAX_TX_FIFO_THRESHOLD
#else
	uint32_t loop_cnt = 0;
#endif

	while (cnt > i) {
#if !defined(CONFIG_DRIVERS_MSGBOX_SUPPORT_TXDONE_IRQ)
		loop_cnt++;
		if (loop_cnt == MAX_MSGBOX_TRY_SEND_CNT) {
			mb_err("msgbox tx fifo is full for a long time!!!");
			break;
		}
#endif
		ret = msgbox_write_data(&edp->reg, data[i]);
		if (ret)
			break;
		i++;
	}

#ifdef CONFIG_DRIVERS_MSGBOX_SUPPORT_TXDONE_IRQ
	mb_assert(i != 0);

	ret = msgbox_tx_res_put(edp);
	mb_assert(ret == 0 || ret == MSGBOX_TX_RES_PUT_LATER);
	if (cnt > i)
		goto retry;
#endif
	return i;
}

u32 hal_msgbox_channel_send(struct msg_endpoint *edp, uint8_t *bf,
			    uint32_t len)
{
	u32 tmp_buf[MSGBOX_MAX_QUEUE];
	u32 *tx_buf;
	uint32_t cur_cnt = 0, total_cnt, limit;
	int ret = 0;

	mb_assert(edp);

	if (msgbox_wait_writable(edp))
		return -1;

	// copy to buf if not aligned to u32
	if ((long)bf % 4) {
		mb_warn_once("%s: align buf to improve efficiency", __func__);
		tx_buf = tmp_buf;
		total_cnt = len / 4;
		while (total_cnt - cur_cnt) {
			limit = total_cnt - cur_cnt;
			if (limit > MSGBOX_MAX_QUEUE)
				limit = MSGBOX_MAX_QUEUE;
			memcpy(&tx_buf[cur_cnt], &bf[cur_cnt * 4], limit);
			ret = msgbox_channel_send_data(edp, &tx_buf[cur_cnt], limit);
			if (ret < 0)
				goto err_out;
			cur_cnt += ret;
		}
	} else {
		tx_buf = (u32 *)bf;
		total_cnt = len / 4;
		while (total_cnt - cur_cnt) {
			ret = msgbox_channel_send_data(edp, &tx_buf[cur_cnt], total_cnt - cur_cnt);
			if (ret < 0)
				goto err_out;
			cur_cnt = ret;
		}
	}
	ret = 0;
	// fill 0 if not aligned to u32
	if (len % 4) {
		mb_warn_once("%s: align size to improve efficiency", __func__);
		tx_buf = tmp_buf;
		*tx_buf = 0;
		memcpy(tx_buf, &bf[len / 4], len % 4);
		ret = msgbox_channel_send_data(edp, tx_buf, 1);
		if (ret < 0)
			goto err_out;
	}
	ret = 0;
err_out:
	return ret;
}

uint32_t hal_msgbox_channel_recv_disable(struct msg_endpoint *edp)
{
	mb_assert(edp);

	if (edp->read_ch >= 0) {
		msgbox_disable_rx_irq_with_lock(&edp->reg);
	}
	return 0;
}

uint32_t hal_msgbox_channel_recv_enable(struct msg_endpoint *edp)
{
	mb_assert(edp);

	if (edp->read_ch >= 0) {
		msgbox_enable_rx_irq_with_lock(&edp->reg);
	}
	return 0;
}
