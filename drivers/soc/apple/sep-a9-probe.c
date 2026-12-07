// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple A9 Secure Enclave mailbox probe
 *
 * A debug module for bringing up the SEP on the S8000/S8003. By default it
 * only reads the status registers of the SEP's AKF mailbox and reports
 * them; it writes nothing and leaves both FIFOs untouched.
 *
 * With op=1 (ping) or op=2 (status) it posts one message to the SEP boot
 * ROM's endpoint (0xff), the first thing iOS sends on every cold boot, and
 * polls for the reply. No other message can be sent from here. The module
 * never masks or unmasks mailbox interrupts, never touches the SEP CPU
 * control register and never requests an interrupt.
 *
 * Register offsets are those of iOS's AppleA7IOPV2 ("iop,s8000"), relative
 * to the SEP's reg base.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/module.h>

#define SEP_A9_BASE		0x20da00000ULL
#define SEP_A9_SIZE		0x10000

#define SEP_CPU_CTRL		0x0044
#define SEP_CPU_CTRL_RUN	BIT(4)
#define SEP_IDLE		0x0b88
#define SEP_MBOX_MASK_SET	0x4000
#define SEP_MBOX_MASK_CLR	0x4004
#define SEP_MBOX_INBOX_CTRL	0x4008
#define SEP_MBOX_INBOX_DATA	0x4010
#define SEP_MBOX_OUTBOX_CTRL	0x4020
#define SEP_MBOX_OUTBOX_DATA	0x4038
#define SEP_MBOX_IDLE_STATUS	0x4040

#define SEP_MBOX_CTRL_ENABLE	BIT(0)
#define SEP_MBOX_CTRL_FULL	BIT(16)
#define SEP_MBOX_CTRL_EMPTY	BIT(17)
#define SEP_MBOX_CTRL_UDFL	BIT(18)
#define SEP_MBOX_CTRL_OVFL	BIT(19)

/* Mailbox word: endpoint, tag, opcode, param, 32 bits of data */
#define SEP_MSG_EP		GENMASK_ULL(7, 0)
#define SEP_MSG_TAG		GENMASK_ULL(15, 8)
#define SEP_MSG_OP		GENMASK_ULL(23, 16)
#define SEP_MSG_PARAM		GENMASK_ULL(31, 24)
#define SEP_MSG_DATA		GENMASK_ULL(63, 32)

#define SEP_EP_BOOTSTRAP	0xff

/* Boot ROM requests this module may send, and their replies */
#define SEP_ROM_PING		1
#define SEP_ROM_STATUS		2
#define SEP_ROM_PING_REPLY	0x65
#define SEP_ROM_STATUS_REPLY	0x66
#define SEP_ROM_STATUS_REPLY2	0xd2
#define SEP_ROM_LOG		0xca
#define SEP_ROM_PANIC		0xff

#define SEP_REPLY_TIMEOUT_MS	1000
#define SEP_MAX_REPLIES		8

static unsigned long long base = SEP_A9_BASE;
module_param(base, ullong, 0444);
MODULE_PARM_DESC(base, "Physical base of the SEP register block");

static int op = -1;
module_param(op, int, 0444);
MODULE_PARM_DESC(op, "Boot ROM request to send: -1 none (default), 1 ping, 2 status");

static const char *sep_rom_reply_name(u8 rop)
{
	switch (rop) {
	case SEP_ROM_PING_REPLY:
		return "ping reply";
	case SEP_ROM_STATUS_REPLY:
	case SEP_ROM_STATUS_REPLY2:
		return "status";
	case 0x69:
		return "accepted TZ0";
	case 0x6a:
		return "accepted IMG4";
	case 0x6b:
		return "accepted SEPART";
	case 0x6c:
		return "resumed from RAM";
	case 0xc7:
	case 0x00:
		return "boot failure";
	case 0xc9:
		return "debug print";
	case SEP_ROM_LOG:
		return "log text";
	case SEP_ROM_PANIC:
		return "ROM PANIC";
	default:
		return "unknown";
	}
}

static void sep_dump(void __iomem *regs, const char *when)
{
	u32 cpu = readl(regs + SEP_CPU_CTRL);
	u32 idle = readl(regs + SEP_IDLE);
	u32 set = readl(regs + SEP_MBOX_MASK_SET);
	u32 clr = readl(regs + SEP_MBOX_MASK_CLR);
	u32 in = readl(regs + SEP_MBOX_INBOX_CTRL);
	u32 out = readl(regs + SEP_MBOX_OUTBOX_CTRL);
	u32 ist = readl(regs + SEP_MBOX_IDLE_STATUS);

	pr_info("sep-a9: %s: CPU_CTRL %08x (run %d) IDLE(0xb88) %08x IDLE_STATUS %08x\n",
		when, cpu, !!(cpu & SEP_CPU_CTRL_RUN), idle, ist);
	pr_info("sep-a9: %s: MASK_SET %08x MASK_CLR %08x\n", when, set, clr);
	pr_info("sep-a9: %s: INBOX_CTRL %08x (en %d full %d empty %d udfl %d ovfl %d)\n",
		when, in, !!(in & SEP_MBOX_CTRL_ENABLE), !!(in & SEP_MBOX_CTRL_FULL),
		!!(in & SEP_MBOX_CTRL_EMPTY), !!(in & SEP_MBOX_CTRL_UDFL),
		!!(in & SEP_MBOX_CTRL_OVFL));
	pr_info("sep-a9: %s: OUTBOX_CTRL %08x (en %d full %d empty %d udfl %d ovfl %d)\n",
		when, out, !!(out & SEP_MBOX_CTRL_ENABLE), !!(out & SEP_MBOX_CTRL_FULL),
		!!(out & SEP_MBOX_CTRL_EMPTY), !!(out & SEP_MBOX_CTRL_UDFL),
		!!(out & SEP_MBOX_CTRL_OVFL));
}

/* Refuse to send unless the mailbox is idle, enabled and the SEP CPU runs. */
static int sep_check_idle(void __iomem *regs)
{
	u32 cpu = readl(regs + SEP_CPU_CTRL);
	u32 in = readl(regs + SEP_MBOX_INBOX_CTRL);
	u32 out = readl(regs + SEP_MBOX_OUTBOX_CTRL);
	u32 bad = SEP_MBOX_CTRL_UDFL | SEP_MBOX_CTRL_OVFL;

	if (!(cpu & SEP_CPU_CTRL_RUN)) {
		pr_warn("sep-a9: SEP CPU not running, not sending\n");
		return -ENODEV;
	}
	if (!(in & SEP_MBOX_CTRL_EMPTY) || (in & bad)) {
		pr_warn("sep-a9: inbox not empty or in error, not sending\n");
		return -EBUSY;
	}
	if (!(out & SEP_MBOX_CTRL_EMPTY) || (out & bad)) {
		pr_warn("sep-a9: outbox holds a message or is in error, not sending\n");
		return -EBUSY;
	}
	if (!(out & SEP_MBOX_CTRL_ENABLE)) {
		pr_warn("sep-a9: outbox not enabled, not sending\n");
		return -ENODEV;
	}
	return 0;
}

static int sep_rom_request(void __iomem *regs, u8 rop)
{
	u64 msg = FIELD_PREP(SEP_MSG_EP, SEP_EP_BOOTSTRAP) |
		  FIELD_PREP(SEP_MSG_TAG, 1) | FIELD_PREP(SEP_MSG_OP, rop);
	unsigned long end;
	int n = 0, ret;
	bool done = false;

	ret = sep_check_idle(regs);
	if (ret)
		return ret;

	pr_info("sep-a9: AP->SEP %016llx (ep 0xff op %u)\n", msg, rop);
	writeq(msg, regs + SEP_MBOX_INBOX_DATA);

	end = jiffies + msecs_to_jiffies(SEP_REPLY_TIMEOUT_MS);
	while (n < SEP_MAX_REPLIES && time_before(jiffies, end)) {
		u32 out = readl(regs + SEP_MBOX_OUTBOX_CTRL);
		u64 rep;
		u8 rep_op;

		if (out & SEP_MBOX_CTRL_EMPTY) {
			if (done)
				break;
			usleep_range(1000, 2000);
			continue;
		}

		rep = readq(regs + SEP_MBOX_OUTBOX_DATA);
		rep_op = FIELD_GET(SEP_MSG_OP, rep);
		n++;
		pr_info("sep-a9: SEP->AP %016llx ep %#llx tag %llu op %#x (%s) param %#llx data %#llx\n",
			rep, FIELD_GET(SEP_MSG_EP, rep), FIELD_GET(SEP_MSG_TAG, rep),
			rep_op, sep_rom_reply_name(rep_op),
			FIELD_GET(SEP_MSG_PARAM, rep), FIELD_GET(SEP_MSG_DATA, rep));

		if (rep_op == SEP_ROM_PANIC) {
			pr_err("sep-a9: the SEP boot ROM panicked; it stays halted until the next reset\n");
			return -EIO;
		}
		if ((rop == SEP_ROM_PING && rep_op == SEP_ROM_PING_REPLY) ||
		    (rop == SEP_ROM_STATUS && (rep_op == SEP_ROM_STATUS_REPLY ||
					       rep_op == SEP_ROM_STATUS_REPLY2))) {
			done = true;
			/* Also take anything already queued behind it (log text) */
			end = jiffies + msecs_to_jiffies(50);
		}
	}

	if (!done) {
		pr_warn("sep-a9: no %s reply within %u ms (%d other messages)\n",
			rop == SEP_ROM_PING ? "ping" : "status", SEP_REPLY_TIMEOUT_MS, n);
		return -ETIMEDOUT;
	}
	return 0;
}

static int __init sep_a9_probe_init(void)
{
	void __iomem *regs;
	int ret = 0;

	if (op != -1 && op != SEP_ROM_PING && op != SEP_ROM_STATUS) {
		pr_err("sep-a9: op %d not allowed (only 1 ping or 2 status)\n", op);
		return -EINVAL;
	}

	regs = ioremap_np(base, SEP_A9_SIZE);
	if (!regs)
		return -ENOMEM;

	sep_dump(regs, "before");
	if (op != -1) {
		ret = sep_rom_request(regs, op);
		sep_dump(regs, "after");
	}

	iounmap(regs);
	return ret;
}
module_init(sep_a9_probe_init);

/* Nothing is kept mapped or registered; unloading has nothing to undo. */
static void __exit sep_a9_probe_exit(void)
{
}
module_exit(sep_a9_probe_exit);

MODULE_LICENSE("Dual MIT/GPL");
MODULE_AUTHOR("Jeroen Trappers <jeroen.trappers@gmail.com>");
MODULE_DESCRIPTION("Apple A9 Secure Enclave mailbox probe");
