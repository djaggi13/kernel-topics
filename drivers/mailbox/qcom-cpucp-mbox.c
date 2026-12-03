// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2024, Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/bitops.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/mailbox_controller.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#define APSS_CPUCP_MBOX_CMD_OFF			0x4

/* Tx Registers */
#define APSS_CPUCP_TX_MBOX_CMD(i)		(0x100 + ((i) * 8))

/* Rx Registers */
#define APSS_CPUCP_RX_MBOX_CMD(i)		(0x100 + ((i) * 8))
#define APSS_CPUCP_RX_MBOX_MAP			0x4000
#define APSS_CPUCP_RX_MBOX_STAT			0x4400
#define APSS_CPUCP_RX_MBOX_CLEAR		0x4800
#define APSS_CPUCP_RX_MBOX_EN			0x4c00
#define APSS_CPUCP_RX_MBOX_CMD_MASK		GENMASK_ULL(63, 0)

/*
 * A single APSS instance owns the shared Rx register space and can drive up to
 * this many independent PDP Tx windows.  Each window has its own Tx register
 * base; the Rx status word is shared, so an Rx status bit maps to exactly one
 * receiving channel across all windows.
 */
#define APSS_CPUCP_MAX_TX_WINDOWS		8

/**
 * struct qcom_cpucp_mbox_data - Per-hardware mailbox configuration data
 * @num_chans: Number of channel indices supported by each Tx window
 */
struct qcom_cpucp_mbox_data {
	int num_chans;
};

/**
 * struct qcom_cpucp_mbox_chan - Per-channel private data
 * @tx_base:	Fixed Tx register base of the window this channel drives
 * @index:	Channel index within the window; also the Rx status bit
 */
struct qcom_cpucp_mbox_chan {
	void __iomem *tx_base;
	unsigned int index;
};

/**
 * struct qcom_cpucp_mbox - Holder for the mailbox driver
 * @chans:	The mailbox channels (num_tx * num_chans of them)
 * @mbox:	The mailbox controller
 * @rx_base:	Shared base address of the CPUCP Rx registers
 * @rx_owner:	Rx-bit -> owning channel map (num_chans entries)
 * @rx_enabled:	Software RX enable mask, protected by @en_lock
 * @en_lock:	Rx lock
 * @irq:		Shared Rx interrupt, drained before client detachment
 * @num_chans:	Number of Rx status bits per window
 * @num_tx:	Number of Tx windows
 */
struct qcom_cpucp_mbox {
	struct mbox_chan *chans;
	struct mbox_controller mbox;
	void __iomem *rx_base;
	struct mbox_chan **rx_owner;
	u64 rx_enabled;
	/* Protects Rx ownership, enable state and shared Rx register access. */
	spinlock_t en_lock;
	int irq;
	int num_chans;
	int num_tx;
};

static irqreturn_t qcom_cpucp_mbox_irq_fn(int irq, void *data)
{
	struct qcom_cpucp_mbox *cpucp = data;
	u64 status;
	int i;

	status = readq(cpucp->rx_base + APSS_CPUCP_RX_MBOX_STAT);

	for_each_set_bit(i, (unsigned long *)&status, cpucp->num_chans) {
		struct mbox_chan *chan;
		unsigned long flags;
		u64 val;

		spin_lock_irqsave(&cpucp->en_lock, flags);
		/* Shutdown keeps the owner reserved while its callbacks drain. */
		if (!(cpucp->rx_enabled & BIT_ULL(i))) {
			spin_unlock_irqrestore(&cpucp->en_lock, flags);
			continue;
		}

		chan = cpucp->rx_owner[i];
		val = readq(cpucp->rx_base + APSS_CPUCP_RX_MBOX_CMD(i));
		writeq(BIT_ULL(i), cpucp->rx_base + APSS_CPUCP_RX_MBOX_CLEAR);
		spin_unlock_irqrestore(&cpucp->en_lock, flags);

		/*
		 * Shutdown drains this IRQ before the client can be detached.
		 * Invoke mbox_chan_received_data() outside driver and channel
		 * locks to avoid a PREEMPT_RT self-deadlock: mbox_chan_received_data()
		 * can call back into mbox_send_message() via scmi_rx_callback()
		 * -> mailbox_clear_channel(), which re-acquires chan->lock
		 * (converted to an rt_spinlock under PREEMPT_RT).
		 */
		if (chan)
			mbox_chan_received_data(chan, &val);
	}

	return IRQ_HANDLED;
}

static int qcom_cpucp_mbox_startup(struct mbox_chan *chan)
{
	struct qcom_cpucp_mbox *cpucp = container_of(chan->mbox,
						     struct qcom_cpucp_mbox, mbox);
	struct qcom_cpucp_mbox_chan *mchan = chan->con_priv;
	unsigned long flags;

	spin_lock_irqsave(&cpucp->en_lock, flags);
	/* The first channel started for an index owns its shared Rx interrupt. */
	if (!cpucp->rx_owner[mchan->index]) {
		cpucp->rx_owner[mchan->index] = chan;
		cpucp->rx_enabled |= BIT_ULL(mchan->index);
		writeq(cpucp->rx_enabled, cpucp->rx_base + APSS_CPUCP_RX_MBOX_EN);
	}
	spin_unlock_irqrestore(&cpucp->en_lock, flags);

	return 0;
}

static void qcom_cpucp_mbox_shutdown(struct mbox_chan *chan)
{
	struct qcom_cpucp_mbox *cpucp = container_of(chan->mbox,
						     struct qcom_cpucp_mbox, mbox);
	struct qcom_cpucp_mbox_chan *mchan = chan->con_priv;
	unsigned long flags;

	spin_lock_irqsave(&cpucp->en_lock, flags);
	if (cpucp->rx_owner[mchan->index] != chan) {
		spin_unlock_irqrestore(&cpucp->en_lock, flags);
		return;
	}

	cpucp->rx_enabled &= ~BIT_ULL(mchan->index);
	writeq(cpucp->rx_enabled, cpucp->rx_base + APSS_CPUCP_RX_MBOX_EN);
	spin_unlock_irqrestore(&cpucp->en_lock, flags);

	/* Keep this owner reserved until callbacks using it have finished. */
	synchronize_irq(cpucp->irq);

	spin_lock_irqsave(&cpucp->en_lock, flags);
	/* Existing Tx-only channels do not automatically inherit Rx. */
	cpucp->rx_owner[mchan->index] = NULL;
	spin_unlock_irqrestore(&cpucp->en_lock, flags);
}

static int qcom_cpucp_mbox_send_data(struct mbox_chan *chan, void *data)
{
	struct qcom_cpucp_mbox_chan *mchan = chan->con_priv;
	u32 *val = data;

	/*
	 * mailbox_clear_channel() calls mbox_send_message() with NULL data to
	 * signal the remote side that the channel has been cleared.  Nothing
	 * needs to be written to the TX register in that case, so just return.
	 */
	if (!val)
		return 0;

	writel(*val, mchan->tx_base + APSS_CPUCP_TX_MBOX_CMD(mchan->index) +
	       APSS_CPUCP_MBOX_CMD_OFF);

	return 0;
}

static struct mbox_chan *qcom_cpucp_mbox_xlate(struct mbox_controller *mbox,
					       const struct of_phandle_args *sp)
{
	struct qcom_cpucp_mbox *cpucp = container_of(mbox,
						     struct qcom_cpucp_mbox, mbox);
	unsigned int window, index;

	if (sp->args_count == 1) {
		window = 0;
		index = sp->args[0];
	} else if (sp->args_count == 2) {
		window = sp->args[0];
		index = sp->args[1];
	} else {
		return ERR_PTR(-EINVAL);
	}

	if (window >= cpucp->num_tx || index >= cpucp->num_chans)
		return ERR_PTR(-EINVAL);

	return &cpucp->chans[window * cpucp->num_chans + index];
}

static const struct mbox_chan_ops qcom_cpucp_mbox_chan_ops = {
	.startup = qcom_cpucp_mbox_startup,
	.send_data = qcom_cpucp_mbox_send_data,
	.shutdown = qcom_cpucp_mbox_shutdown
};

static int qcom_cpucp_mbox_probe(struct platform_device *pdev)
{
	const struct qcom_cpucp_mbox_data *data;
	struct qcom_cpucp_mbox_chan *mchans;
	struct device *dev = &pdev->dev;
	struct qcom_cpucp_mbox *cpucp;
	struct mbox_controller *mbox;
	int i, j, ret, ntx;

	data = of_device_get_match_data(dev);
	if (!data)
		return dev_err_probe(dev, -EINVAL, "No match data found\n");

	cpucp = devm_kzalloc_obj(dev, *cpucp);
	if (!cpucp)
		return -ENOMEM;

	spin_lock_init(&cpucp->en_lock);

	/* reg[0] = shared Rx space; reg[1..N] = per-window Tx spaces. */
	cpucp->rx_base = devm_of_iomap(dev, dev->of_node, 0, NULL);
	if (IS_ERR(cpucp->rx_base))
		return PTR_ERR(cpucp->rx_base);

	ret = of_property_count_elems_of_size(dev->of_node, "reg",
					      sizeof(u32) * (of_n_addr_cells(dev->of_node) +
							     of_n_size_cells(dev->of_node)));
	if (ret < 0)
		return ret;
	if (ret < 2 || ret > APSS_CPUCP_MAX_TX_WINDOWS + 1)
		return dev_err_probe(dev, -EINVAL, "Invalid number of register regions\n");
	ntx = ret - 1;

	cpucp->num_tx = ntx;
	cpucp->num_chans = data->num_chans;

	cpucp->chans = devm_kzalloc_objs(dev, *cpucp->chans, ntx * cpucp->num_chans);
	mchans = devm_kzalloc_objs(dev, *mchans, ntx * cpucp->num_chans);
	cpucp->rx_owner = devm_kzalloc_objs(dev, *cpucp->rx_owner, cpucp->num_chans);
	if (!cpucp->chans || !mchans || !cpucp->rx_owner)
		return -ENOMEM;

	for (i = 0; i < ntx; i++) {
		void __iomem *tx_base;

		tx_base = devm_of_iomap(dev, dev->of_node, i + 1, NULL);
		if (IS_ERR(tx_base))
			return PTR_ERR(tx_base);

		for (j = 0; j < cpucp->num_chans; j++) {
			int slot = i * cpucp->num_chans + j;

			mchans[slot].tx_base = tx_base;
			mchans[slot].index = j;
			cpucp->chans[slot].con_priv = &mchans[slot];
		}
	}

	writeq(0, cpucp->rx_base + APSS_CPUCP_RX_MBOX_EN);
	writeq(0, cpucp->rx_base + APSS_CPUCP_RX_MBOX_CLEAR);
	writeq(0, cpucp->rx_base + APSS_CPUCP_RX_MBOX_MAP);

	cpucp->irq = platform_get_irq(pdev, 0);
	if (cpucp->irq < 0)
		return cpucp->irq;

	ret = devm_request_irq(dev, cpucp->irq, qcom_cpucp_mbox_irq_fn,
			       IRQF_TRIGGER_HIGH | IRQF_NO_SUSPEND,
			       "apss_cpucp_mbox", cpucp);
	if (ret < 0)
		return ret;

	writeq(APSS_CPUCP_RX_MBOX_CMD_MASK, cpucp->rx_base + APSS_CPUCP_RX_MBOX_MAP);

	mbox = &cpucp->mbox;
	mbox->dev = dev;
	mbox->num_chans = ntx * cpucp->num_chans;
	mbox->chans = cpucp->chans;
	mbox->ops = &qcom_cpucp_mbox_chan_ops;
	mbox->of_xlate = qcom_cpucp_mbox_xlate;

	ret = devm_mbox_controller_register(dev, mbox);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to create mailbox\n");

	return 0;
}

static const struct qcom_cpucp_mbox_data qcom_x1e80100_mbox_data = {
	.num_chans = 3,
};

static const struct qcom_cpucp_mbox_data qcom_nord_mbox_data = {
	.num_chans = 16,
};

static const struct of_device_id qcom_cpucp_mbox_of_match[] = {
	{ .compatible = "qcom,nord-cpucp-mbox", .data = &qcom_nord_mbox_data },
	{ .compatible = "qcom,x1e80100-cpucp-mbox", .data = &qcom_x1e80100_mbox_data },
	{}
};
MODULE_DEVICE_TABLE(of, qcom_cpucp_mbox_of_match);

static struct platform_driver qcom_cpucp_mbox_driver = {
	.probe = qcom_cpucp_mbox_probe,
	.driver = {
		.name = "qcom_cpucp_mbox",
		.of_match_table = qcom_cpucp_mbox_of_match,
	},
};

static int __init qcom_cpucp_mbox_init(void)
{
	return platform_driver_register(&qcom_cpucp_mbox_driver);
}
core_initcall(qcom_cpucp_mbox_init);

static void __exit qcom_cpucp_mbox_exit(void)
{
	platform_driver_unregister(&qcom_cpucp_mbox_driver);
}
module_exit(qcom_cpucp_mbox_exit);

MODULE_DESCRIPTION("QTI CPUCP MBOX Driver");
MODULE_LICENSE("GPL");
