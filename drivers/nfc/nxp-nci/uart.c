// SPDX-License-Identifier: GPL-2.0-only
/*
 * UART (serdev) link layer for the NXP NCI driver
 *
 * Some NXP NCI controllers (e.g. the PN549 core of the PN66V in the
 * iPhone 6s) talk NCI over a high-speed UART instead of I2C. The byte
 * stream carries the same frames as the I2C link: NCI packets (3-byte
 * header, length in the third byte) in NCI mode, and boot ROM frames
 * (2-byte big-endian header with a 10-bit length, then a CRC16) in
 * firmware download mode. The controller boots at 115200 baud, 8N1, with
 * RTS/CTS flow control. Unlike the I2C link it needs no interrupt line:
 * the controller transmits on its own.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nfc.h>
#include <linux/serdev.h>
#include <linux/skbuff.h>

#include <net/nfc/nci.h>

#include "nxp-nci.h"

#define NXP_NCI_UART_DRIVER_NAME	"nxp-nci_uart"

#define NXP_NCI_UART_BAUDRATE		115200
#define NXP_NCI_UART_WRITE_TIMEOUT	msecs_to_jiffies(1000)

/* The firmware download chunk size; the NCI path is not limited by it */
#define NXP_NCI_UART_MAX_PAYLOAD	256

#define NXP_NCI_UART_MAX_FRAME		(NXP_NCI_FW_HDR_LEN + \
					 NXP_NCI_FW_FRAME_LEN_MASK + \
					 NXP_NCI_FW_CRC_LEN)

struct nxp_nci_uart_phy {
	struct serdev_device *serdev;
	struct nci_dev *ndev;

	struct gpio_desc *gpiod_en;
	struct gpio_desc *gpiod_fw;
	struct gpio_desc *gpiod_wake;

	/* Protects mode and the frame being reassembled */
	struct mutex rx_lock;
	enum nxp_nci_mode mode;
	struct sk_buff *rx_skb;
	size_t rx_len;	/* expected frame length, 0 until the header is in */
};

static void nxp_nci_uart_rx_reset(struct nxp_nci_uart_phy *phy)
{
	kfree_skb(phy->rx_skb);
	phy->rx_skb = NULL;
	phy->rx_len = 0;
}

static void nxp_nci_uart_rx_mode(struct nxp_nci_uart_phy *phy,
				 enum nxp_nci_mode mode)
{
	mutex_lock(&phy->rx_lock);
	nxp_nci_uart_rx_reset(phy);
	phy->mode = mode;
	mutex_unlock(&phy->rx_lock);
}

/*
 * The power sequence of the vendor HAL: download request, 500 us, VEN low,
 * 10 ms, VEN high, 10 ms. Device wake stays high while the controller is
 * in use, so it doesn't drop into standby between commands. Bytes that
 * arrive while VEN toggles are glitches and are dropped.
 */
static int nxp_nci_uart_set_mode(void *phy_id, enum nxp_nci_mode mode)
{
	struct nxp_nci_uart_phy *phy = phy_id;

	nxp_nci_uart_rx_mode(phy, NXP_NCI_MODE_COLD);

	if (mode == NXP_NCI_MODE_COLD) {
		gpiod_set_value_cansleep(phy->gpiod_en, 0);
		gpiod_set_value_cansleep(phy->gpiod_fw, 0);
		gpiod_set_value_cansleep(phy->gpiod_wake, 0);
		usleep_range(10000, 15000);
		return 0;
	}

	gpiod_set_value_cansleep(phy->gpiod_wake, 1);
	gpiod_set_value_cansleep(phy->gpiod_fw, mode == NXP_NCI_MODE_FW);
	usleep_range(500, 1000);
	gpiod_set_value_cansleep(phy->gpiod_en, 0);
	usleep_range(10000, 15000);
	gpiod_set_value_cansleep(phy->gpiod_en, 1);
	usleep_range(10000, 15000);

	nxp_nci_uart_rx_mode(phy, mode);

	return 0;
}

static int nxp_nci_uart_write(void *phy_id, struct sk_buff *skb)
{
	struct nxp_nci_uart_phy *phy = phy_id;
	ssize_t r;

	r = serdev_device_write(phy->serdev, skb->data, skb->len,
				NXP_NCI_UART_WRITE_TIMEOUT);
	if (r < 0)
		return r;
	if (r != skb->len)
		return -ETIMEDOUT;

	return 0;
}

static const struct nxp_nci_phy_ops uart_phy_ops = {
	.set_mode = nxp_nci_uart_set_mode,
	.write = nxp_nci_uart_write,
};

/*
 * Returns the length of the frame that starts in the received header, or
 * 0 if the header is not complete yet, or a negative value if the first
 * byte cannot start a frame (the stream is out of sync).
 */
static int nxp_nci_uart_frame_len(struct nxp_nci_uart_phy *phy)
{
	const u8 *d = phy->rx_skb->data;
	unsigned int len = phy->rx_skb->len;

	if (phy->mode == NXP_NCI_MODE_FW) {
		if (len < NXP_NCI_FW_HDR_LEN)
			return 0;
		return NXP_NCI_FW_HDR_LEN +
		       (((d[0] << 8) | d[1]) & NXP_NCI_FW_FRAME_LEN_MASK) +
		       NXP_NCI_FW_CRC_LEN;
	}

	/* A controller sends data packets, responses and notifications */
	switch (nci_mt(d)) {
	case NCI_MT_DATA_PKT:
	case NCI_MT_RSP_PKT:
	case NCI_MT_NTF_PKT:
		break;
	default:
		return -EBADMSG;
	}
	if (len < NCI_CTRL_HDR_SIZE)
		return 0;

	return NCI_CTRL_HDR_SIZE + nci_plen(d);
}

static void nxp_nci_uart_deliver(struct nxp_nci_uart_phy *phy)
{
	struct sk_buff *skb = phy->rx_skb;

	phy->rx_skb = NULL;
	phy->rx_len = 0;

	if (phy->mode == NXP_NCI_MODE_FW)
		nxp_nci_fw_recv_frame(phy->ndev, skb);
	else
		nci_recv_frame(phy->ndev, skb);
}

static size_t nxp_nci_uart_receive_buf(struct serdev_device *serdev,
				       const u8 *data, size_t count)
{
	struct nxp_nci_uart_phy *phy = serdev_device_get_drvdata(serdev);
	size_t i;
	int len;

	mutex_lock(&phy->rx_lock);

	if (phy->mode == NXP_NCI_MODE_COLD || !phy->ndev) {
		dev_dbg(&serdev->dev, "Dropping %zu bytes while off\n", count);
		goto out;
	}

	for (i = 0; i < count; i++) {
		if (!phy->rx_skb) {
			phy->rx_skb = alloc_skb(NXP_NCI_UART_MAX_FRAME,
						GFP_KERNEL);
			if (!phy->rx_skb) {
				count = i;
				goto out;
			}
		}

		skb_put_u8(phy->rx_skb, data[i]);

		if (!phy->rx_len) {
			len = nxp_nci_uart_frame_len(phy);
			if (len < 0) {
				dev_dbg(&serdev->dev,
					"Dropping out-of-sync byte %02x\n",
					data[i]);
				skb_trim(phy->rx_skb, 0);
				continue;
			}
			phy->rx_len = len;
		}

		if (phy->rx_len && phy->rx_skb->len == phy->rx_len)
			nxp_nci_uart_deliver(phy);
	}

out:
	mutex_unlock(&phy->rx_lock);
	return count;
}

static const struct serdev_device_ops nxp_nci_uart_serdev_ops = {
	.receive_buf = nxp_nci_uart_receive_buf,
	.write_wakeup = serdev_device_write_wakeup,
};

static int nxp_nci_uart_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct nxp_nci_uart_phy *phy;
	unsigned int speed;
	int r;

	phy = devm_kzalloc(dev, sizeof(*phy), GFP_KERNEL);
	if (!phy)
		return -ENOMEM;

	phy->serdev = serdev;
	phy->mode = NXP_NCI_MODE_COLD;
	r = devm_mutex_init(dev, &phy->rx_lock);
	if (r)
		return r;

	phy->gpiod_en = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(phy->gpiod_en))
		return dev_err_probe(dev, PTR_ERR(phy->gpiod_en),
				     "Failed to get EN gpio\n");

	phy->gpiod_fw = devm_gpiod_get_optional(dev, "firmware",
						GPIOD_OUT_LOW);
	if (IS_ERR(phy->gpiod_fw))
		return dev_err_probe(dev, PTR_ERR(phy->gpiod_fw),
				     "Failed to get FW gpio\n");

	phy->gpiod_wake = devm_gpiod_get_optional(dev, "device-wakeup",
						  GPIOD_OUT_LOW);
	if (IS_ERR(phy->gpiod_wake))
		return dev_err_probe(dev, PTR_ERR(phy->gpiod_wake),
				     "Failed to get device wake gpio\n");

	serdev_device_set_drvdata(serdev, phy);
	serdev_device_set_client_ops(serdev, &nxp_nci_uart_serdev_ops);

	r = devm_serdev_device_open(dev, serdev);
	if (r)
		return dev_err_probe(dev, r, "Unable to open the UART\n");

	speed = serdev_device_set_baudrate(serdev, NXP_NCI_UART_BAUDRATE);
	if (speed != NXP_NCI_UART_BAUDRATE)
		return dev_err_probe(dev, -EINVAL, "Baud rate %u, not %u\n",
				     speed, NXP_NCI_UART_BAUDRATE);
	serdev_device_set_flow_control(serdev, true);
	r = serdev_device_set_parity(serdev, SERDEV_PARITY_NONE);
	if (r)
		return dev_err_probe(dev, r, "Unable to clear the parity\n");

	return nxp_nci_probe(phy, dev, &uart_phy_ops,
			     NXP_NCI_UART_MAX_PAYLOAD, &phy->ndev);
}

static void nxp_nci_uart_remove(struct serdev_device *serdev)
{
	struct nxp_nci_uart_phy *phy = serdev_device_get_drvdata(serdev);

	/* Powers the controller down, after which nothing is delivered */
	nxp_nci_remove(phy->ndev);

	mutex_lock(&phy->rx_lock);
	nxp_nci_uart_rx_reset(phy);
	phy->ndev = NULL;
	mutex_unlock(&phy->rx_lock);
}

static const struct of_device_id of_nxp_nci_uart_match[] = {
	{ .compatible = "nxp,nxp-nci-uart" },
	{ }
};
MODULE_DEVICE_TABLE(of, of_nxp_nci_uart_match);

static struct serdev_device_driver nxp_nci_uart_driver = {
	.probe = nxp_nci_uart_probe,
	.remove = nxp_nci_uart_remove,
	.driver = {
		.name = NXP_NCI_UART_DRIVER_NAME,
		.of_match_table = of_nxp_nci_uart_match,
	},
};
module_serdev_device_driver(nxp_nci_uart_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("UART driver for NXP NCI NFC controllers");
