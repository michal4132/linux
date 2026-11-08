// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Anyka EV330 UART0 with its dedicated L2 buffers.
 * Register sequences derived from Anyka's ak_uart.c and ak_uart.h.
 * Copyright (C) 2018 Anyka(Guangzhou) Microelectronics Technology Co., Ltd.
 * Original authors: Zhipeng Zhang and Feilong Dong.
 */
#include <linux/soc/anyka/ev330-l2.h>
#include <linux/clk.h>
#include <linux/console.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/serial_core.h>
#include <linux/tty_flip.h>

#define EV330_CONF1		0x00
#define EV330_CONF2		0x04
#define EV330_DATA		0x08
#define EV330_THRESHOLD		0x0c
#define EV330_TIMEOUT		0x18
#define EV330_ENABLE		BIT(21)
#define EV330_DIV_ADJUST		BIT(22)
#define EV330_TIMEOUT_ENABLE	BIT(23)
#define EV330_PARITY_EVEN	BIT(25)
#define EV330_PARITY_ENABLE	BIT(26)
#define EV330_TX_CLEAR		BIT(28)
#define EV330_RX_CLEAR		BIT(29)
#define EV330_RX_FULL		BIT(1)
#define EV330_RX_TIMEOUT	BIT(2)
#define EV330_RX_ERROR		BIT(3)
#define EV330_TX_VALID		BIT(16)
#define EV330_RX_MEM_READY	BIT(17)
#define EV330_RX_OVERRUN		BIT(18)
#define EV330_TX_END		BIT(19)
#define EV330_RX_FULL_IE		BIT(21)
#define EV330_RX_TIMEOUT_IE	BIT(22)
#define EV330_RX_ERROR_IE	BIT(23)
#define EV330_TX_END_IE		BIT(27)
#define EV330_RX_THRESHOLD_IE	BIT(28)
#define EV330_RX_THRESHOLD	BIT(30)
#define EV330_RX_START		BIT(31)
#define EV330_RX_IRQS		(EV330_RX_FULL_IE | EV330_RX_TIMEOUT_IE | \
				 EV330_RX_ERROR_IE | EV330_RX_THRESHOLD_IE)
#define EV330_RX_ACK		(EV330_RX_FULL | EV330_RX_TIMEOUT | \
				 EV330_RX_ERROR | EV330_RX_THRESHOLD)
#define EV330_RX_SIZE		128
#define EV330_TX_SIZE		64

struct ev330_uart {
	struct uart_port port;
	void __iomem *buffers;
	void __iomem *l2_status;
	struct ev330_l2 *l2;
	u32 ier;
	unsigned int rx_tail;
	bool tx_busy;
};

static struct uart_driver ev330_uart_driver;
static struct ev330_uart *ev330_uart0;

static struct ev330_uart *to_ev330(struct uart_port *port)
{
	return container_of(port, struct ev330_uart, port);
}

static void ev330_clear_buffer(struct ev330_uart *up, bool rx)
{
	if (up->l2) {
		ev330_l2_uart_clear(up->l2, rx);
		return;
	}
	/* Only UART0 is supported; preserve the other L2 buffer controls. */
	writel(readl(up->l2_status) | BIT(rx ? 17 : 16), up->l2_status);
}

static void ev330_send(struct ev330_uart *up, const u8 *buf, unsigned int count,
		       u32 ier)
{
	void __iomem *base = up->port.membase;
	unsigned int i, j;
	u32 word;

	writel(readl(base + EV330_CONF1) | EV330_TX_CLEAR, base + EV330_CONF1);
	ev330_clear_buffer(up, false);
	writel(0, up->buffers + 0x3c);
	for (i = 0; i < count; i += 4) {
		word = 0;
		for (j = 0; j < 4 && i + j < count; j++)
			word |= (u32)buf[i + j] << (j * 8);
		writel(word, up->buffers + i);
	}
	writel(readl(base + EV330_THRESHOLD) | BIT(11), base + EV330_THRESHOLD);
	writel(ier | (count << 4) | EV330_TX_VALID, base + EV330_CONF2);
}

static void ev330_stop_tx(struct uart_port *port)
{
	struct ev330_uart *up = to_ev330(port);

	up->ier &= ~EV330_TX_END_IE;
	writel(up->ier, port->membase + EV330_CONF2);
}

static void ev330_start_tx(struct uart_port *port)
{
	struct ev330_uart *up = to_ev330(port);
	u8 buf[EV330_TX_SIZE];
	unsigned int count = 0;

	if (up->tx_busy && !(readl(port->membase + EV330_CONF2) & EV330_TX_END))
		return;
	up->tx_busy = false;
	if (port->x_char) {
		buf[count++] = port->x_char;
		port->x_char = 0;
		port->icount.tx++;
	}
	if (!uart_tx_stopped(port))
		count += uart_fifo_out(port, buf + count, sizeof(buf) - count);
	if (!count) {
		ev330_stop_tx(port);
		return;
	}
	up->ier |= EV330_TX_END_IE;
	up->tx_busy = true;
	ev330_send(up, buf, count, up->ier);
	if (kfifo_len(&port->state->port.xmit_fifo) < WAKEUP_CHARS)
		uart_write_wakeup(port);
}

static unsigned int ev330_tx_empty(struct uart_port *port)
{
	return readl(port->membase + EV330_CONF2) & EV330_TX_END ? TIOCSER_TEMT : 0;
}

static unsigned int ev330_get_mctrl(struct uart_port *port)
{
	return TIOCM_CAR | TIOCM_DSR | TIOCM_CTS;
}

static void ev330_set_mctrl(struct uart_port *port, unsigned int mctrl)
{
	/* No modem control pins are connected on the supported board. */
}

static void ev330_stop_rx(struct uart_port *port)
{
	struct ev330_uart *up = to_ev330(port);

	up->ier &= ~EV330_RX_IRQS;
	writel(up->ier, port->membase + EV330_CONF2);
}

static void ev330_receive(struct ev330_uart *up, u32 status, u32 ier)
{
	struct uart_port *port = &up->port;
	unsigned int head, count;
	u8 ch;

	writel(ier | (status & EV330_RX_ACK), port->membase + EV330_CONF2);
	head = (readl(port->membase + EV330_DATA) >> 13) & 0x7f;
	count = (head - up->rx_tail) & 0x7f;
	if (!count && (status & (EV330_RX_FULL | EV330_RX_MEM_READY)))
		count = EV330_RX_SIZE;
	if (status & EV330_RX_ERROR)
		port->icount.frame++;
	if (status & EV330_RX_OVERRUN) {
		port->icount.overrun++;
		tty_insert_flip_char(&port->state->port, 0, TTY_OVERRUN);
	}
	while (count--) {
		ch = readb(up->buffers + 0x80 + up->rx_tail);
		up->rx_tail = (up->rx_tail + 1) & 0x7f;
		port->icount.rx++;
		if (!uart_handle_sysrq_char(port, ch) &&
		    !(port->ignore_status_mask & EV330_RX_ACK))
			uart_insert_char(port, 0, 0, ch, TTY_NORMAL);
	}
	if (status & EV330_RX_TIMEOUT)
		writel(readl(port->membase + EV330_THRESHOLD) | EV330_RX_START,
		       port->membase + EV330_THRESHOLD);
}

static irqreturn_t ev330_uart_irq(int irq, void *data)
{
	struct ev330_uart *up = data;
	struct uart_port *port = &up->port;
	u32 status;
	bool rx, tx;

	uart_port_lock(port);
	status = readl(port->membase + EV330_CONF2);
	rx = ((up->ier & EV330_RX_THRESHOLD_IE) && (status & EV330_RX_THRESHOLD)) ||
	     ((up->ier & EV330_RX_TIMEOUT_IE) && (status & EV330_RX_TIMEOUT)) ||
	     ((up->ier & EV330_RX_FULL_IE) &&
	      (status & (EV330_RX_FULL | EV330_RX_MEM_READY))) ||
	     ((up->ier & EV330_RX_ERROR_IE) && (status & EV330_RX_ERROR));
	tx = (up->ier & EV330_TX_END_IE) && (status & EV330_TX_END);
	if (rx)
		ev330_receive(up, status, up->ier);
	if (tx) {
		up->tx_busy = false;
		ev330_start_tx(port);
	}
	uart_port_unlock(port);
	if (rx)
		tty_flip_buffer_push(&port->state->port);
	return rx || tx ? IRQ_HANDLED : IRQ_NONE;
}

static int ev330_startup(struct uart_port *port)
{
	struct ev330_uart *up = to_ev330(port);
	unsigned long flags;
	u32 val;
	int ret;

	writel(0, port->membase + EV330_CONF2);
	ret = request_irq(port->irq, ev330_uart_irq, 0, "ev330-uart0", up);
	if (ret)
		return ret;
	uart_port_lock_irqsave(port, &flags);
	up->tx_busy = false;
	up->rx_tail = 0;
	ev330_clear_buffer(up, true);
	val = readl(port->membase + EV330_CONF1);
	val |= EV330_ENABLE | EV330_TIMEOUT_ENABLE | EV330_RX_CLEAR | BIT(20);
	writel(val, port->membase + EV330_CONF1);
	writel(0x1f << 16, port->membase + EV330_TIMEOUT);
	val = readl(port->membase + EV330_DATA) & ~GENMASK(31, 25);
	writel(val, port->membase + EV330_DATA);
	val = readl(port->membase + EV330_THRESHOLD);
	val = (val & ~GENMASK(4, 0)) | 0x1f;
	writel(val | BIT(5), port->membase + EV330_THRESHOLD);
	udelay(10);
	writel(val & ~BIT(5), port->membase + EV330_THRESHOLD);
	udelay(10);
	writel((val & ~BIT(5)) | EV330_RX_START, port->membase + EV330_THRESHOLD);
	up->ier = EV330_RX_IRQS;
	writel(up->ier | EV330_RX_ACK, port->membase + EV330_CONF2);
	uart_port_unlock_irqrestore(port, flags);
	return 0;
}

static void ev330_shutdown(struct uart_port *port)
{
	struct ev330_uart *up = to_ev330(port);
	unsigned long flags;

	uart_port_lock_irqsave(port, &flags);
	up->ier = 0;
	writel(0, port->membase + EV330_CONF2);
	uart_port_unlock_irqrestore(port, flags);
	free_irq(port->irq, up);
}

static void ev330_set_termios(struct uart_port *port, struct ktermios *termios,
			      const struct ktermios *old)
{
	unsigned int baud;
	unsigned long flags;
	u32 val;

	/* Only eight data bits, one stop bit, and no modem control supported. */
	termios->c_cflag &= ~(CSIZE | CSTOPB | CRTSCTS | CMSPAR);
	termios->c_cflag |= CS8 | CLOCAL;
	baud = uart_get_baud_rate(port, termios, old,
				  DIV_ROUND_UP(port->uartclk, 65536), port->uartclk / 32);
	uart_port_lock_irqsave(port, &flags);
	val = readl(port->membase + EV330_CONF1);
	val &= ~(GENMASK(15, 0) | EV330_DIV_ADJUST |
		 EV330_PARITY_ENABLE | EV330_PARITY_EVEN | BIT(18) | BIT(19));
	val |= (port->uartclk / baud - 1) & 0xffff;
	if (port->uartclk % baud)
		val |= EV330_DIV_ADJUST;
	if (termios->c_cflag & PARENB) {
		val |= EV330_PARITY_ENABLE;
		if (!(termios->c_cflag & PARODD))
			val |= EV330_PARITY_EVEN;
	}
	writel(val | EV330_ENABLE, port->membase + EV330_CONF1);
	port->ignore_status_mask = termios->c_cflag & CREAD ? 0 : EV330_RX_ACK;
	uart_update_timeout(port, termios->c_cflag, baud);
	uart_port_unlock_irqrestore(port, flags);
	tty_termios_encode_baud_rate(termios, baud, baud);
}

static const char *ev330_type(struct uart_port *port)
{
	return "Anyka EV330 UART0";
}

static void ev330_config_port(struct uart_port *port, int flags)
{
	if (flags & UART_CONFIG_TYPE)
		port->type = PORT_GENERIC;
}

static int ev330_request_port(struct uart_port *port)
{
	return 0;
}

static void ev330_release_port(struct uart_port *port)
{
}

static const struct uart_ops ev330_uart_ops = {
	.tx_empty = ev330_tx_empty,
	.set_mctrl = ev330_set_mctrl,
	.get_mctrl = ev330_get_mctrl,
	.stop_tx = ev330_stop_tx,
	.start_tx = ev330_start_tx,
	.stop_rx = ev330_stop_rx,
	.startup = ev330_startup,
	.shutdown = ev330_shutdown,
	.set_termios = ev330_set_termios,
	.type = ev330_type,
	.config_port = ev330_config_port,
	.request_port = ev330_request_port,
	.release_port = ev330_release_port,
};

#ifdef CONFIG_SERIAL_ANYKA_EV330_CONSOLE
/* The console holds the port lock with interrupts disabled while polling. */
static bool ev330_console_tx_done(struct ev330_uart *up, u32 status, bool rx)
{
	if (rx && (status & (EV330_RX_ACK | EV330_RX_MEM_READY))) {
		ev330_receive(up, status, up->ier & ~EV330_TX_END_IE);
		tty_flip_buffer_push(&up->port.state->port);
	}

	return status & EV330_TX_END;
}

static void ev330_console_putchar(struct ev330_uart *up, unsigned char ch,
				  bool rx)
{
	u32 status;

	ev330_send(up, &ch, 1, up->ier & ~EV330_TX_END_IE);
	readl_poll_timeout_atomic(up->port.membase + EV330_CONF2, status,
				  ev330_console_tx_done(up, status, rx), 1, 10000);
}

static void ev330_console_write(struct console *co, const char *s, unsigned int n)
{
	struct ev330_uart *up = ev330_uart0;
	unsigned long flags;
	bool locked, rx;
	unsigned int i;
	u32 status;

	if (!up)
		return;
	if (oops_in_progress) {
		locked = uart_port_trylock_irqsave(&up->port, &flags);
	} else {
		uart_port_lock_irqsave(&up->port, &flags);
		locked = true;
	}
	/* Do not touch tty state during early boot or an unlocked oops write. */
	rx = locked && up->port.state && (up->ier & EV330_RX_IRQS);
	writel(up->ier & ~EV330_TX_END_IE, up->port.membase + EV330_CONF2);
	if (up->tx_busy)
		readl_poll_timeout_atomic(up->port.membase + EV330_CONF2, status,
					  ev330_console_tx_done(up, status, rx), 1, 500000);
	for (i = 0; i < n; i++) {
		if (s[i] == '\n')
			ev330_console_putchar(up, '\r', rx);
		ev330_console_putchar(up, s[i], rx);
	}
	writel(up->ier, up->port.membase + EV330_CONF2);
	if (locked)
		uart_port_unlock_irqrestore(&up->port, flags);
}

static int ev330_console_setup(struct console *co, char *options)
{
	int baud = 115200, bits = 8, parity = 'n', flow = 'n';

	if (!ev330_uart0 || co->index > 0)
		return -ENODEV;
	co->index = 0;
	if (options)
		uart_parse_options(options, &baud, &parity, &bits, &flow);
	return uart_set_options(&ev330_uart0->port, co, baud, parity, bits, flow);
}

static struct console ev330_uart_console = {
	.name = "ttyAK",
	.write = ev330_console_write,
	.device = uart_console_device,
	.setup = ev330_console_setup,
	.flags = CON_PRINTBUFFER,
	.index = -1,
	.data = &ev330_uart_driver,
};

#define EV330_CONSOLE (&ev330_uart_console)
#else
#define EV330_CONSOLE NULL
#endif

static struct uart_driver ev330_uart_driver = {
	.owner = THIS_MODULE,
	.driver_name = "anyka-ev330-uart",
	.dev_name = "ttyAK",
	.nr = 1,
	.cons = EV330_CONSOLE,
};

static int ev330_uart_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ev330_uart *up;
	struct resource *res;
	struct clk *clk;
	int ret;

	if (ev330_uart0)
		return -EBUSY;
	up = devm_kzalloc(dev, sizeof(*up), GFP_KERNEL);
	if (!up)
		return -ENOMEM;
	up->port.membase = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(up->port.membase))
		return PTR_ERR(up->port.membase);
	up->port.mapbase = res->start;
	up->buffers = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(up->buffers))
		return PTR_ERR(up->buffers);
	if (of_find_property(dev->of_node, "anyka,l2", NULL)) {
		up->l2 = ev330_l2_get(dev);
		if (IS_ERR(up->l2))
			return PTR_ERR(up->l2);
	} else {
		up->l2_status = devm_platform_ioremap_resource(pdev, 2);
		if (IS_ERR(up->l2_status))
			return PTR_ERR(up->l2_status);
	}
	ret = platform_get_irq(pdev, 0);
	if (ret < 0)
		return ret;
	up->port.irq = ret;
	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	up->port.uartclk = clk_get_rate(clk);
	if (!up->port.uartclk)
		return -EINVAL;
	up->port.dev = dev;
	up->port.iotype = UPIO_MEM;
	up->port.fifosize = EV330_TX_SIZE;
	up->port.flags = UPF_BOOT_AUTOCONF;
	up->port.ops = &ev330_uart_ops;
	spin_lock_init(&up->port.lock);
	ev330_uart0 = up;
	platform_set_drvdata(pdev, up);
	ret = uart_add_one_port(&ev330_uart_driver, &up->port);
	if (ret)
		ev330_uart0 = NULL;
	return ret;
}

static void ev330_uart_remove(struct platform_device *pdev)
{
	struct ev330_uart *up = platform_get_drvdata(pdev);

	uart_remove_one_port(&ev330_uart_driver, &up->port);
	ev330_uart0 = NULL;
}

static const struct of_device_id ev330_uart_match[] = {
	{ .compatible = "anyka,ak3918ev330-uart0" },
	{ }
};
MODULE_DEVICE_TABLE(of, ev330_uart_match);

static struct platform_driver ev330_uart_platform_driver = {
	.probe = ev330_uart_probe,
	.remove = ev330_uart_remove,
	.driver = {
		.name = "anyka-ev330-uart",
		.of_match_table = ev330_uart_match,
	},
};

static int __init ev330_uart_init(void)
{
	int ret;

	ret = uart_register_driver(&ev330_uart_driver);
	if (ret)
		return ret;
	ret = platform_driver_register(&ev330_uart_platform_driver);
	if (ret)
		uart_unregister_driver(&ev330_uart_driver);
	return ret;
}
module_init(ev330_uart_init);

static void __exit ev330_uart_exit(void)
{
	platform_driver_unregister(&ev330_uart_platform_driver);
	uart_unregister_driver(&ev330_uart_driver);
}
module_exit(ev330_uart_exit);

MODULE_DESCRIPTION("Anyka EV330 UART0 driver");
MODULE_LICENSE("GPL");
