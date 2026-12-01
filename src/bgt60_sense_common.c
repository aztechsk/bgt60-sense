/*
 * bgt60_sense_common.c
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#include <FreeRTOS.h>
#include <task.h>
#include <string.h>
#include <gentyp.h>
#include "sysconf.h"
#include "bgt60_sense_common.h"

#if BGT60_SENSE_COMMON == 1

#include "board.h"
#include "msgconf.h"
#include "criterr.h"
#include "tools.h"
#include "xensiv_bgt60trxx_platform.h"

#if !defined(BGT60UTR_SPI_SCK_HZ) || BGT60UTR_SPI_SCK_HZ < 16000000 || BGT60UTR_SPI_SCK_HZ >= 25000000
#error "BGT60UTR_SPI_SCK_HZ must be at least 16 MHz and below 25 MHz for standard MISO"
#endif

#if !defined(BGT60UTR_SPI_DLY_BCS_NS) || BGT60UTR_SPI_DLY_BCS_NS < 9
#error "BGT60UTR_SPI_DLY_BCS_NS must be at least 9 ns"
#endif

const uint32_t bgt60_sense_register_list[] = BGT60_RF_REGISTER_WORDS;

_Static_assert(sizeof(bgt60_sense_register_list) / sizeof(bgt60_sense_register_list[0]) ==
	BGT60_RF_NUM_REGS, "BGT60UTR register count mismatch");

#define SPI_SHORT_TRANS_MAX_BYTES 4U
#define SPI_HAL_SHORT_TRANS SPI_HAL_POLL
#define SPI_HAL_LONG_TRANS SPI_HAL_DMA
#define SPI_BUF_SIZE BGT60_RF_SPI_BUFFER_BYTES

_Static_assert(SPI_BUF_SIZE >= SPI_SHORT_TRANS_MAX_BYTES, "BGT60 SENSE short SPI buffer too small");
_Static_assert(SPI_BUF_SIZE == BGT60_RF_FIFO_PAYLOAD_BYTES, "BGT60 SENSE SPI buffer mismatch");
_Static_assert(BGT60_RF_FIFO_PAYLOAD_BYTES == BGT60_RF_FIFO_WORDS * XENSIV_BGT60TRXX_FIFO_WORD_SIZE_BYTES,
	"BGT60 SENSE FIFO payload mismatch");

static uint8_t spi_buf[SPI_BUF_SIZE];
struct bgt60_sense_stats bgt60_sense_stats;

static const struct txt_item bgt60utr_err[] = {
	{XENSIV_BGT60TRXX_STATUS_OK, "STATUS_OK"},
	{XENSIV_BGT60TRXX_STATUS_COM_ERROR, "COM_ERROR"},
	{XENSIV_BGT60TRXX_STATUS_DEV_ERROR, "DEV_ERROR"},
	{XENSIV_BGT60TRXX_STATUS_TIMEOUT_ERROR, "TIMEOUT_ERROR"},
	{XENSIV_BGT60TRXX_STATUS_GSR0_ERROR, "GSR0_ERROR"},
	{0, NULL}
};

/**
 * bgt60_sense_iface_init
 */
void bgt60_sense_iface_init(struct bgt60utr_iface *iface)
{
	iface->spi.cfg.spi_bus_id = BGT60UTR_SPI_BUS_ID;
	iface->spi.cfg.dly_bct_ns = BGT60UTR_SPI_DLY_BCT_NS;
	iface->spi.cfg.dly_bcs_ns = BGT60UTR_SPI_DLY_BCS_NS;
	iface->spi.cfg.sck_hz = BGT60UTR_SPI_SCK_HZ;
	iface->spi.cfg.csel_num = BGT60UTR_SPI_CSEL_NUM;
	iface->spi.cfg.csel_cont = gpio_hal_get_ctrl(BGT60UTR_CS_CONT_ID);
	iface->spi.cfg.csel_pin = BGT60UTR_CS_PIN_ID;
	iface->spi.cfg.mode = SPI_HAL_MODE0;
	iface->spi.cfg.bits_trans = SPI_HAL_8_BIT_TRANS;
	iface->spi.cfg.cs_rise = false;
	spi_hal_dev_init(&iface->spi);
	iface->rst_pin = BGT60UTR_RST_PIN_ID;
	iface->rst_cont = gpio_hal_get_ctrl(BGT60UTR_RST_CONT_ID);
	iface->irq_pin = BGT60UTR_IRQ_PIN_ID;
	iface->irq_cont = gpio_hal_get_ctrl(BGT60UTR_IRQ_CONT_ID);
}

/**
 * bgt60_sense_hw_reset
 */
void bgt60_sense_hw_reset(const struct bgt60utr_iface *iface)
{
	xensiv_bgt60trxx_platform_rst_set(iface, true);
	xensiv_bgt60trxx_platform_delay(2);
	xensiv_bgt60trxx_platform_rst_set(iface, false);
	xensiv_bgt60trxx_platform_delay(2);
	xensiv_bgt60trxx_platform_rst_set(iface, true);
	xensiv_bgt60trxx_platform_delay(2);
}

/**
 * bgt60_sense_irq_config
 */
void bgt60_sense_irq_config(const struct bgt60utr_iface *iface, gpio_hal_isr_clbk_t cb)
{
	void *ctrl = iface->irq_cont;
	unsigned int pin = iface->irq_pin;

	gpio_hal_intr_disable(ctrl, pin);
	gpio_hal_set_dir(ctrl, pin, GPIO_HAL_DIR_INPUT);
	gpio_hal_set_pull(ctrl, pin, GPIO_HAL_PULL_DOWN);
	gpio_hal_set_filter(ctrl, pin, GPIO_HAL_FILTER_NONE);
	gpio_hal_set_schmitt(ctrl, pin, TRUE);
	gpio_hal_intr_config(ctrl, pin, GPIO_HAL_INTR_LEVEL_HIGH);
	if (!gpio_hal_isr_registered(ctrl, cb)) {
		gpio_hal_isr_register(ctrl, cb);
	}
}

/**
 * xensiv_bgt60trxx_platform_rst_set
 */
void xensiv_bgt60trxx_platform_rst_set(const void *iface, bool val)
{
	const struct bgt60utr_iface *bgt_iface = iface;

	gpio_hal_set_level(bgt_iface->rst_cont, bgt_iface->rst_pin, val ? GPIO_HAL_HIGH : GPIO_HAL_LOW);
}

/**
 * xensiv_bgt60trxx_platform_spi_transfer
 */
int32_t xensiv_bgt60trxx_platform_spi_transfer(void *iface, uint8_t *tx_data, uint8_t *rx_data, uint32_t len)
{
	int ret;

	if (tx_data == NULL && rx_data == NULL) {
		crit_err_exit(BAD_PARAMETER);
	}
	if (len > sizeof(spi_buf)) {
		crit_err_exit(BAD_PARAMETER);
	}
	if (tx_data) {
		memcpy(spi_buf, tx_data, len);
	} else {
		memset(spi_buf, 0xFF, len);
	}
	ret = spi_hal_xfer(&((struct bgt60utr_iface *) iface)->spi,
			   len > SPI_SHORT_TRANS_MAX_BYTES ? SPI_HAL_LONG_TRANS : SPI_HAL_SHORT_TRANS,
			   spi_buf, (int) len, NULL, 0);
	if (ret) {
		taskENTER_CRITICAL();
		bgt60_sense_stats.spi_err_cnt++;
		bgt60_sense_stats.spi_ret = ret;
		taskEXIT_CRITICAL();
		return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
	}
	if (rx_data) {
		memcpy(rx_data, spi_buf, len);
	}
	return (XENSIV_BGT60TRXX_STATUS_OK);
}

/**
 * xensiv_bgt60trxx_platform_spi_fifo_read
 */
int32_t xensiv_bgt60trxx_platform_spi_fifo_read(void *iface, uint32_t *fifo_cmd, uint16_t *rx_data, uint32_t len)
{
	int ret;

	if (len > (sizeof(spi_buf) / 3U) * 2U) {
		crit_err_exit(BAD_PARAMETER);
	}
	size_t b_len = len + len / 2U;
	memset(spi_buf, 0xFF, b_len);
	ret = spi_hal_xfer(&((struct bgt60utr_iface *) iface)->spi,
			   SPI_HAL_LONG_TRANS, fifo_cmd, 4, spi_buf, (int) b_len);
	if (ret) {
		taskENTER_CRITICAL();
		bgt60_sense_stats.spi_err_cnt++;
		bgt60_sense_stats.spi_ret = ret;
		taskEXIT_CRITICAL();
		return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
	}
	for (size_t i = 0, j = 0, r = 0; i < len / 2; i++) {
		uint32_t b = spi_buf[j + 1];
		rx_data[r++] = (uint16_t) (((uint32_t) spi_buf[j] << 4) | (b >> 4));
		rx_data[r++] = (uint16_t) (((b & 0x0fU) << 8) | spi_buf[j + 2]);
		j += 3;
	}
	return (XENSIV_BGT60TRXX_STATUS_OK);
}

/**
 * xensiv_bgt60trxx_platform_delay
 */
void xensiv_bgt60trxx_platform_delay(uint32_t ms)
{
	vTaskDelay(ms_to_os_ticks(ms));
}

/**
 * xensiv_bgt60trxx_platform_word_reverse
 */
uint32_t xensiv_bgt60trxx_platform_word_reverse(uint32_t x)
{
	return (((x & 0x000000ffU) << 24) | ((x & 0x0000ff00U) << 8) |
		((x & 0x00ff0000U) >> 8) | ((x & 0xff000000U) >> 24));
}

/**
 * xensiv_bgt60trxx_platform_assert
 */
void xensiv_bgt60trxx_platform_assert(bool expr)
{
	if (!expr) {
		crit_err_exit(UNEXP_PROG_STATE);
	}
}

/**
 * xensiv_bgt60trxx_platform_diag
 */
void xensiv_bgt60trxx_platform_diag(const void *iface, xensiv_bgt60trxx_diag_t event, uint8_t gsr0)
{
	(void) iface;
	taskENTER_CRITICAL();
	switch (event) {
	case XENSIV_BGT60TRXX_DIAG_GSR0 :
		bgt60_sense_stats.gsr0_err_cnt++;
		if (gsr0 & XENSIV_BGT60TRXX_REG_GSR0_CLK_NUM_ERR_MSK) {
			bgt60_sense_stats.clk_err_cnt++;
		}
		if (gsr0 & XENSIV_BGT60TRXX_REG_GSR0_SPI_BURST_ERR_MSK) {
			bgt60_sense_stats.burst_err_cnt++;
		}
		if (gsr0 & XENSIV_BGT60TRXX_REG_GSR0_FOU_ERR_MSK) {
			bgt60_sense_stats.fou_err_cnt++;
		}
		bgt60_sense_stats.last_gsr0 = gsr0;
		break;
	case XENSIV_BGT60TRXX_DIAG_CHIP_ID :
		bgt60_sense_stats.chip_id_err_cnt++;
		break;
	case XENSIV_BGT60TRXX_DIAG_MISO_MODE :
		bgt60_sense_stats.miso_mode_err_cnt++;
		break;
	case XENSIV_BGT60TRXX_DIAG_READBACK :
		bgt60_sense_stats.readback_err_cnt++;
		break;
	case XENSIV_BGT60TRXX_DIAG_SOFT_RESET_TIMEOUT :
		bgt60_sense_stats.soft_rst_tmo_cnt++;
		break;
	}
	taskEXIT_CRITICAL();
}

/**
 * bgt60_sense_err_str
 */
const char *bgt60_sense_err_str(int err)
{
	return (find_txt_item(err, bgt60utr_err, "ERROR_NDEF"));
}

/**
 * bgt60_sense_log_stats
 */
void bgt60_sense_log_stats(void)
{
	struct bgt60_sense_stats snapshot;

	taskENTER_CRITICAL();
	snapshot = bgt60_sense_stats;
	taskEXIT_CRITICAL();
	msg(INF, "BGT60UTR cnt: fifo_read=%u\n", snapshot.fifo_read_cnt);
	msg(INF, "BGT60UTR cnt: stm_rst=%u wait_int_tmo=%u\n", snapshot.stm_rst_cnt, snapshot.wait_int_tmo_cnt);
	msg(INF, "BGT60UTR STM err: init=%u cfg=%u fifo_limit=%u\n",
	    snapshot.init_err_cnt, snapshot.cfg_err_cnt, snapshot.fifo_limit_err_cnt);
	msg(INF, "BGT60UTR STM err: test_mode=%u start=%u fifo=%u\n",
	    snapshot.test_mode_err_cnt, snapshot.start_err_cnt, snapshot.fifo_err_cnt);
	msg(INF, "BGT60UTR SPI err: spi=%u spi_ret=%d\n", snapshot.spi_err_cnt, snapshot.spi_ret);
	msg(INF, "BGT60UTR LL err: chip_id=%u miso_mode=%u readback=%u\n",
	    snapshot.chip_id_err_cnt, snapshot.miso_mode_err_cnt, snapshot.readback_err_cnt);
	msg(INF, "BGT60UTR LL err: soft_rst_tmo=%u\n", snapshot.soft_rst_tmo_cnt);
	msg(INF, "BGT60UTR GSR0 err: total=%u clk=%u burst=%u fou=%u last=0x%02X\n",
	    snapshot.gsr0_err_cnt, snapshot.clk_err_cnt, snapshot.burst_err_cnt,
	    snapshot.fou_err_cnt, (unsigned int) snapshot.last_gsr0);
}

#endif
