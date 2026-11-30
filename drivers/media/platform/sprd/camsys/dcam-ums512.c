// SPDX-License-Identifier: GPL-2.0-only
/*
 * Unisoc UMS512 DCAM r4p0 hardware support.
 *
 */

#include <linux/bitfield.h>
#include <linux/iopoll.h>

#include "camsys.h"
#include "dcam-regs-ums512.h"

#define UMS512_DCAM_IRQS	(UMS512_DCAM_INT_CAP_SOF | \
				 UMS512_DCAM_INT_OVERFLOW | \
				 UMS512_DCAM_INT_CAP_LINE_ERR | \
				 UMS512_DCAM_INT_CAP_FRAME_ERR | \
				 UMS512_DCAM_INT_FULL_TX_DONE | \
				 UMS512_DCAM_INT_AEM_TX_DONE | \
				 UMS512_DCAM_INT_MMU_ERR)

#define UMS512_DCAM_CONTROL_COPY_MASK	(UMS512_DCAM_CONTROL_CAP_FORCE_COPY | \
					 UMS512_DCAM_CONTROL_CAP_AUTO_COPY | \
					 UMS512_DCAM_CONTROL_FULL_FORCE_COPY | \
					 UMS512_DCAM_CONTROL_FULL_AUTO_COPY | \
					 UMS512_DCAM_CONTROL_AEM_FORCE_COPY | \
					 UMS512_DCAM_CONTROL_AEM_AUTO_COPY)

static int ums512_dcam_get_format(u32 mbus_code, u32 *bayer, u32 *data_bits,
				  u32 *data_type)
{
	*bayer = 0;

	switch (mbus_code) {
	case MEDIA_BUS_FMT_SBGGR8_1X8:
		*data_bits = 8;
		*data_type = 0x2a;
		break;
	case MEDIA_BUS_FMT_SGBRG8_1X8:
		*bayer = 1;
		*data_bits = 8;
		*data_type = 0x2a;
		break;
	case MEDIA_BUS_FMT_SGRBG8_1X8:
		*bayer = 2;
		*data_bits = 8;
		*data_type = 0x2a;
		break;
	case MEDIA_BUS_FMT_SRGGB8_1X8:
		*bayer = 3;
		*data_bits = 8;
		*data_type = 0x2a;
		break;
	case MEDIA_BUS_FMT_SBGGR10_1X10:
		*data_bits = 10;
		*data_type = 0x2b;
		break;
	case MEDIA_BUS_FMT_SGBRG10_1X10:
		*bayer = 1;
		*data_bits = 10;
		*data_type = 0x2b;
		break;
	case MEDIA_BUS_FMT_SGRBG10_1X10:
		*bayer = 2;
		*data_bits = 10;
		*data_type = 0x2b;
		break;
	case MEDIA_BUS_FMT_SRGGB10_1X10:
		*bayer = 3;
		*data_bits = 10;
		*data_type = 0x2b;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static void ums512_dcam_set_path(struct sprd_dcam *dcam, u32 mbus_code,
				 u32 width, u32 height)
{
	u32 bayer, data_bits, data_type, val;
	int ret;

	ret = ums512_dcam_get_format(mbus_code, &bayer, &data_bits,
				     &data_type);
	if (ret) {
		dev_err(dcam->dev, "unsupported media bus code %#x\n", mbus_code);
		return;
	}

	val = UMS512_DCAM_MIPI_CAP_RAW |
	      FIELD_PREP(UMS512_DCAM_MIPI_BAYER, bayer) |
	      FIELD_PREP(UMS512_DCAM_MIPI_DATA_BITS, data_bits == 10 ? 1 : 0);
	writel(val, dcam->regs + UMS512_DCAM_MIPI_CAP_CFG);

	writel(0, dcam->regs + UMS512_DCAM_MIPI_CAP_START);
	val = FIELD_PREP(GENMASK(31, 16), height - 1) |
	      FIELD_PREP(GENMASK(15, 0), width - 1);
	writel(val, dcam->regs + UMS512_DCAM_MIPI_CAP_END);

	/* VC 0, RAW8/RAW10 data type, image mode enabled. */
	writel((data_type << 8) | 1,
	       dcam->regs + UMS512_DCAM_IMAGE_DT_VC_CONTROL);

	/* The capture node exposes packed RAW formats, not loose-word output. */
	val = readl(dcam->regs + UMS512_DCAM_FULL_CFG);
	val &= ~UMS512_DCAM_FULL_CFG_LOOSE;
	writel(val, dcam->regs + UMS512_DCAM_FULL_CFG);
}

static void ums512_dcam_config_ae(struct sprd_dcam *dcam,
				  union sprd_camsys_config_block block)
{
	struct sprd_camsys_ae_config *ae = block.ae;
	u32 val;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		val = readl(dcam->regs + UMS512_DCAM_CFG);
		val &= ~UMS512_DCAM_CFG_AEM_PATH;
		writel(val, dcam->regs + UMS512_DCAM_CFG);
		dcam->stats.blocks_enabled &= ~SPRD_CAMSYS_STATS_AE;
		return;
	}

	if (!ae->blk_num_x || !ae->blk_num_y ||
	    ae->blk_num_x > SPRD_CAMSYS_AE_MAX_BLOCKS_X ||
	    ae->blk_num_y > SPRD_CAMSYS_AE_MAX_BLOCKS_Y ||
	    !ae->blk_width || !ae->blk_height ||
	    ae->blk_width > FIELD_MAX(UMS512_DCAM_AEM_BLK_WIDTH) ||
	    ae->blk_height > FIELD_MAX(UMS512_DCAM_AEM_BLK_HEIGHT) ||
	    ae->offset_x > FIELD_MAX(UMS512_DCAM_AEM_OFFSET_X) ||
	    ae->offset_y > FIELD_MAX(UMS512_DCAM_AEM_OFFSET_Y) ||
	    ae->r_low > 0x3ff || ae->r_high > 0x3ff ||
	    ae->g_low > 0x3ff || ae->g_high > 0x3ff ||
	    ae->b_low > 0x3ff || ae->b_high > 0x3ff) {
		dev_dbg(dcam->dev, "not setting invalid AE config\n");
		return;
	}

	/* UMS512 r4p0 derives the AEM grid from the window and block size. */
	val = FIELD_PREP(UMS512_DCAM_AEM_OFFSET_X, ae->offset_x) |
	      FIELD_PREP(UMS512_DCAM_AEM_OFFSET_Y, ae->offset_y);
	writel(val, dcam->regs + UMS512_DCAM_AEM_OFFSET);

	val = FIELD_PREP(UMS512_DCAM_AEM_BLK_WIDTH, ae->blk_width) |
	      FIELD_PREP(UMS512_DCAM_AEM_BLK_HEIGHT, ae->blk_height);
	writel(val, dcam->regs + UMS512_DCAM_AEM_BLK_SIZE);

	val = FIELD_PREP(UMS512_DCAM_AEM_THR_LOW, ae->r_low) |
	      FIELD_PREP(UMS512_DCAM_AEM_THR_HIGH, ae->r_high);
	writel(val, dcam->regs + UMS512_DCAM_AEM_RED_THR);

	val = FIELD_PREP(UMS512_DCAM_AEM_THR_LOW, ae->b_low) |
	      FIELD_PREP(UMS512_DCAM_AEM_THR_HIGH, ae->b_high);
	writel(val, dcam->regs + UMS512_DCAM_AEM_BLUE_THR);

	val = FIELD_PREP(UMS512_DCAM_AEM_THR_LOW, ae->g_low) |
	      FIELD_PREP(UMS512_DCAM_AEM_THR_HIGH, ae->g_high);
	writel(val, dcam->regs + UMS512_DCAM_AEM_GREEN_THR);

	writel(UMS512_DCAM_AEM_CFG_READY_BIT,
	       dcam->regs + UMS512_DCAM_AEM_CFG_READY);
	dcam->stats.blocks_enabled |= SPRD_CAMSYS_STATS_AE;
}

static void ums512_dcam_config_blc(struct sprd_dcam *dcam,
				   union sprd_camsys_config_block block)
{
	struct sprd_camsys_blc_config *blc = block.blc;
	u32 val;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		writel(UMS512_DCAM_BLC_BYPASS_EN,
		       dcam->regs + UMS512_DCAM_BLC_BYPASS);
		return;
	}

	if (blc->r > 0x3ff || blc->b > 0x3ff ||
	    blc->gr > 0x3ff || blc->gb > 0x3ff) {
		dev_dbg(dcam->dev, "not setting invalid BLC config\n");
		return;
	}

	val = FIELD_PREP(GENMASK(9, 0), blc->r) |
	      FIELD_PREP(GENMASK(19, 10), blc->b);
	writel(val, dcam->regs + UMS512_DCAM_BLC_PARA_R_B);

	val = FIELD_PREP(GENMASK(9, 0), blc->gr) |
	      FIELD_PREP(GENMASK(19, 10), blc->gb);
	writel(val, dcam->regs + UMS512_DCAM_BLC_PARA_G);
	writel(0, dcam->regs + UMS512_DCAM_BLC_BYPASS);
}

static void ums512_dcam_config_lsc(struct sprd_dcam *dcam,
				   union sprd_camsys_config_block block)
{
	struct sprd_camsys_lsc_config *lsc = block.lsc;
	u32 __iomem *weight_addr;
	unsigned int i, num_weights;
	u32 val, grid_total;

	if (block.header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
		writel(UMS512_DCAM_AEM_BYPASS,
		       dcam->regs + UMS512_DCAM_AEM_PARA);
		return;
	}

	if (!lsc->blk_num_x || !lsc->blk_num_y || !lsc->blk_width) {
		dev_dbg(dcam->dev, "not setting invalid LSC config\n");
		return;
	}

	grid_total = lsc->blk_num_x * lsc->blk_num_y;
	if (grid_total > FIELD_MAX(UMS512_DCAM_LENS_GRID_TOTAL) ||
	    lsc->blk_width > FIELD_MAX(UMS512_DCAM_LENS_GRID_WIDTH)) {
		dev_dbg(dcam->dev, "LSC grid exceeds UMS512 r4p0 limits\n");
		return;
	}

	num_weights = (lsc->blk_width / 2) + 1;
	if (num_weights > SPRD_CAMSYS_LSC_MAX_WEIGHTS) {
		dev_dbg(dcam->dev, "LSC weight table exceeds buffer\n");
		return;
	}

	weight_addr = dcam->regs + UMS512_DCAM_AEM_WEIGHT_TABLE;
	for (i = 0; i < num_weights; i++) {
		val = lsc->weights[i][0] | (u32)lsc->weights[i][1] << 16;
		writel(val, weight_addr++);
		writel(lsc->weights[i][2], weight_addr++);
	}

	val = UMS512_DCAM_LENS_GRID_ENABLE |
	      FIELD_PREP(UMS512_DCAM_LENS_GRID_TOTAL, grid_total) |
	      FIELD_PREP(UMS512_DCAM_LENS_GRID_NUM_Y, lsc->blk_num_y) |
	      FIELD_PREP(UMS512_DCAM_LENS_GRID_NUM_X, lsc->blk_num_x);
	writel(val, dcam->regs + UMS512_DCAM_LENS_GRID_NUMBER);
	writel(FIELD_PREP(UMS512_DCAM_LENS_GRID_WIDTH, lsc->blk_width),
	       dcam->regs + UMS512_DCAM_LENS_GRID_SIZE);
	writel(0, dcam->regs + UMS512_DCAM_AEM_PARA);
}

static void ums512_dcam_set_lsc_buf(struct sprd_dcam *dcam,
				    struct sprd_lsc_buffer *buf)
{
	if (!buf)
		return;

	/* The r4p0 coefficient loader reads the table through the DCAM IOMMU. */
	writel(UMS512_DCAM_APB_SRAM_ENABLE,
	       dcam->regs + UMS512_DCAM_APB_SRAM_CTRL);
	writel(lower_32_bits(buf->addr),
	       dcam->regs + UMS512_DCAM_LENS_BASE_RADDR);
	writel(UMS512_DCAM_LENS_LOAD_EN,
	       dcam->regs + UMS512_DCAM_LENS_LOAD_ENABLE);
}

static void ums512_dcam_set_capture_buf(struct sprd_dcam *dcam,
					struct sprd_capture_buffer *buf)
{
	u32 val;

	val = readl(dcam->regs + UMS512_DCAM_CFG);
	if (buf) {
		writel(lower_32_bits(buf->addr),
		       dcam->regs + UMS512_DCAM_FULL_BASE_WADDR);
		val |= UMS512_DCAM_CFG_FULL_PATH;
	} else {
		val &= ~UMS512_DCAM_CFG_FULL_PATH;
	}
	writel(val, dcam->regs + UMS512_DCAM_CFG);
}

static void ums512_dcam_set_stats_buf(struct sprd_dcam *dcam,
				      struct sprd_stats_buffer *buf)
{
	u32 val;

	val = readl(dcam->regs + UMS512_DCAM_CFG);
	if (buf && (dcam->stats.blocks_enabled & SPRD_CAMSYS_STATS_AE)) {
		writel(lower_32_bits(buf->ae_addr),
		       dcam->regs + UMS512_DCAM_AEM_BASE_WADDR);
		writel(UMS512_DCAM_AEM_CFG_READY_BIT,
		       dcam->regs + UMS512_DCAM_AEM_CFG_READY);
		val |= UMS512_DCAM_CFG_AEM_PATH;
	} else {
		val &= ~UMS512_DCAM_CFG_AEM_PATH;
	}
	writel(val, dcam->regs + UMS512_DCAM_CFG);
}

static void ums512_dcam_start(struct sprd_dcam *dcam)
{
	u32 val, copy_mask;

	writel(UMS512_DCAM_APB_SRAM_ENABLE,
	       dcam->regs + UMS512_DCAM_APB_SRAM_CTRL);
	writel(UMS512_DCAM_IRQS, dcam->regs + UMS512_DCAM_INT_EN);

	copy_mask = UMS512_DCAM_CONTROL_CAP_FORCE_COPY |
		    UMS512_DCAM_CONTROL_FULL_FORCE_COPY;
	if (dcam->stats.blocks_enabled & SPRD_CAMSYS_STATS_AE)
		copy_mask |= UMS512_DCAM_CONTROL_AEM_FORCE_COPY;

	val = readl(dcam->regs + UMS512_DCAM_CONTROL);
	val &= ~UMS512_DCAM_CONTROL_COPY_MASK;
	val |= copy_mask;
	writel(val, dcam->regs + UMS512_DCAM_CONTROL);

	val |= UMS512_DCAM_CONTROL_CAP_EN;
	writel(val, dcam->regs + UMS512_DCAM_CONTROL);
}

static void ums512_dcam_stop(struct sprd_dcam *dcam)
{
	u32 val, stop_mask;
	int ret;

	writel(0, dcam->regs + UMS512_DCAM_INT_EN);
	val = readl(dcam->regs + UMS512_DCAM_CONTROL);
	val &= ~(UMS512_DCAM_CONTROL_CAP_EN | UMS512_DCAM_CONTROL_COPY_MASK);
	writel(val, dcam->regs + UMS512_DCAM_CONTROL);

	stop_mask = readl(dcam->regs + UMS512_DCAM_CFG) &
		    (UMS512_DCAM_CFG_FULL_PATH | UMS512_DCAM_CFG_AEM_PATH);
	if (stop_mask) {
		writel(stop_mask, dcam->regs + UMS512_DCAM_PATH_STOP);
		val = readl(dcam->regs + UMS512_DCAM_CFG) & ~stop_mask;
		writel(val, dcam->regs + UMS512_DCAM_CFG);
	}

	ret = readl_poll_timeout(dcam->regs + UMS512_DCAM_PATH_BUSY, val,
				 !(val & stop_mask), 500, 2000000);
	if (ret)
		dev_warn(dcam->dev, "dcam%d stop timeout: %#x\n",
			 dcam->index, val);
}

static void ums512_dcam_check_lsc_loaded(struct sprd_dcam *dcam)
{
	u32 val;

	val = readl(dcam->regs + UMS512_DCAM_LENS_LOAD_DONE);
	if (!(val & UMS512_DCAM_LENS_LOAD_DONE_BIT))
		return;

	writel(UMS512_DCAM_LENS_LOAD_DONE_ACK,
	       dcam->regs + UMS512_DCAM_AEM_SKIP_NUM_CLR);
	sprd_lsc_done(&dcam->lsc, dcam->sequence);
}

static irqreturn_t ums512_dcam_handle_irq(int irq, void *irqdata)
{
	struct sprd_dcam *dcam = irqdata;
	u32 status, val, auto_copy;

	status = readl(dcam->regs + UMS512_DCAM_INT_MASK);
	if (!status)
		return IRQ_NONE;

	writel(status, dcam->regs + UMS512_DCAM_INT_CLR);

	if (status & UMS512_DCAM_INT_FULL_TX_DONE)
		sprd_capture_done(&dcam->capture, dcam->sequence - 1);

	if (status & UMS512_DCAM_INT_AEM_TX_DONE)
		sprd_stats_done(&dcam->stats, dcam->sequence - 1,
				SPRD_CAMSYS_STATS_AE);

	if (status & UMS512_DCAM_INT_CAP_SOF) {
		ums512_dcam_check_lsc_loaded(dcam);
		sprd_dcam_sof(dcam);

		auto_copy = UMS512_DCAM_CONTROL_CAP_AUTO_COPY |
			    UMS512_DCAM_CONTROL_FULL_AUTO_COPY;
		if (dcam->stats.blocks_enabled & SPRD_CAMSYS_STATS_AE)
			auto_copy |= UMS512_DCAM_CONTROL_AEM_AUTO_COPY;

		val = readl(dcam->regs + UMS512_DCAM_CONTROL);
		val &= ~UMS512_DCAM_CONTROL_COPY_MASK;
		val |= auto_copy;
		writel(val, dcam->regs + UMS512_DCAM_CONTROL);
	}

	if (status & UMS512_DCAM_INT_OVERFLOW)
		dev_err_ratelimited(dcam->dev, "dcam%d overflow\n", dcam->index);
	if (status & UMS512_DCAM_INT_CAP_LINE_ERR)
		dev_err_ratelimited(dcam->dev, "dcam%d line error\n", dcam->index);
	if (status & UMS512_DCAM_INT_CAP_FRAME_ERR)
		dev_err_ratelimited(dcam->dev, "dcam%d frame error\n", dcam->index);
	if (status & UMS512_DCAM_INT_MMU_ERR)
		dev_err_ratelimited(dcam->dev, "dcam%d MMU error\n", dcam->index);

	return IRQ_HANDLED;
}

const struct sprd_dcam_hw_ops ums512_dcam_ops = {
	.config_block = {
		[SPRD_DCAM_BLOCK_AE] = ums512_dcam_config_ae,
		[SPRD_DCAM_BLOCK_BLC] = ums512_dcam_config_blc,
		[SPRD_DCAM_BLOCK_LSC] = ums512_dcam_config_lsc,
	},
	.set_path = ums512_dcam_set_path,
	.set_lsc_buf = ums512_dcam_set_lsc_buf,
	.set_capture_buf = ums512_dcam_set_capture_buf,
	.set_stats_buf = ums512_dcam_set_stats_buf,
	.start = ums512_dcam_start,
	.stop = ums512_dcam_stop,
	.handle_irq = ums512_dcam_handle_irq,
};
