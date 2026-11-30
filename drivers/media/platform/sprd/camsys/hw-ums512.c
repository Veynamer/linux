// SPDX-License-Identifier: GPL-2.0-only
/*
 * Unisoc UMS512 camera subsystem hardware support
 *
 * The UMS512 CSI mux is different from the UMS9230 mux.  CSI0 and CSI1
 * use two three-bit selectors in MM_AHB_MIPI_CSI_SEL_CTRL, while CSI2
 * uses one selector.  The PHY power controls are in the G10 analog PHY.
 */

#include <linux/bits.h>
#include <linux/regmap.h>

#include "camsys.h"

#define UMS512_MM_AHB_MIPI_CSI_SEL_CTRL		0x0030

#define UMS512_ANLG_PHY_2P2_CTRL			0x0038
#define UMS512_ANLG_PHY_2P2_MODE			BIT(4)
#define UMS512_ANLG_PHY_COMBO_BIST_TEST		0x00b4
#define UMS512_ANLG_PHY_2LANE_BIST_TEST		0x0014

#define UMS512_PHY_CSI0_SHUTDOWNZ			BIT(26)
#define UMS512_PHY_CSI1_SHUTDOWNZ			BIT(24)
#define UMS512_PHY_CSI2_SHUTDOWNZ			BIT(26)

static u32 ums512_csi_selector(const struct sprd_csi *csi)
{
	/* Values are from the SharkL5 Pro UMS512 CSI r3p0 driver. */
	if (csi->index == 2) {
		switch (csi->phy_id) {
		case CAMSYS_CSI_M:
		case CAMSYS_CSI_S:
		case CAMSYS_CSI_RO_M:
		case CAMSYS_CSI_RO_S:
			return 4; /* standalone 2-lane PHY */
		default:
			return 0;
		}
	}

	switch (csi->phy_id) {
	case CAMSYS_CSI_4LANE:
		return 0x12; /* combo 4-lane PHY */
	case CAMSYS_CSI_M_S:
	case CAMSYS_CSI_RO_M_S:
		return 0x01; /* 2P2 PHY in 4-lane mode */
	case CAMSYS_CSI_M:
	case CAMSYS_CSI_RO_M:
		return 0x21; /* 2P2 main, 2-lane mode */
	case CAMSYS_CSI_S:
	case CAMSYS_CSI_RO_S:
		return 0x20; /* 2P2 secondary, 2-lane mode */
	default:
		return 0;
	}
}

static void ums512_csi_power_phy(struct sprd_csi *csi, int enable)
{
	u32 mask, reg;

	switch (csi->index) {
	case 0:
		reg = UMS512_ANLG_PHY_COMBO_BIST_TEST;
		mask = UMS512_PHY_CSI0_SHUTDOWNZ;
		break;
	case 1:
		reg = UMS512_ANLG_PHY_COMBO_BIST_TEST;
		mask = UMS512_PHY_CSI1_SHUTDOWNZ;
		break;
	case 2:
		reg = UMS512_ANLG_PHY_2LANE_BIST_TEST;
		mask = UMS512_PHY_CSI2_SHUTDOWNZ;
		break;
	default:
		return;
	}

	/* Match the UMS512 BSP: assert SHUTDOWNZ while the CSI PHY is active. */
	regmap_assign_bits(csi->camsys->anlg_phy_regs, reg, mask, enable);
}

static void ums512_csi_setup_phy(struct sprd_csi *csi, int enable)
{
	u32 selector = ums512_csi_selector(csi);
	u32 shift, mask;

	if (csi->index == 2)
		shift = 12;
	else
		shift = csi->index * 6;

	mask = GENMASK(shift + 5, shift);
	if (csi->index == 2)
		mask = GENMASK(14, 12);

	if (enable) {
		if (csi->phy_id == CAMSYS_CSI_M_S ||
		    csi->phy_id == CAMSYS_CSI_RO_M_S)
			regmap_set_bits(csi->camsys->anlg_phy_regs,
					UMS512_ANLG_PHY_2P2_CTRL,
					UMS512_ANLG_PHY_2P2_MODE);
		else if (csi->phy_id == CAMSYS_CSI_M ||
			 csi->phy_id == CAMSYS_CSI_S ||
			 csi->phy_id == CAMSYS_CSI_RO_M ||
			 csi->phy_id == CAMSYS_CSI_RO_S)
			regmap_clear_bits(csi->camsys->anlg_phy_regs,
					  UMS512_ANLG_PHY_2P2_CTRL,
					  UMS512_ANLG_PHY_2P2_MODE);
	}

	regmap_update_bits(csi->camsys->cam_ahb_regs,
			   UMS512_MM_AHB_MIPI_CSI_SEL_CTRL, mask,
			   enable ? selector << shift : 0);
}

static void ums512_csi_connect_dcam(struct sprd_csi *csi, int enable)
{
	/* UMS512 has a fixed CSI-to-DCAM path; there is no UMS9230-style
	 * per-DCAM selector to program here. */
}

static const struct sprd_csi_hw_ops ums512_csi_ops = {
	.power_phy = ums512_csi_power_phy,
	.setup_phy = ums512_csi_setup_phy,
	.connect_dcam = ums512_csi_connect_dcam,
};

static const struct sprd_camsys_fmt_config ums512_camsys_formats[] = {
	SPRD_CAMSYS_FMT(SBGGR8_1X8, SBGGR8, 1, 8),
	SPRD_CAMSYS_FMT(SGBRG8_1X8, SGBRG8, 1, 8),
	SPRD_CAMSYS_FMT(SGRBG8_1X8, SGRBG8, 1, 8),
	SPRD_CAMSYS_FMT(SRGGB8_1X8, SRGGB8, 1, 8),
	SPRD_CAMSYS_FMT(SBGGR10_1X10, SBGGR10P, 4, 10),
	SPRD_CAMSYS_FMT(SGBRG10_1X10, SGBRG10P, 4, 10),
	SPRD_CAMSYS_FMT(SGRBG10_1X10, SGRBG10P, 4, 10),
	SPRD_CAMSYS_FMT(SRGGB10_1X10, SRGGB10P, 4, 10),
};

const struct sprd_camsys_hardware ums512_camsys_info = {
	.csi_ops = &ums512_csi_ops,
	.dcam_ops = &ums512_dcam_ops,
	.csi_to_dcam_fixed = true,
	.max_width = 4224,
	.max_height = 3136,
	.formats = ums512_camsys_formats,
	.num_formats = ARRAY_SIZE(ums512_camsys_formats),
};
