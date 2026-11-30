// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2024 Otto Pflüger
 */

#include <linux/delay.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/remoteproc.h>
#include <linux/reset.h>

#include "sprd_common.h"

struct sprd_pmsys_info {
	u32 corereset_reg;
	u32 corereset_mask;
	u32 sysreset_mask;
	u32 sleep_reg;
	u32 force_deepsleep_mask;
};

struct sprd_pmsys {
	struct device *dev;
	struct sprd_sipc_subdev sipc;
	struct reset_control *reset;
	struct regmap *aon_apb_regs;
	struct regmap *pmu_apb_regs;
	const struct sprd_pmsys_info *info;
	phys_addr_t mem_base;
	size_t mem_size;
	const char *sys_fw_name;
	void *bootmem;
	size_t bootmem_size;
};

static int sprd_pmsys_load(struct rproc *rproc, const struct firmware *fw)
{
	struct sprd_pmsys *p = rproc->priv;
	int ret = 0;
	void *mem;

	if (fw->size > p->bootmem_size) {
		dev_err(p->dev, "bootcode firmware too large\n");
		return -ENOMEM;
	}

	memcpy_toio(p->bootmem, fw->data, fw->size);

	mem = memremap(p->mem_base, p->mem_size, MEMREMAP_WC);
	if (!mem) {
		dev_err(p->dev, "failed to map memory region\n");
		return -EBUSY;
	}

	ret = request_firmware(&fw, p->sys_fw_name, p->dev);
	if (ret)
		goto out_unmap;

	if (fw->size > p->mem_size) {
		dev_err(p->dev, "pmsys firmware too large\n");
		ret = -ENOMEM;
		goto out_release;
	}

	memcpy(mem, fw->data, fw->size);

out_release:
	release_firmware(fw);
out_unmap:
	memunmap(mem);
	return ret;
}

static int sprd_pmsys_start(struct rproc *rproc)
{
	struct sprd_pmsys *p = rproc->priv;
	unsigned int val = 0;
	int ret;

	if (p->info->sysreset_mask) {
		ret = regmap_set_bits(p->aon_apb_regs, p->info->corereset_reg,
				      p->info->corereset_mask);
		if (ret)
			return ret;

		msleep(50);
	}

	ret = reset_control_deassert(p->reset);
	if (ret < 0)
		goto assert_core_reset;

	if (p->info->force_deepsleep_mask) {
		ret = regmap_clear_bits(p->pmu_apb_regs, p->info->sleep_reg,
					p->info->force_deepsleep_mask);
		if (ret)
			goto assert_core_reset;
	}

	if (p->info->sysreset_mask) {
		ret = regmap_clear_bits(p->aon_apb_regs,
					p->info->corereset_reg,
					p->info->sysreset_mask);
		if (ret)
			goto assert_core_reset;

		msleep(50);
	}

	ret = regmap_clear_bits(p->aon_apb_regs, p->info->corereset_reg,
				p->info->corereset_mask);
	if (ret)
		goto assert_core_reset;

	if (!p->info->sysreset_mask)
		return 0;

	ret = regmap_read_poll_timeout(p->aon_apb_regs,
				       p->info->corereset_reg, val,
				       !(val & p->info->corereset_mask),
				       1000, 50000);
	if (ret) {
		dev_err(p->dev,
			"CM4 core reset did not clear (reg 0x%x = 0x%x): %d\n",
			p->info->corereset_reg, val, ret);
		goto assert_core_reset;
	}

	return 0;

assert_core_reset:
	regmap_set_bits(p->aon_apb_regs, p->info->corereset_reg,
			p->info->corereset_mask);
	reset_control_assert(p->reset);

	return ret;
}

static int sprd_pmsys_stop(struct rproc *rproc)
{
	struct sprd_pmsys *p = rproc->priv;
	int ret, reset_ret;

	ret = regmap_set_bits(p->aon_apb_regs, p->info->corereset_reg,
			      p->info->corereset_mask);
	reset_ret = reset_control_assert(p->reset);

	return ret ?: reset_ret;
}

static const struct rproc_ops sprd_pmsys_ops = {
	.load		= sprd_pmsys_load,
	.start		= sprd_pmsys_start,
	.stop		= sprd_pmsys_stop,
};

static int sprd_pmsys_parse_memory_region(struct sprd_pmsys *p)
{
	struct device_node *np;
	struct reserved_mem *rmem;

	np = of_parse_phandle(p->dev->of_node, "memory-region", 0);
	if (!np) {
		dev_err(p->dev, "no memory region specified\n");
		return -EINVAL;
	}

	rmem = of_reserved_mem_lookup(np);
	if (!rmem) {
		of_node_put(np);
		dev_err(p->dev, "failed to look up memory region\n");
		return -EINVAL;
	}

	p->mem_base = rmem->base;
	p->mem_size = rmem->size;

	of_node_put(np);

	return 0;
}

static int sprd_pmsys_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *bootmem;
	struct sprd_pmsys *p;
	struct rproc *rproc;
	const char *fw_name;
	int ret;

	ret = of_property_read_string_index(dev->of_node, "firmware-name",
					    0, &fw_name);
	if (ret < 0) {
		dev_err(&pdev->dev, "unable to read firmware-name\n");
		return ret;
	}

	rproc = devm_rproc_alloc(dev, dev->of_node->name, &sprd_pmsys_ops,
				 fw_name, sizeof(*p));
	if (!rproc)
		return -ENOMEM;

	platform_set_drvdata(pdev, rproc);

	p = rproc->priv;
	p->dev = dev;

	ret = of_property_read_string_index(dev->of_node, "firmware-name",
					    1, &p->sys_fw_name);
	if (ret < 0) {
		dev_err(p->dev, "unable to read second firmware-name\n");
		return ret;
	}

	p->info = of_device_get_match_data(dev);
	if (!p->info)
		return -EINVAL;

	p->bootmem = devm_platform_get_and_ioremap_resource(pdev, 0, &bootmem);
	if (IS_ERR(p->bootmem))
		return PTR_ERR(p->bootmem);

	p->bootmem_size = bootmem->end - bootmem->start + 1;

	ret = sprd_pmsys_parse_memory_region(p);
	if (ret < 0)
		return ret;

	p->aon_apb_regs = syscon_regmap_lookup_by_phandle(dev->of_node, "sprd,syscon-aon-apb");
	if (IS_ERR(p->aon_apb_regs)) {
		dev_err(p->dev, "failed to get aon-apb syscon handle\n");
		return PTR_ERR(p->aon_apb_regs);
	}

	if (p->info->force_deepsleep_mask) {
		p->pmu_apb_regs = syscon_regmap_lookup_by_phandle(dev->of_node,
								  "sprd,syscon-pmu-apb");
		if (IS_ERR(p->pmu_apb_regs)) {
			dev_err(p->dev, "failed to get pmu-apb syscon handle\n");
			return PTR_ERR(p->pmu_apb_regs);
		}
	}

	p->reset = devm_reset_control_get_optional(dev, NULL);
	if (IS_ERR(p->reset))
		return dev_err_probe(dev, PTR_ERR(p->reset),
				     "failed to get pmsys reset\n");

	ret = devm_sprd_rproc_add_sipc_subdev(rproc, dev->of_node, &p->sipc);
	if (ret < 0) {
		dev_err(dev, "failed to add SIPC subdev\n");
		return ret;
	}

	ret = devm_rproc_add(dev, rproc);
	if (ret < 0) {
		dev_err(dev, "failed to add rproc\n");
		return ret;
	}

	return 0;
}

static const struct sprd_pmsys_info ums9230_pmsys_info = {
	.corereset_reg = 0x008c,
	.corereset_mask = BIT(0),
};

static const struct sprd_pmsys_info ums512_pmsys_info = {
	.corereset_reg = 0x008c,
	.corereset_mask = BIT(0),
	.sysreset_mask = BIT(4),
	.sleep_reg = 0x00cc,
	.force_deepsleep_mask = BIT(20),
};

static const struct of_device_id sprd_pmsys_of_match[] = {
	{ .compatible = "sprd,ums512-pmsys", .data = &ums512_pmsys_info },
	{ .compatible = "sprd,ums9230-pmsys", .data = &ums9230_pmsys_info },
	{ }
};
MODULE_DEVICE_TABLE(of, sprd_pmsys_of_match);

static struct platform_driver sprd_pmsys_driver = {
	.probe = sprd_pmsys_probe,
	.driver = {
		.name = "sprd-pmsys",
		.of_match_table = sprd_pmsys_of_match,
	},
};

module_platform_driver(sprd_pmsys_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Unisoc PMSYS remoteproc driver");
