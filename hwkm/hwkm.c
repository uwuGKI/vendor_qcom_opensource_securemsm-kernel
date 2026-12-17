// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * Copyright (c) 2026 Aston kernel contributors.
 *
 * Legacy HWKM library. The caller owns the supplied ICE mappings and power.
 */

#include <linux/delay.h>
#include <linux/hwkm.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/tme_hwkm_master.h>

#include "hwkmregs.h"

#define ICE_REGS_CONTROL 0x0000
#define ICE_SLAVE_TPKEY_VAL 0x18c
#define HWKM_MAX_RETRIES 1000
#define HWKM_BBAC_COUNT 5
#define HWKM_BIST_MASK (BIT(BIST_DONE) | BIT(CRYPTO_LIB_BIST_DONE) | \
			BIT(BOOT_CMD_LIST1_DONE) | BIT(BOOT_CMD_LIST0_DONE) | BIT(KT_CLEAR_DONE))

static DEFINE_MUTEX(hwkm_lock);

static int hwkm_broadcast(void)
{
	struct tme_ext_err_info error = { };
	int ret, retry;

	for (retry = 0; ; retry++) {
		ret = (int)tme_hwkm_master_broadcast_transportkey(&error);
		if ((ret != -ENODEV && ret != -EAGAIN) || retry == HWKM_MAX_RETRIES)
			break;
		usleep_range(8000, 12000);
	}
	if (ret)
		pr_err("hwkm: TPKEY broadcast error %d, TME %u seq %u policy %u/%u\n",
		       ret, error.tme_err_status, error.seq_err_status,
		       error.seq_kp_err_status0, error.seq_kp_err_status1);
	return ret;
}

int qti_hwkm_handle_cmd(struct hwkm_cmd *cmd, struct hwkm_rsp *rsp)
{
	int ret;

	if (!cmd || cmd->op != SET_TPKEY || cmd->dest != KM_MASTER)
		return -EINVAL;
	mutex_lock(&hwkm_lock);
	ret = hwkm_broadcast();
	mutex_unlock(&hwkm_lock);
	return ret;
}
EXPORT_SYMBOL(qti_hwkm_handle_cmd);

bool qti_hwkm_init_required(const struct ice_mmio_data *mmio_data)
{
	if (!mmio_data || !mmio_data->ice_base_mmio || !mmio_data->ice_hwkm_mmio)
		return true;
	return readl_relaxed(mmio_data->ice_base_mmio + ICE_REGS_CONTROL) & BIT(0);
}
EXPORT_SYMBOL(qti_hwkm_init_required);

int qti_hwkm_init(const struct ice_mmio_data *mmio_data)
{
	u32 saved_bbac[HWKM_BBAC_COUNT];
	u32 control, km_control, receive_control, status;
	void __iomem *ice, *hwkm;
	int ret, i;

	if (!mmio_data || !mmio_data->ice_base_mmio || !mmio_data->ice_hwkm_mmio)
		return -EINVAL;
	ice = mmio_data->ice_base_mmio;
	hwkm = mmio_data->ice_hwkm_mmio;
	mutex_lock(&hwkm_lock);
	control = readl_relaxed(ice + ICE_REGS_CONTROL);
	writel_relaxed(control & ~BIT(0), ice + ICE_REGS_CONTROL);
	wmb();
	status = readl_relaxed(hwkm + QTI_HWKM_ICE_RG_TZ_KM_STATUS);
	if ((status & HWKM_BIST_MASK) != HWKM_BIST_MASK) {
		ret = -EINVAL;
		goto restore_control;
	}
	km_control = readl_relaxed(hwkm + QTI_HWKM_ICE_RG_TZ_KM_CTL);
	receive_control = readl_relaxed(hwkm + QTI_HWKM_ICE_RG_TZ_TPKEY_RECEIVE_CTL);
	for (i = 0; i < HWKM_BBAC_COUNT; i++)
		saved_bbac[i] = readl_relaxed(hwkm + QTI_HWKM_ICE_RG_BANK0_AC_BANKN_BBAC_0 + i * 4);
	writel_relaxed(km_control & ~BIT(CRC_CHECK_EN), hwkm + QTI_HWKM_ICE_RG_TZ_KM_CTL);
	wmb();
	for (i = 0; i < HWKM_BBAC_COUNT; i++)
		writel_relaxed(U32_MAX, hwkm + QTI_HWKM_ICE_RG_BANK0_AC_BANKN_BBAC_0 + i * 4);
	wmb();
	/* This status register is write-one-to-clear. */
	writel_relaxed(BIT(RSP_FIFO_FULL), hwkm + QTI_HWKM_ICE_RG_BANK0_BANKN_IRQ_STATUS);
	wmb();
	writel_relaxed(receive_control & ~BIT(TPKEY_EN), hwkm + QTI_HWKM_ICE_RG_TZ_TPKEY_RECEIVE_CTL);
	wmb();
	writel_relaxed(ICE_SLAVE_TPKEY_VAL, hwkm + QTI_HWKM_ICE_RG_TZ_TPKEY_RECEIVE_CTL);
	wmb();
	ret = hwkm_broadcast();
	status = readl_relaxed(hwkm + QTI_HWKM_ICE_RG_TZ_TPKEY_RECEIVE_CTL);
	writel_relaxed(status & ~BIT(TPKEY_EN), hwkm + QTI_HWKM_ICE_RG_TZ_TPKEY_RECEIVE_CTL);
	wmb();
	if (!ret) {
		status = readl_relaxed(hwkm + QTI_HWKM_ICE_RG_TZ_TPKEY_RECEIVE_STATUS);
		pr_debug("hwkm: TPKEY receive status %#x\n", status);
		goto out;
	}
	/* Keep TPKEY reception disabled after failure while restoring access. */
	writel_relaxed(receive_control & ~BIT(TPKEY_EN), hwkm + QTI_HWKM_ICE_RG_TZ_TPKEY_RECEIVE_CTL);
	for (i = 0; i < HWKM_BBAC_COUNT; i++)
		writel_relaxed(saved_bbac[i], hwkm + QTI_HWKM_ICE_RG_BANK0_AC_BANKN_BBAC_0 + i * 4);
	writel_relaxed(km_control, hwkm + QTI_HWKM_ICE_RG_TZ_KM_CTL);
restore_control:
	writel_relaxed(control, ice + ICE_REGS_CONTROL);
	wmb();
out:
	mutex_unlock(&hwkm_lock);
	return ret;
}
EXPORT_SYMBOL(qti_hwkm_init);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("QTI Hardware Key Manager compatibility library");
