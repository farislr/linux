/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Qualcomm CAMSS - frame-synchronised flash LED pulses (IR illuminator)
 */
#ifndef QC_MSM_CAMSS_FLASH_H
#define QC_MSM_CAMSS_FLASH_H

#include <linux/err.h>

struct device;
struct fwnode_handle;
struct camss_flash;

#if IS_REACHABLE(CONFIG_LEDS_CLASS_FLASH)
/* Returns NULL when the sensor has no "flash-leds" reference. */
struct camss_flash *camss_flash_alloc(struct device *dev, struct fwnode_handle *sensor);
int camss_flash_start(struct camss_flash *flash);
void camss_flash_stop(struct camss_flash *flash);
/* Hard IRQ context: start of frame on the stream the flash belongs to. */
void camss_flash_sof(struct camss_flash *flash);
#else
static inline struct camss_flash *camss_flash_alloc(struct device *dev,
						    struct fwnode_handle *sensor)
{
	return NULL;
}

static inline int camss_flash_start(struct camss_flash *flash)
{
	return 0;
}

static inline void camss_flash_stop(struct camss_flash *flash) {}
static inline void camss_flash_sof(struct camss_flash *flash) {}
#endif

#endif /* QC_MSM_CAMSS_FLASH_H */
