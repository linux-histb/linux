/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
#ifndef _DT_BINDINGS_PINCTRL_GOKE_GK6323V100C_H
#define _DT_BINDINGS_PINCTRL_GOKE_GK6323V100C_H

/* The eMMC driver owns the first 0x40 bytes of IOShare. */
#define GK6323_PAD(off)		((off) - 0x40)
#define GK6323_PAD_MASK		0x31f7

/* The I2C2 setup routine writes these two different pad configurations. */
#define GK6323_I2C2_PAD0	GK6323_PAD(0x5c)
#define GK6323_I2C2_PAD1	GK6323_PAD(0x60)
#define GK6323_I2C2_CFG0	0x1121
#define GK6323_I2C2_CFG1	0x2121

#define GK6323_SDIO_D1		GK6323_PAD(0x90)
#define GK6323_SDIO_D0		GK6323_PAD(0x94)
#define GK6323_SDIO_CLK		GK6323_PAD(0x98)
#define GK6323_SDIO_CMD		GK6323_PAD(0x9c)
#define GK6323_SDIO_D3		GK6323_PAD(0xa0)
#define GK6323_SDIO_D2		GK6323_PAD(0xa4)
#define GK6323_SDIO_FUNC	1

#define GK6323_SD0_D1		GK6323_PAD(0xc4)
#define GK6323_SD0_D0		GK6323_PAD(0xc8)
#define GK6323_SD0_CLK		GK6323_PAD(0xcc)
#define GK6323_SD0_CMD		GK6323_PAD(0xd0)
#define GK6323_SD0_D3		GK6323_PAD(0xd4)
#define GK6323_SD0_D2		GK6323_PAD(0xd8)
#define GK6323_SD0_FUNC		3

#define GK6323_SD0_CFG(val)	((val) | GK6323_SD0_FUNC)
#define GK6323_SDIO_CFG(val)	((val) | GK6323_SDIO_FUNC)

#endif
