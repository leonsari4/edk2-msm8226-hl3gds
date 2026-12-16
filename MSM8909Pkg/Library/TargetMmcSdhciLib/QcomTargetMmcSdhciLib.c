#include <PiDxe.h>
#include <Library/LKEnvLib.h>
#include <Library/QcomTargetMmcSdhciLib.h>
#include <Library/FrameBufferSerialPortLib.h>
#include <Library/QcomGpioTlmmLib.h>
#include <Library/QcomPm8x41Lib.h>
#include <Library/TimerLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Chipset/mmc_sdhci.h>
#include <Platform/iomap.h>
#include <Platform/irqs.h>

static uint32_t mmc_pwrctl_base[] =
	{ MSM_SDC1_BASE, MSM_SDC2_BASE };

static uint32_t mmc_sdhci_base[] =
	{ MSM_SDC1_SDHCI_BASE, MSM_SDC2_SDHCI_BASE };

static uint32_t  mmc_sdc_pwrctl_irq[] =
	{ SDCC1_PWRCTL_IRQ, SDCC2_PWRCTL_IRQ };

/*
 * SM-N7502 (hl3gds) SD card slot, from the stock device tree
 * (sdhci@f98a4900, SDC2):
 *   cd-gpios = <&msmgpio 38 ACTIVE_LOW>: card present when GPIO 38 reads 0
 *   vdd-supply    = 8226_l18, 2.95 V (card power)
 *   vdd-io-supply = 8226_l21, 2.95 V for 3.3 V signalling
 * Both LDOs feed only the SD slot (and the unused TPIU debug port).  They
 * belong to the RPM, and nothing switches them on before Android does, so
 * try it here directly over SPMI (PM8226 SID 1, LDOn at 0x4000 +
 * (n - 1) * 0x100, stock DT pm8226@1 regulator@5100 / @5400).
 * Register layout from qpnp-regulator.c of the hl3gds kernel.
 */
#define SD_CD_GPIO            38

#define PM8226_L18            0x15100
#define PM8226_L21            0x15400

#define LDO_REG_TYPE          0x04
#define LDO_REG_SUBTYPE       0x05
#define LDO_REG_STATUS        0x08
#define LDO_REG_RANGE         0x40
#define LDO_REG_VSET          0x41
#define LDO_REG_MODE          0x45
#define   LDO_MODE_HPM        0x80
#define LDO_REG_ENABLE        0x46
#define   LDO_ENABLE_BIT      0x80

#define QPNP_TYPE_LDO         0x04
#define QPNP_SUBTYPE_P50      0x08   /* P50 .. P1200 = PMOS LDOs */
#define QPNP_SUBTYPE_P1200    0x0C
/* pldo_ranges[]: range 3 = 1.5 V + n * 25 mV */
#define PLDO_RANGE_MID        3
#define PLDO_VSET_2V95        ((2950000 - 1500000) / 25000)

STATIC VOID SdLdoOn(CONST CHAR8 *Name, UINT32 Base)
{
  UINT8 Type = gPm8x41->pm8x41_reg_read(Base + LDO_REG_TYPE);
  UINT8 Sub  = gPm8x41->pm8x41_reg_read(Base + LDO_REG_SUBTYPE);
  UINT8 Rng  = gPm8x41->pm8x41_reg_read(Base + LDO_REG_RANGE);
  UINT8 Set  = gPm8x41->pm8x41_reg_read(Base + LDO_REG_VSET);
  UINT8 Mode = gPm8x41->pm8x41_reg_read(Base + LDO_REG_MODE);
  UINT8 En   = gPm8x41->pm8x41_reg_read(Base + LDO_REG_ENABLE);

  DEBUG((EFI_D_INFO, "SD: %a type %02x/%02x range %u vset %u mode %02x enable %02x\n",
         Name, Type, Sub, Rng, Set, Mode, En));

  if (Type != QPNP_TYPE_LDO || Sub < QPNP_SUBTYPE_P50 || Sub > QPNP_SUBTYPE_P1200) {
    DEBUG((EFI_D_ERROR, "SD: %a is not a PMOS LDO, left alone\n", Name));
    return;
  }

  if (Rng != PLDO_RANGE_MID || Set != PLDO_VSET_2V95) {
    /* range first: the new range is latched by the VSET write */
    gPm8x41->pm8x41_reg_write(Base + LDO_REG_RANGE, PLDO_RANGE_MID);
    gPm8x41->pm8x41_reg_write(Base + LDO_REG_VSET, PLDO_VSET_2V95);
  }
  if (!(Mode & LDO_MODE_HPM)) {
    gPm8x41->pm8x41_reg_write(Base + LDO_REG_MODE, Mode | LDO_MODE_HPM);
  }
  if (!(En & LDO_ENABLE_BIT)) {
    gPm8x41->pm8x41_reg_write(Base + LDO_REG_ENABLE, En | LDO_ENABLE_BIT);
  }
  MicroSecondDelay(1000);

  Rng = gPm8x41->pm8x41_reg_read(Base + LDO_REG_RANGE);
  Set = gPm8x41->pm8x41_reg_read(Base + LDO_REG_VSET);
  En  = gPm8x41->pm8x41_reg_read(Base + LDO_REG_ENABLE);
  DEBUG((EFI_D_ERROR, "SD: %a now range %u vset %u enable %02x status %02x%a\n",
         Name, Rng, Set, En, gPm8x41->pm8x41_reg_read(Base + LDO_REG_STATUS),
         (En & LDO_ENABLE_BIT) ? " (on, 2.95 V)" : " (write refused)"));
}

/* TRUE (and the slot powered) if a card is inserted */
STATIC BOOLEAN SdSlotPowerOn(VOID)
{
  BOOLEAN Present;

  /* Card detect: plain input with pull-up, card pulls it low */
  gGpioTlmm->SetFunction(SD_CD_GPIO, 0);
  gGpioTlmm->SetPull(SD_CD_GPIO, GPIO_PULL_UP);
  gGpioTlmm->DirectionInput(SD_CD_GPIO);
  MicroSecondDelay(100);
  Present = (BOOLEAN)(gGpioTlmm->Get(SD_CD_GPIO) == 0);
  DEBUG((EFI_D_ERROR, "SD: card detect GPIO %u = %u: %a\n", SD_CD_GPIO,
         (UINT32)!Present, Present ? "card inserted" : "no card"));
  if (!Present) {
    /* no hot plug in UEFI: an empty slot stays off */
    return FALSE;
  }

  /* Card power before I/O power, then let the card come up */
  SdLdoOn("L18 vdd", PM8226_L18);
  SdLdoOn("L21 vdd-io", PM8226_L21);
  MicroSecondDelay(10000);
  return TRUE;
}

VOID LibQcomTargetMmcSdhciInit(INIT_SLOT_CB InitSlot)
{
    uint32_t reg = 0;
    uint8_t clk;
    uint8_t cmd;
    uint8_t dat;
    struct mmc_config_data config = {0};
    struct mmc_device *Card;

  /* Try slot 1 */
  config.bus_width     = DATA_BUS_WIDTH_8BIT;
  config.max_clk_rate  = MMC_CLK_200MHZ;
  config.slot          = 1;
  config.sdhc_base     = mmc_sdhci_base[config.slot - 1];
  config.pwrctl_base   = mmc_pwrctl_base[config.slot - 1];
  config.pwr_irq       = mmc_sdc_pwrctl_irq[config.slot - 1];
  config.hs200_support = 1;
  config.hs400_support = 0;
  clk = TLMM_CUR_VAL_16MA;
  cmd = TLMM_CUR_VAL_10MA;
  dat = TLMM_CUR_VAL_6MA;
  reg = SDC1_HDRV_PULL_CTL;
  /* Drive strength configs for sdc pins */
  struct tlmm_cfgs sdc1_hdrv_cfg[] = {
      {SDC1_CLK_HDRV_CTL_OFF, clk, TLMM_HDRV_MASK, reg},
      {SDC1_CMD_HDRV_CTL_OFF, cmd, TLMM_HDRV_MASK, reg},
      {SDC1_DATA_HDRV_CTL_OFF, dat, TLMM_HDRV_MASK, reg},
  };
  /* Pull configs for sdc pins */
  struct tlmm_cfgs sdc1_pull_cfg[] = {
      {SDC1_CLK_PULL_CTL_OFF, TLMM_NO_PULL, TLMM_PULL_MASK, reg},
      {SDC1_CMD_PULL_CTL_OFF, TLMM_PULL_UP, TLMM_PULL_MASK, reg},
      {SDC1_DATA_PULL_CTL_OFF, TLMM_PULL_UP, TLMM_PULL_MASK, reg},
  };
  struct tlmm_cfgs sdc1_rclk_cfg[] = {
      {SDC1_RCLK_PULL_CTL_OFF, TLMM_PULL_DOWN, TLMM_PULL_MASK, reg},
  };
  /* Set the drive strength & pull control values */
  gGpioTlmm->tlmm_set_hdrive_ctrl(sdc1_hdrv_cfg, ARRAY_SIZE(sdc1_hdrv_cfg));
  gGpioTlmm->tlmm_set_pull_ctrl(sdc1_pull_cfg, ARRAY_SIZE(sdc1_pull_cfg));
  gGpioTlmm->tlmm_set_pull_ctrl(sdc1_rclk_cfg, ARRAY_SIZE(sdc1_rclk_cfg));

  if (InitSlot(&config) == NULL) {
    DEBUG((DEBUG_ERROR, "Can't initialize mmc slot %u\n", config.slot));
  }

  DEBUG((EFI_D_LOAD, "Initializing mmc_slot %u\n", 2));
  config.bus_width     = DATA_BUS_WIDTH_4BIT;
  config.max_clk_rate  = MMC_CLK_200MHZ;
  config.slot          = 2;
  config.sdhc_base     = mmc_sdhci_base[config.slot - 1];
  config.pwrctl_base   = mmc_pwrctl_base[config.slot - 1];
  config.pwr_irq       = mmc_sdc_pwrctl_irq[config.slot - 1];
  config.hs200_support = 1;
  config.hs400_support = 0;

  /* stock DT qcom,pad-drv-on = <4 4 4>: 10 mA on clk, cmd and data */
  clk = TLMM_CUR_VAL_10MA;
  cmd = TLMM_CUR_VAL_10MA;
  dat = TLMM_CUR_VAL_10MA;
  reg = SDC2_HDRV_PULL_CTL;

  struct tlmm_cfgs sdc2_hdrv_cfg[] = {
      {SDC1_CLK_HDRV_CTL_OFF, clk, TLMM_HDRV_MASK, reg},
      {SDC1_CMD_HDRV_CTL_OFF, cmd, TLMM_HDRV_MASK, reg},
      {SDC1_DATA_HDRV_CTL_OFF, dat, TLMM_HDRV_MASK, reg},
  };

  struct tlmm_cfgs sdc2_pull_cfg[] = {
      {SDC1_CLK_PULL_CTL_OFF, TLMM_NO_PULL, TLMM_PULL_MASK, reg},
      {SDC1_CMD_PULL_CTL_OFF, TLMM_PULL_UP, TLMM_PULL_MASK, reg},
      {SDC1_DATA_PULL_CTL_OFF, TLMM_PULL_UP, TLMM_PULL_MASK, reg},
  };


  /* Set the drive strength & pull control values */
  gGpioTlmm->tlmm_set_hdrive_ctrl(sdc2_hdrv_cfg, ARRAY_SIZE(sdc2_hdrv_cfg));
  gGpioTlmm->tlmm_set_pull_ctrl(sdc2_pull_cfg, ARRAY_SIZE(sdc2_pull_cfg));

    // Init SD card slot (only with a card in it)
    if (!SdSlotPowerOn()) {
        DEBUG((DEBUG_ERROR, FBCON_STATUS_ONLY (FBCON_ROW_SD) "SD card: none inserted (insert it before power-on)\n"));
        return;
    }
    Card = InitSlot(&config);
    if (Card == NULL) {
        DEBUG((DEBUG_ERROR, FBCON_STATUS_WARN (FBCON_ROW_SD) "SD card: inserted, but it does not answer\n"));
    } else {
        DEBUG((DEBUG_ERROR, FBCON_STATUS (FBCON_ROW_SD) "SD card: ready, %u MiB\n",
               (UINT32)(Card->card.capacity >> 20)));
    }
}
