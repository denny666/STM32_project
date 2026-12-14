#include "main.h"
#include "string.h"
#include "cmsis_os.h"
#include <stdio.h>
#include <stdbool.h>
#include <stdarg.h>
#include "proto_codec.h"

typedef struct {
    uint32_t count;
    uint32_t sys_tick;
} TaskData_t;
typedef enum { LED_CMD_BLINK_ON, LED_CMD_BLINK_OFF, Count_RESET} LedCmd_t;
typedef enum { FLASH_CMD_SAVE } FlashCmd_t;
typedef struct {
    char text[128];
} LogMsg_t;

/* Flash 資料區：Bank 2 Sector 7（CM7 程式在 Bank 1，不會衝突） */
#define APP_START_ADDR 0x08020000UL
#define DATA_FLASH_BANK     FLASH_BANK_2
#define DATA_FLASH_SECTOR   FLASH_SECTOR_7
#define DATA_FLASH_ADDR     0x081E0000UL
#define DATA_FLASH_SIZE     (128U * 1024U)
#define SLOT_SIZE           32U                       /* H7 一次寫 32 bytes */
#define SLOT_COUNT          (DATA_FLASH_SIZE / SLOT_SIZE)
#define ERR_PWR_VOS    1
#define ERR_CLK_OSC    2
#define ERR_CLK_BUS    3
#define ERR_CLK_USB    4

typedef struct __attribute__((aligned(32))) {
    uint32_t blink_count;
    uint32_t reserved[5];     /* 補滿 32 bytes */
} SaveData_t;

osThreadId_t cmdTaskHandle, ledTaskHandle, logTaskHandle, monitorTaskHandle,flashTaskHandle,rxParseTaskHandle;
osMessageQueueId_t cmdQueueHandle;     /* ISR -> CmdTask，傳 uint8_t */
osMessageQueueId_t ledQueueHandle;     /* CmdTask -> LedTask，傳 LedCmd_t */
osMessageQueueId_t logQueueHandle;     /* 全部 -> LogTask，傳 LogMsg_t */
osMessageQueueId_t flashQueueHandle;
osMessageQueueId_t uartRxQueueHandle;   /* ISR -> RxParseTask，傳 uint8_t */

static uint8_t uart_rx_byte;
static volatile uint32_t blink_count = 0;   /* 給 Monitor 顯示用 */
static uint32_t boot_value  = 0;
static bool     boot_loaded = false;   /* 開機是否從 Flash 載入成功 */
#ifndef HSEM_ID_0
#define HSEM_ID_0 (0U) /* HW semaphore 0*/
#endif

#if defined ( __ICCARM__ ) /*!< IAR Compiler */
#pragma location=0x30000000
ETH_DMADescTypeDef  DMARxDscrTab[ETH_RX_DESC_CNT]; /* Ethernet Rx DMA Descriptors */
#pragma location=0x30000080
ETH_DMADescTypeDef  DMATxDscrTab[ETH_TX_DESC_CNT]; /* Ethernet Tx DMA Descriptors */
#elif defined ( __CC_ARM )  /* MDK ARM Compiler */
__attribute__((at(0x30000000))) ETH_DMADescTypeDef  DMARxDscrTab[ETH_RX_DESC_CNT]; /* Ethernet Rx DMA Descriptors */
__attribute__((at(0x30000080))) ETH_DMADescTypeDef  DMATxDscrTab[ETH_TX_DESC_CNT]; /* Ethernet Tx DMA Descriptors */
#elif defined ( __GNUC__ ) /* GNU Compiler */
ETH_DMADescTypeDef DMARxDscrTab[ETH_RX_DESC_CNT] __attribute__((section(".RxDecripSection"))); /* Ethernet Rx DMA Descriptors */
ETH_DMADescTypeDef DMATxDscrTab[ETH_TX_DESC_CNT] __attribute__((section(".TxDecripSection")));   /* Ethernet Tx DMA Descriptors */
#endif

ETH_TxPacketConfig TxConfig;
ETH_HandleTypeDef heth;
UART_HandleTypeDef huart3;
PCD_HandleTypeDef hpcd_USB_OTG_FS;


void Log(const char *fmt, ...);
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ETH_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void Error_Blink(uint32_t);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);
/* ===================== Flash 函式 ===================== */
static bool Slot_IsBlank(const uint32_t *p)
{
    for (int i = 0; i < 8; i++)
        if (p[i] != 0xFFFFFFFFUL) return false;
    return true;
}

/* 開機載入：掃描所有槽位，取最後一筆有效資料 */
static uint32_t Flash_LoadBlinkCount(bool *found)
{
    const SaveData_t *base = (const SaveData_t *)DATA_FLASH_ADDR;
    uint32_t val = 0;
    *found = false;

    for (uint32_t i = 0; i < SLOT_COUNT; i++)
    {
        if (Slot_IsBlank((const uint32_t *)&base[i]))
        {
            break;      /* 後面都是空的 */
        }
        else val = base[i].blink_count;
        *found = true;
    }
    return val;
}

static HAL_StatusTypeDef Flash_EraseSector(uint32_t *err)
{
    FLASH_EraseInitTypeDef e = {0};
    e.TypeErase    = FLASH_TYPEERASE_SECTORS;
    e.Banks        = DATA_FLASH_BANK;
    e.Sector       = DATA_FLASH_SECTOR;
    e.NbSectors    = 1;
    e.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    return HAL_FLASHEx_Erase(&e, err);
}

/* 存一筆：寫入第一個空槽；沒有空槽就擦除整個 sector 再從頭寫 */
static HAL_StatusTypeDef Flash_SaveBlinkCount(uint32_t value, uint32_t *slot_used, bool *erased)
{
    static SaveData_t d;                      /* 32 bytes 對齊，不放 stack */
    const SaveData_t *base = (const SaveData_t *)DATA_FLASH_ADDR;
    uint32_t idx = SLOT_COUNT;
    uint32_t err = 0;
    HAL_StatusTypeDef st = HAL_OK;
    *erased = false;
    for (uint32_t i = 0; i < SLOT_COUNT; i++)
    {
        if (Slot_IsBlank((const uint32_t *)&base[i])) { idx = i; break; }
    }

    HAL_FLASH_Unlock();
    if (idx == SLOT_COUNT) // Flash從0x081E0000UL往下寫4096，超過4096就清空，從頭寫
    {
        st = Flash_EraseSector(&err);
        if (st != HAL_OK) { HAL_FLASH_Lock(); return st; }
        idx = 0;
        *erased = true;
    }

    d.blink_count = value;
    for (int i = 0; i < 5; i++) d.reserved[i] = 0xFFFFFFFFUL;
    st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                           DATA_FLASH_ADDR + idx * SLOT_SIZE,
                           (uint32_t)&d);
    HAL_FLASH_Lock();
    *slot_used = idx;
    return st;
}
void CmdTask_Entry(void *arg)
{
    uint8_t ch;
    HAL_UART_Receive_IT(&huart3, &uart_rx_byte, 1U);   /* 啟動接收 */

    for (;;)
    {
        if (osMessageQueueGet(cmdQueueHandle, &ch, NULL, osWaitForever) == osOK)
        {
            LedCmd_t cmd;
            if (ch == '0') { 
              cmd = LED_CMD_BLINK_OFF; 
              osMessageQueuePut(ledQueueHandle, &cmd, 0, 0); 
              Log("[Cmd] '0' -> blink OFF\r\n"); 
            }
            else if (ch == '1')      { 
              cmd = LED_CMD_BLINK_ON;  
              osMessageQueuePut(ledQueueHandle, &cmd, 0, 0); 
              Log("[Cmd] '1' -> blink ON\r\n"); }
            else if (ch == '2') { 
              cmd = Count_RESET; 
              osMessageQueuePut(ledQueueHandle, &cmd, 0, 0); 
              Log("[Cmd] '2' -> count RESET\r\n"); 
            }
            else if (ch == '3')
            {
                FlashCmd_t fc = FLASH_CMD_SAVE;
                if (osMessageQueuePut(flashQueueHandle, &fc, 0, 0) == osOK)
                    Log("[Cmd] '3' -> save blink_count to flash\r\n");
                else
                    Log("[Cmd] '3' -> flash busy\r\n");
            }
        }

    }
}

void LedTask_Entry(void *arg)
{
    bool blink = false;
    LedCmd_t cmd;

    for (;;)
    {
        // 最多等 250 ms，沒命令就timeout
        osStatus_t st = osMessageQueueGet(ledQueueHandle, &cmd, NULL, blink ? 250 : osWaitForever);

        if (st == osOK)
        {
            if(cmd == LED_CMD_BLINK_ON) blink=true;
                
            else if (cmd == LED_CMD_BLINK_OFF) {
                blink=false;
                HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
            }
            else if (cmd == Count_RESET) blink_count=0;
        }
        else if (st == osErrorTimeout && blink)
        {
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_0);
            blink_count++;
        }
    }
}

//把字串從 USART3 送到 Tera Term
void LogTask_Entry(void *arg)
{
    LogMsg_t m;
    for (;;)
    {
        if (osMessageQueueGet(logQueueHandle, &m, NULL, osWaitForever) == osOK)
        {
            HAL_UART_Transmit(&huart3, (uint8_t *)m.text, strlen(m.text), 100);
        }
    }
}

void MonitorTask_Entry(void *arg)
{
    for (;;)
    {
        osDelay(2000);
        // osKernelGetTickCount()
        Log("[Mon] blink=%lu\r\n", (unsigned long)blink_count);
    }
}
/* UART 接收完成中斷回呼（ISR）：只做輕量送 Queue 與重啟接收 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        if (cmdQueueHandle != NULL)
        {
            osMessageQueuePut(cmdQueueHandle, &uart_rx_byte, 0U, 0U);
        }
        HAL_UART_Receive_IT(&huart3, &uart_rx_byte, 1U);
    }
}

void FlashTask_Entry(void *arg)
{
    FlashCmd_t cmd;
    for (;;)
    {
        if (osMessageQueueGet(flashQueueHandle, &cmd, NULL, osWaitForever) == osOK)
        {
            if (cmd == FLASH_CMD_SAVE)
            {
                uint32_t snapshot = blink_count;   /* 取快照 */
                uint32_t slot = 0;
                bool erased = false;
                HAL_StatusTypeDef st = Flash_SaveBlinkCount(snapshot, &slot, &erased);
                if (st == HAL_OK)
                    Log("[Flash] saved blink=%lu slot=%lu%s\r\n",
                        (unsigned long)snapshot, (unsigned long)slot,
                        erased ? " (erased)" : "");
                else
                    Log("[Flash] save FAIL st=%d err=0x%lX\r\n",
                        (int)st, (unsigned long)HAL_FLASH_GetError());
            }
        }
    }
}


void Log(const char *fmt, ...)
{
    LogMsg_t m;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(m.text, sizeof(m.text), fmt, ap);
    va_end(ap);
    osMessageQueuePut(logQueueHandle, &m, 0, 0);   /* 滿了就丟掉，不阻塞 */
}


void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    HAL_PWREx_ConfigSupply(PWR_DIRECT_SMPS_SUPPLY);
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_HSI48;
    RCC_OscInitStruct.HSIState            = RCC_HSI_DIV1;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM       = 32;
    RCC_OscInitStruct.PLL.PLLN       = 75;
    RCC_OscInitStruct.PLL.PLLP       = 2;
    RCC_OscInitStruct.PLL.PLLQ       = 2;
    RCC_OscInitStruct.PLL.PLLR       = 2;
    RCC_OscInitStruct.PLL.PLLRGE     = RCC_PLL1VCIRANGE_1;
    RCC_OscInitStruct.PLL.PLLVCOSEL  = RCC_PLL1VCOMEDIUM;
    RCC_OscInitStruct.PLL.PLLFRACN   = 0;

    RCC_OscInitStruct.HSI48State     = RCC_HSI48_ON;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Blink(ERR_CLK_OSC);

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2
                              | RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;    
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;   /* 改成 PLL */
    RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;             /* 75MHz 下 APB 需 ≤ 37.5MHz */
    RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
    RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
    RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;
  
//   RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_HSI; /* SYSCLK 直接來自 HSI */
    RCC_ClkInitStruct.SYSCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK) Error_Blink(ERR_CLK_BUS);


    RCC_PeriphCLKInitTypeDef PeriphClk = {0};
    PeriphClk.PeriphClockSelection = RCC_PERIPHCLK_USB;
    PeriphClk.UsbClockSelection    = RCC_USBCLKSOURCE_HSI48;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClk) != HAL_OK) Error_Blink(ERR_CLK_USB);
    HAL_PWREx_EnableUSBVoltageDetector();
}

static void MX_ETH_Init(void)
{
  static uint8_t MACAddr[6];
  heth.Instance = ETH;
  MACAddr[0] = 0x00;
  MACAddr[1] = 0x80;
  MACAddr[2] = 0xE1;
  MACAddr[3] = 0x00;
  MACAddr[4] = 0x00;
  MACAddr[5] = 0x00;
  heth.Init.MACAddr = &MACAddr[0];
  heth.Init.MediaInterface = HAL_ETH_RMII_MODE;
  heth.Init.TxDesc = DMATxDscrTab;
  heth.Init.RxDesc = DMARxDscrTab;
  heth.Init.RxBuffLen = 1524;

  if (HAL_ETH_Init(&heth) != HAL_OK)
  {
    Error_Handler();
  }

  memset(&TxConfig, 0 , sizeof(ETH_TxPacketConfig));
  TxConfig.Attributes = ETH_TX_PACKETS_FEATURES_CSUM | ETH_TX_PACKETS_FEATURES_CRCPAD;
  TxConfig.ChecksumCtrl = ETH_CHECKSUM_IPHDR_PAYLOAD_INSERT_PHDR_CALC;
  TxConfig.CRCPadCtrl = ETH_CRC_PAD_INSERT;

}

static void MX_USART3_UART_Init(void)
{
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }

}

static void MX_USB_OTG_FS_PCD_Init(void)
{

  hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
  hpcd_USB_OTG_FS.Init.dev_endpoints = 9;
  hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_OTG_FS.Init.dma_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_OTG_FS.Init.Sof_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.battery_charging_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.vbus_sensing_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK)
  {
    Error_Handler();
  }

}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PB0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{

  if (htim->Instance == TIM6) {
    HAL_IncTick();
  }

}


static volatile uint32_t g_err_code;
static void Error_Blink(uint32_t code)
{
    __disable_irq();
    g_err_code = code;                      /* Debug 時可直接看變數 */

    /* 不依賴 MX_GPIO_Init，自己開時脈與設定 PB0（LD1 綠燈） */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin = GPIO_PIN_0;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(GPIOB, &g);

    for (;;)
    {
        for (uint32_t i = 0; i < code; i++)
        {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
            for (volatile uint32_t d = 0; d < 1500000; d++);
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
            for (volatile uint32_t d = 0; d < 1500000; d++);
        }
        for (volatile uint32_t d = 0; d < 6000000; d++);   /* 長停頓 */
    }
}

void Error_Handler(void) { Error_Blink(9); }   /* 其他地方沿用的通用錯誤 */

#ifdef  USE_FULL_ASSERT

void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

int main(void) // main1 for LED blink count cmd
{
    __disable_irq();
    SCB->VTOR = APP_START_ADDR;   /* 記得 #define APP_START_ADDR 0x08020000UL */
    __DSB(); __ISB();
    __enable_irq();
  HAL_Init();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  SystemClock_Config();
  __HAL_RCC_HSEM_CLK_ENABLE();
  HAL_HSEM_FastTake(HSEM_ID_0);
  HAL_HSEM_Release(HSEM_ID_0,0);
  MX_GPIO_Init();
  // MX_ETH_Init();
  MX_USART3_UART_Init();
  MX_USB_OTG_FS_PCD_Init();
  boot_value  = Flash_LoadBlinkCount(&boot_loaded);
  blink_count = boot_loaded ? boot_value : 0;

  osKernelInitialize();

  cmdQueueHandle = osMessageQueueNew(16, sizeof(uint8_t),   NULL);
  ledQueueHandle = osMessageQueueNew(4,  sizeof(LedCmd_t),  NULL);
  logQueueHandle = osMessageQueueNew(8,  sizeof(LogMsg_t),  NULL);
  flashQueueHandle = osMessageQueueNew(2,  sizeof(FlashCmd_t), NULL);

  const osThreadAttr_t cmdAttr = { .name = "Cmd", .stack_size = 512*4, .priority = osPriorityAboveNormal };
  const osThreadAttr_t ledAttr = { .name = "Led", .stack_size = 256*4, .priority = osPriorityNormal };
  const osThreadAttr_t logAttr = { .name = "Log", .stack_size = 512*4, .priority = osPriorityBelowNormal };
  const osThreadAttr_t monAttr = { .name = "Mon", .stack_size = 512*4, .priority = osPriorityLow };
  const osThreadAttr_t flashAttr = { .name = "Flash", .stack_size = 512*4, .priority = osPriorityLow };
  
  cmdTaskHandle     = osThreadNew(CmdTask_Entry,     NULL, &cmdAttr);
  ledTaskHandle     = osThreadNew(LedTask_Entry,     NULL, &ledAttr);
  logTaskHandle     = osThreadNew(LogTask_Entry,     NULL, &logAttr);
  monitorTaskHandle = osThreadNew(MonitorTask_Entry, NULL, &monAttr);
  flashTaskHandle   = osThreadNew(FlashTask_Entry,   NULL, &flashAttr);

  osKernelStart();

  while (1)
  {
  }
}


static void on_frame_to_teraterm(const ProtoFrame_t *frame, void *user_ctx)
{
    (void)user_ctx;
    char hex_buf[64];
    size_t pos = 0U;
    size_t show_len = frame->len;
    if (show_len > 16U)
    {
        show_len = 16U; /* 先印前 16 bytes 避免超過 LogMsg_t 的 64 bytes 上限 */
    }

    for (size_t i = 0U; i < show_len && (pos + 3U) < sizeof(hex_buf); i++)
    {
        pos += (size_t)snprintf(&hex_buf[pos], sizeof(hex_buf) - pos, "%02X ", frame->payload[i]);
    }
    hex_buf[pos] = '\0';

    Log("[Proto] ID=0x%02X len=%u hex=%s\r\n",
        frame->msg_id,
        (unsigned int)frame->len,
        hex_buf);
}

void Test_Proto_StickyAndSplit_ToLog(void)
{
    static ProtoParser_t parser;
    uint8_t pkt1[64], pkt2[64], stream[128];
    const char *msg1 = "PING";
    const char *msg2 = "MODE_AUTO";

    Proto_Parser_Init(&parser, on_frame_to_teraterm, NULL);

    size_t n1 = Proto_BuildFrame(PROTO_VER_1, 0x01U,
                                 (const uint8_t *)msg1, (uint16_t)strlen(msg1),
                                 pkt1, sizeof(pkt1));
    size_t n2 = Proto_BuildFrame(PROTO_VER_1, 0x02U,
                                 (const uint8_t *)msg2, (uint16_t)strlen(msg2),
                                 pkt2, sizeof(pkt2));

    if (n1 == 0U || n2 == 0U || (n1 + n2) > sizeof(stream))
    {
        Log("[Proto] build err\r\n");
        return;
    }

    /* 黏包：兩個封包接在一起 */
    memcpy(stream, pkt1, n1);
    memcpy(&stream[n1], pkt2, n2);
    size_t total = n1 + n2;

    /* 拆包：分 3 段不規則送入 */
    size_t cut1 = 5U;
    size_t cut2 = n1 + 3U;

    Proto_Parser_FeedBuffer(&parser, stream, cut1);
    osDelay(10);
    Proto_Parser_FeedBuffer(&parser, &stream[cut1], cut2 - cut1);
    osDelay(10);
    Proto_Parser_FeedBuffer(&parser, &stream[cut2], total - cut2);

    Log("[Proto] ok=%lu crc_err=%lu len_err=%lu\r\n",
        (unsigned long)parser.rx_ok_count,
        (unsigned long)parser.crc_err_count,
        (unsigned long)parser.len_err_count);
}
void RxParseTask_Entry(void *arg)
{
    (void)arg;
    static ProtoParser_t rx_parser;
    uint8_t rx_buf[64];
    uint8_t byte;

    Proto_Parser_Init(&rx_parser, on_frame_to_teraterm, NULL);

    osDelay(100);
    HAL_UART_Receive_IT(&huart3, &uart_rx_byte, 1U);

    for (;;)
    {
        if (osMessageQueueGet(uartRxQueueHandle, &byte, NULL, osWaitForever) == osOK)
        {
            size_t count = 0U;
            rx_buf[count++] = byte;

            while (count < sizeof(rx_buf) &&
                   osMessageQueueGet(uartRxQueueHandle, &byte, NULL, 0U) == osOK)
            {
                rx_buf[count++] = byte;
            }

            Proto_Parser_FeedBuffer(&rx_parser, rx_buf, count);
        }
    }
}
// int main(void) // main2 for package transfer
// {
//     HAL_Init();
//     __HAL_RCC_GPIOB_CLK_ENABLE();

//     SystemClock_Config();

//     __HAL_RCC_HSEM_CLK_ENABLE();
//     HAL_HSEM_FastTake(HSEM_ID_0);
//     HAL_HSEM_Release(HSEM_ID_0, 0);

//     MX_GPIO_Init();
//     MX_USART3_UART_Init();
//     MX_USB_OTG_FS_PCD_Init();

//     osKernelInitialize();
//     logQueueHandle = osMessageQueueNew(16, sizeof(LogMsg_t), NULL);
//     uartRxQueueHandle = osMessageQueueNew(128, sizeof(uint8_t), NULL);
//     const osThreadAttr_t logAttr = { .name = "Log", .stack_size = 512 * 4, .priority = osPriorityBelowNormal };
//     const osThreadAttr_t rxAttr  = { .name = "RxP", .stack_size = 512 * 4, .priority = osPriorityAboveNormal };
//     logTaskHandle     = osThreadNew(LogTask_Entry,     NULL, &logAttr);
//     Log("[Boot] RxTest ready\r\n");
//     rxParseTaskHandle = osThreadNew(RxParseTask_Entry, NULL, &rxAttr);
    
//     osKernelStart();

//     for (;;)
//     {
//     }
// }