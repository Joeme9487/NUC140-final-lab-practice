/* ============================================================================
 * 專案名稱：Lab 9.1 延伸題 1 - 強風過載保護與緊急煞車
 * 硬體平台：Nu-LB-NUC140 (Keil ARMCC C90 相容)
 * ----------------------------------------------------------------------------
 * 【功能說明】
 *   1. 正常運轉時，可變電阻 VR1 (ADC7) 控制風車轉速，七段顯示器即時顯示 ADC 值。
 *   2. 當 VR1 數值超過 OVERLOAD_TH (3200) 時，觸發「強風過載保護」：
 *      - 風車立刻緊急煞車停止 (run = 0)，且鎖定 Key 1 禁止啟動。
 *      - 紅色 LED (PA14) 與蜂鳴器 (PB11) 每 200ms 同步閃爍鳴叫警報。
 *   3. 解除警報條件：必須先將 VR1 轉回 3200 以下，再按下 Key 5（或 PB15 中斷鈕）
 *      才能清除過載狀態並恢復正常操作。
 * ----------------------------------------------------------------------------
 * 【按鍵與周邊配置】
 *   - Key 1：啟動旋轉（過載鎖定期間無效）
 *   - Key 2：停止旋轉
 *   - Key 3：切換正反轉
 *   - Key 4：切換 3 葉片 / 4 葉片
 *   - Key 5：解除過載警報（需先降速至 3200 以下）並重置狀態
 *   - PB15 ：外部中斷緊急煞車 / 解除警報（預設註解，取消註解即可啟用）
 * ============================================================================ */

#include <stdint.h>
#include <math.h>
#include "NUC100Series.h"
#include "MCU_init.h"
#include "SYS_init.h"
#include "LCD.h"
#include "Draw2D.h"
#include "Scankey.h"
#include "Seven_Segment.h"

/* ==================== 1. 參數設定區 ==================== */
#define PI              3.14159265
#define FG_COLOR        0xFFFF
#define BG_COLOR        0x0000

#define HUB_X           64
#define HUB_Y           26
#define HUB_R           3
#define BLADE_LEN       22
#define TOWER_BOT_Y     62
#define TOWER_HALF_W    12

#define MIN_STEP_DEG    1
#define MAX_STEP_DEG    12
#define MAX_BLADES      6
#define OVERLOAD_TH     3200    /* 強風過載門檻 (0~4095) */
#define ALARM_TICKS     10      /* 警報閃爍半週期：10 * 20ms = 200ms */

#ifndef GPIO_MODE_OUTPUT
#define GPIO_MODE_OUTPUT GPIO_PMD_OUTPUT
#endif

/* ==================== 2. 通用三模態按鍵模組 (20ms 心跳) ==================== */
#define KEY_DEBOUNCE_TICKS  2
#define KEY_REPEAT_DELAY    15
#define KEY_REPEAT_RATE     3

static uint8_t  keyDownEvt   = 0;
static uint8_t  keyRepeatEvt = 0;
static uint8_t  keyUpEvt     = 0;
static uint16_t keyLastHold  = 0;

static void Key_Update(void)
{
    static uint8_t  candidate = 0;
    static uint8_t  stableKey = 0;
    static uint8_t  samples   = 0;
    static uint16_t holdTicks = 0;
    uint8_t prevStable;
    uint8_t raw;

    keyDownEvt   = 0;
    keyRepeatEvt = 0;
    keyUpEvt     = 0;

    raw = (uint8_t)ScanKey();
    if (raw > 9) raw = 0;

    if (raw != candidate) {
        candidate = raw;
        samples = 1;
    } else if (samples < KEY_DEBOUNCE_TICKS) {
        samples++;
    }

    prevStable = stableKey;
    if (samples >= KEY_DEBOUNCE_TICKS) {
        stableKey = candidate;
    }

    if (prevStable != 0 && stableKey != prevStable) {
        keyUpEvt    = prevStable;
        keyLastHold = holdTicks;
        holdTicks   = 0;
    }

    if (stableKey != 0) {
        if (stableKey != prevStable) {
            keyDownEvt   = stableKey;
            keyRepeatEvt = stableKey;
            holdTicks    = 1;
        } else {
            holdTicks++;
            if (holdTicks > KEY_REPEAT_DELAY) {
                if (((holdTicks - 1 - KEY_REPEAT_DELAY) % KEY_REPEAT_RATE) == 0) {
                    keyRepeatEvt = stableKey;
                }
            }
        }
    }
}

static uint8_t  Key_GetDown(void)          { return keyDownEvt; }
static uint8_t  Key_GetRepeat(void)        { return keyRepeatEvt; }
static uint8_t  Key_GetUp(void)            { return keyUpEvt; }
static uint16_t Key_GetLastHoldTicks(void) { return keyLastHold; }

/* ==================== 3. 全域狀態變數 ==================== */
static int run = 0;
static int dir = 1;
static int theta = 0;
static int bladeCount = 4;
static int oldTipX[MAX_BLADES];
static int oldTipY[MAX_BLADES];
static uint16_t adcVal = 0;

static int overload = 0;        /* 1 = 處於強風過載鎖定狀態 */
static int alarmTick = 0;       /* 警報閃爍計時器 */
static int alarmState = 0;      /* 警報紅燈與蜂鳴器切換狀態 */

static volatile uint8_t pb15_event = 0;

/* ==================== 4. PB15 外部中斷模組（需要時取消註解） ==================== */
/*
void GPAB_IRQHandler(void)
{
    if (GPIO_GET_INT_FLAG(PB, BIT15)) {
        GPIO_CLR_INT_FLAG(PB, BIT15);
        pb15_event = 1;
    }
}

static void init_PB15_Interrupt(void)
{
    GPIO_SetMode(PB, BIT15, GPIO_PMD_INPUT);
    GPIO_EnableInt(PB, 15, GPIO_INT_FALLING);
    GPIO_SET_DEBOUNCE_TIME(GPIO_DBCLKSRC_LIRC, GPIO_DBCLKSEL_1024);
    GPIO_ENABLE_DEBOUNCE(PB, BIT15);
    NVIC_EnableIRQ(GPAB_IRQn);
}
*/

/* ==================== 5. 硬體周邊驅動模組 ==================== */
static void init_Peripherals(void)
{
    SYS_UnlockReg();
    CLK_EnableModuleClock(ADC_MODULE);
    CLK_SetModuleClock(ADC_MODULE, CLK_CLKSEL1_ADC_S_HIRC, CLK_CLKDIV_ADC(6));
    SYS->GPA_MFP &= ~SYS_GPA_MFP_PA7_Msk;
    SYS->GPA_MFP |= SYS_GPA_MFP_PA7_ADC7;
    GPIO_DISABLE_DIGITAL_PATH(PA, BIT7);
    SYS_LockReg();

    ADC_Open(ADC, ADC_ADCR_DIFFEN_SINGLE_END, ADC_ADCR_ADMD_SINGLE, BIT7);
    ADC_POWER_ON(ADC);

    GPIO_SetMode(PC, BIT12 | BIT13 | BIT14 | BIT15, GPIO_MODE_OUTPUT);
    GPIO_SetMode(PA, BIT12 | BIT13 | BIT14, GPIO_MODE_OUTPUT);
    GPIO_SetMode(PB, BIT11, GPIO_MODE_OUTPUT);

    PA12 = 1; PA13 = 1; PA14 = 1;
    PB11 = 1;
}

static uint16_t read_ADC_VR1(void)
{
    uint16_t val;
    ADC_CLR_INT_FLAG(ADC, ADC_ADF_INT);
    ADC_START_CONV(ADC);
    while (ADC_GET_INT_FLAG(ADC, ADC_ADF_INT) == 0) { }
    val = (uint16_t)ADC_GET_CONVERSION_DATA(ADC, 7);
    ADC_CLR_INT_FLAG(ADC, ADC_ADF_INT);
    return val;
}

static void update_Status_LEDs(void)
{
    PC12 = (dir > 0) ? 0 : 1;
    PC13 = (dir < 0) ? 0 : 1;
    PC14 = (run)     ? 0 : 1;
    PC15 = (overload)? 0 : 1;   /* PC15 兼作過載常亮警示燈 */
}

static void refresh_7Seg_Tick(uint16_t num)
{
    int d[4];
    int i;

    if (num > 9999) num = 9999;
    d[0] = (num / 1000) % 10;
    d[1] = (num / 100)  % 10;
    d[2] = (num / 10)   % 10;
    d[3] = num % 10;

    for (i = 0; i < 4; i++) {
        CloseSevenSegment();
        ShowSevenSegment(3 - i, d[i]);
        CLK_SysTickDelay(5000);
    }
    CloseSevenSegment();
}

/* ==================== 6. 幾何與局部繪圖模組 ==================== */
static void calc_Blade_Tip(int deg, int *tx, int *ty)
{
    double rad = deg * PI / 180.0;
    double sx = sin(rad);
    double cy = -cos(rad);

    *tx = HUB_X + (int)(BLADE_LEN * sx + (sx >= 0.0 ? 0.5 : -0.5));
    *ty = HUB_Y + (int)(BLADE_LEN * cy + (cy >= 0.0 ? 0.5 : -0.5));
}

static void draw_Windmill_Base(void)
{
    draw_Line(HUB_X, HUB_Y, HUB_X - TOWER_HALF_W, TOWER_BOT_Y, FG_COLOR, BG_COLOR);
    draw_Line(HUB_X, HUB_Y, HUB_X + TOWER_HALF_W, TOWER_BOT_Y, FG_COLOR, BG_COLOR);
    draw_Line(HUB_X - TOWER_HALF_W - 4, TOWER_BOT_Y,
              HUB_X + TOWER_HALF_W + 4, TOWER_BOT_Y, FG_COLOR, BG_COLOR);
    draw_Circle(HUB_X, HUB_Y, HUB_R, FG_COLOR, BG_COLOR);
}

static void render_Windmill_Blades(int eraseOld)
{
    int i, deg, nx, ny;
    int spacing = 360 / bladeCount;

    if (eraseOld) {
        for (i = 0; i < bladeCount; i++) {
            draw_Line(HUB_X, HUB_Y, oldTipX[i], oldTipY[i], BG_COLOR, BG_COLOR);
        }
    }

    draw_Windmill_Base();

    for (i = 0; i < bladeCount; i++) {
        deg = (theta + i * spacing) % 360;
        calc_Blade_Tip(deg, &nx, &ny);
        draw_Line(HUB_X, HUB_Y, nx, ny, FG_COLOR, BG_COLOR);
        oldTipX[i] = nx;
        oldTipY[i] = ny;
    }
}

/* ==================== 7. 過載保護與控制邏輯 ==================== */
static int map_ADC_To_Step(uint16_t val)
{
    int span = MAX_STEP_DEG - MIN_STEP_DEG;
    return MIN_STEP_DEG + (int)(((uint32_t)val * span) / 4095UL);
}

/* 檢查過載觸發與更新紅燈/蜂鳴器警報 */
static void update_Overload_Guard(void)
{
    if (adcVal > OVERLOAD_TH && !overload) {
        overload = 1;
        run = 0;
        alarmTick = 0;
        alarmState = 1;
        PA14 = 0;   /* 紅燈亮 */
        PB11 = 0;   /* 蜂鳴器響 */
        update_Status_LEDs();
    }

    if (overload) {
        if (++alarmTick >= ALARM_TICKS) {
            alarmTick = 0;
            alarmState = !alarmState;
            PA14 = alarmState ? 0 : 1;
            PB11 = alarmState ? 0 : 1;
        }
    }
}

/* 嘗試解除過載：只有當 ADC 已降回安全值以下才允許解除 */
static void try_Clear_Overload(void)
{
    if (adcVal <= OVERLOAD_TH) {
        overload = 0;
        alarmState = 0;
        PA14 = 1;
        PB11 = 1;
        update_Status_LEDs();
    }
}

static void reset_Windmill(void)
{
    run = 0;
    dir = 1;
    theta = 0;
    try_Clear_Overload();
    clear_LCD();
    render_Windmill_Blades(0);
    update_Status_LEDs();
}

static void handle_Keys(void)
{
    uint8_t kDown = Key_GetDown();
    int i;

    if (kDown == 1) {
        if (!overload) {    /* 過載鎖定期間禁止啟動 */
            run = 1;
            update_Status_LEDs();
        }
    } else if (kDown == 2) {
        run = 0;
        update_Status_LEDs();
    } else if (kDown == 3) {
        dir = -dir;
        update_Status_LEDs();
    } else if (kDown == 4) {
        for (i = 0; i < bladeCount; i++) {
            draw_Line(HUB_X, HUB_Y, oldTipX[i], oldTipY[i], BG_COLOR, BG_COLOR);
        }
        bladeCount = (bladeCount == 4) ? 3 : 4;
        render_Windmill_Blades(0);
    } else if (kDown == 5) {
        reset_Windmill();
    }
}

/* ==================== 8. 主程式 ==================== */
int main(void)
{
    int stepDeg;

    SYS_Init();
    init_LCD();
    clear_LCD();
    OpenKeyPad();
    OpenSevenSegment();
    init_Peripherals();

    /* init_PB15_Interrupt(); */

    reset_Windmill();

    while (1) {
        if (pb15_event) {
            pb15_event = 0;
            if (overload) {
                try_Clear_Overload();
            } else {
                run = !run;
                update_Status_LEDs();
            }
        }

        Key_Update();
        handle_Keys();

        adcVal = read_ADC_VR1();
        update_Overload_Guard();

        if (run && !overload) {
            stepDeg = map_ADC_To_Step(adcVal);
            theta = (theta + dir * stepDeg + 360) % 360;
            render_Windmill_Blades(1);
        }

        refresh_7Seg_Tick(adcVal);
    }
}