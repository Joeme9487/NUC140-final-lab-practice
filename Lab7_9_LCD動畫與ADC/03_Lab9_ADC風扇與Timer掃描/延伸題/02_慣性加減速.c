/* ============================================================================
 * 專案名稱：Lab 9.1 延伸題 2 - 風車慣性加減速模擬
 * 硬體平台：Nu-LB-NUC140 (Keil ARMCC C90 相容)
 * ----------------------------------------------------------------------------
 * 【功能說明】
 *   1. 模擬物理轉動慣量：風車不會瞬間啟動、瞬間煞停或瞬間反轉。
 *   2. 啟動時，目前角速度 curStep 每 100ms (5 拍) 遞增 1° 直到追上 VR1 目標速度。
 *   3. 按下停止鍵 (Key 2) 時，curStep 每 100ms 遞減 1° 直到降為 0° 才完全靜止。
 *   4. 按下反轉鍵 (Key 3) 時，必須先將 curStep 減速到 0° 停穩後，才反轉方向並重新加速。
 *   5. 七段顯示器左兩位顯示「目標速度 (01~12)」，右兩位顯示「目前實際速度 (00~12)」。
 * ----------------------------------------------------------------------------
 * 【按鍵與周邊配置】
 *   - Key 1：設定目標為運轉 (targetRun = 1)
 *   - Key 2：設定目標為停止 (targetRun = 0，開始慣性滑行減速)
 *   - Key 3：設定目標旋轉方向反轉 (targetDir = -targetDir)
 *   - Key 4：切換 3 葉片 / 4 葉片
 *   - Key 5：強制緊急歸零重置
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
#define INERTIA_TICKS   5       /* 每 5 * 20ms = 100ms 改變 1 度角速度 */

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
static int targetRun = 0;       /* 使用者設定的目標啟停狀態 */
static int targetDir = 1;       /* 使用者設定的目標方向 (+1/-1) */
static int curDir = 1;          /* 風車目前實際旋轉方向 (+1/-1) */
static int curStep = 0;         /* 風車目前實際角速度 (0 ~ MAX_STEP_DEG) */
static int targetStep = 0;      /* VR1 決定的目標角速度 */
static int inertiaTick = 0;     /* 慣性加減速計數器 */

static int theta = 0;
static int bladeCount = 4;
static int oldTipX[MAX_BLADES];
static int oldTipY[MAX_BLADES];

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
    PC12 = (curDir > 0)  ? 0 : 1;   /* 目前實際順時針 */
    PC13 = (curDir < 0)  ? 0 : 1;   /* 目前實際逆時針 */
    PC14 = (curStep > 0) ? 0 : 1;   /* 葉片仍在轉動中 */
    PC15 = (curDir != targetDir && curStep > 0) ? 0 : 1; /* 正在減速準備反轉指示燈 */
}

/* 左兩位顯示目標速度，右兩位顯示目前實際速度 */
static void refresh_7Seg_DualSpeed(int tgt, int cur)
{
    int d[4];
    int i;

    d[0] = (tgt / 10) % 10;
    d[1] = tgt % 10;
    d[2] = (cur / 10) % 10;
    d[3] = cur % 10;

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

/* ==================== 7. 慣性物理更新與控制邏輯 ==================== */
static int map_ADC_To_Step(uint16_t val)
{
    int span = MAX_STEP_DEG - MIN_STEP_DEG;
    return MIN_STEP_DEG + (int)(((uint32_t)val * span) / 4095UL);
}

/* 每 100ms 平滑調整一次 curStep，處理煞車與反向過零 */
static void update_Inertia_Physics(void)
{
    int desiredSpeed;

    if (!targetRun || curDir != targetDir) {
        desiredSpeed = 0;   /* 停止或準備反轉時，必須先減速到 0 */
    } else {
        desiredSpeed = targetStep;
    }

    if (++inertiaTick >= INERTIA_TICKS) {
        inertiaTick = 0;
        if (curStep < desiredSpeed) {
            curStep++;
        } else if (curStep > desiredSpeed) {
            curStep--;
        }

        /* 減速到完全靜止後，才允許切換方向重新加速 */
        if (curStep == 0 && targetRun && curDir != targetDir) {
            curDir = targetDir;
        }
    }
}

static void reset_Windmill(void)
{
    targetRun = 0;
    targetDir = 1;
    curDir = 1;
    curStep = 0;
    theta = 0;
    clear_LCD();
    render_Windmill_Blades(0);
    update_Status_LEDs();
}

static void handle_Keys(void)
{
    uint8_t kDown = Key_GetDown();
    int i;

    if (kDown == 1) {
        targetRun = 1;
    } else if (kDown == 2) {
        targetRun = 0;
    } else if (kDown == 3) {
        targetDir = -targetDir;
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
    uint16_t adcVal;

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
            targetRun = !targetRun;
        }

        Key_Update();
        handle_Keys();

        adcVal = read_ADC_VR1();
        targetStep = targetRun ? map_ADC_To_Step(adcVal) : 0;

        update_Inertia_Physics();
        update_Status_LEDs();

        if (curStep > 0) {
            theta = (theta + curDir * curStep + 360) % 360;
            render_Windmill_Blades(1);
        }

        refresh_7Seg_DualSpeed(targetStep, curStep);
    }
}