/* ============================================================================
 * 專案名稱：Lab 9.1 延伸題 3 - 風力發電計圈器與 LED 電量條
 * 硬體平台：Nu-LB-NUC140 (Keil ARMCC C90 相容)
 * ----------------------------------------------------------------------------
 * 【功能說明】
 *   1. 使用累計旋轉角度 accumDeg += stepDeg 精準計算完整圈數 (滿 360° 算 1 圈)，
 *      避免高轉速時因為角度跳躍漏判 theta == 0。
 *   2. 板載 4 顆 LED (PC12~PC15) 作為電量進度條：累計 1~4 圈依序點亮 1~4 顆 LED。
 *   3. 搭配通用按鍵模組的放開偵測 (Key_GetUp) 與按住時間統計區分 Key 6 長短按：
 *      - 短按 Key 6 (< 0.5 秒)：切換七段顯示器顯示「VR1 ADC 值」或「累計發電圈數」。
 *      - 長按 Key 6 (>= 0.5 秒)：將累計圈數與 LED 電量條清零。
 * ----------------------------------------------------------------------------
 * 【按鍵與周邊配置】
 *   - Key 1 / Key 2 / Key 3：啟動 / 停止 / 正反轉
 *   - Key 4 / Key 5        ：切換葉片數 / 全部重置
 *   - Key 6（放開觸發）    ：短按切換七段顯示模式；長按 >= 0.5 秒歸零圈數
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
#define LONG_PRESS_TICK 25      /* 長按門檻：25 * 20ms = 500ms (0.5 秒) */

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

static int accumDeg = 0;        /* 單圈累計旋轉角度 (0~359) */
static uint16_t laps = 0;       /* 累計完成圈數 */
static int showLapMode = 0;     /* 0 = 七段顯示 ADC 值, 1 = 七段顯示累計圈數 */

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

/* 依累計圈數點亮電量條 (低電位亮：1圈亮1顆，4圈以上全亮) */
static void update_Battery_LEDs(void)
{
    PC12 = (laps >= 1) ? 0 : 1;
    PC13 = (laps >= 2) ? 0 : 1;
    PC14 = (laps >= 3) ? 0 : 1;
    PC15 = (laps >= 4) ? 0 : 1;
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

/* ==================== 7. 計圈與按鍵控制模組 ==================== */
static int map_ADC_To_Step(uint16_t val)
{
    int span = MAX_STEP_DEG - MIN_STEP_DEG;
    return MIN_STEP_DEG + (int)(((uint32_t)val * span) / 4095UL);
}

static void reset_Windmill(void)
{
    run = 0;
    dir = 1;
    theta = 0;
    accumDeg = 0;
    laps = 0;
    showLapMode = 0;
    clear_LCD();
    render_Windmill_Blades(0);
    update_Battery_LEDs();
}

static void handle_Keys(void)
{
    uint8_t kDown = Key_GetDown();
    uint8_t kUp   = Key_GetUp();
    int i;

    if (kDown == 1) {
        run = 1;
    } else if (kDown == 2) {
        run = 0;
    } else if (kDown == 3) {
        dir = -dir;
    } else if (kDown == 4) {
        for (i = 0; i < bladeCount; i++) {
            draw_Line(HUB_X, HUB_Y, oldTipX[i], oldTipY[i], BG_COLOR, BG_COLOR);
        }
        bladeCount = (bladeCount == 4) ? 3 : 4;
        render_Windmill_Blades(0);
    } else if (kDown == 5) {
        reset_Windmill();
    }

    /* Key 6 放開瞬間：依按住時間判斷短按或長按 */
    if (kUp == 6) {
        if (Key_GetLastHoldTicks() >= LONG_PRESS_TICK) {
            laps = 0;
            accumDeg = 0;
            update_Battery_LEDs();
        } else {
            showLapMode = !showLapMode;
        }
    }
}

/* ==================== 8. 主程式 ==================== */
int main(void)
{
    uint16_t adcVal;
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
            laps = 0;
            accumDeg = 0;
            update_Battery_LEDs();
        }

        Key_Update();
        handle_Keys();

        adcVal = read_ADC_VR1();
        stepDeg = map_ADC_To_Step(adcVal);

        if (run) {
            theta = (theta + dir * stepDeg + 360) % 360;
            accumDeg += stepDeg;
            if (accumDeg >= 360) {
                accumDeg -= 360;
                if (laps < 9999) laps++;
                update_Battery_LEDs();
            }
            render_Windmill_Blades(1);
        }

        refresh_7Seg_Tick(showLapMode ? laps : adcVal);
    }
}