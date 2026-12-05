/* ============================================================================
 * 專案名稱：Lab 9.1 旋轉風車 - ADC 可變電阻調速與 Draw2D 局部重繪
 * 硬體平台：Nu-LB-NUC140 (Keil ARMCC C90 相容)
 * ----------------------------------------------------------------------------
 * 【功能說明】
 *   1. LCD 繪製靜態風車塔身與轉軸圓心，葉片依目前角度與轉速順時針或逆時針旋轉。
 *   2. 旋轉速度由開發板上的可變電阻 VR1 (GPA7 / ADC7) 即時控制：
 *      將 ADC 12-bit 數值 (0~4095) 線性映射為每幀旋轉角度 (1°~12°)。
 *   3. 七段顯示器即時顯示目前 VR1 的 ADC 數值 (0000~4095)，並作為 20ms 心跳基準。
 *   4. 採用「擦除舊葉片 -> 修補塔身與轉軸 -> 繪製新葉片」的局部重繪管線，避免閃爍。
 * ----------------------------------------------------------------------------
 * 【按鍵與周邊配置】
 *   - Key 1（單次觸發）：啟動 / 繼續旋轉
 *   - Key 2（單次觸發）：停止旋轉（保留目前角度）
 *   - Key 3（單次觸發）：切換旋轉方向（順時針 <-> 逆時針）
 *   - Key 4（單次觸發）：切換風車葉片數（3 葉片 <-> 4 葉片）
 *   - Key 5（單次觸發）：重置回初始狀態（角度歸零、停止）
 *   - PB15 （預留中斷）：取消註解後可作為緊急煞車 / 啟動切換鍵
 *   - LED  （PC12~14） ：PC12=順時針亮、PC13=逆時針亮、PC14=運轉中亮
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

/* ==================== 1. 參數設定區（改題時優先調整此區） ==================== */
#define PI            3.14159265
#define FG_COLOR      0xFFFF
#define BG_COLOR      0x0000

#define HUB_X         64        /* 風車轉軸中心 X */
#define HUB_Y         26        /* 風車轉軸中心 Y */
#define HUB_R         3         /* 轉軸圓圈半徑 */
#define BLADE_LEN     22        /* 葉片長度 (像素) */
#define TOWER_BOT_Y   62        /* 塔身底座 Y 座標 */
#define TOWER_HALF_W  12        /* 塔身底座半寬 */

#define MIN_STEP_DEG  1         /* 最慢每幀旋轉角度 (度) */
#define MAX_STEP_DEG  12        /* 最快每幀旋轉角度 (度) */
#define MAX_BLADES    6         /* 陣列支援的最大葉片數上限 */

#ifndef GPIO_MODE_OUTPUT
#define GPIO_MODE_OUTPUT GPIO_PMD_OUTPUT
#endif

/* ==================== 2. 通用三模態按鍵模組 (20ms 心跳基準) ==================== */
#define KEY_DEBOUNCE_TICKS  2   /* 2 * 20ms = 40ms 消抖 */
#define KEY_REPEAT_DELAY    15  /* 15 * 20ms = 300ms 後開始連發 */
#define KEY_REPEAT_RATE     3   /* 每 3 * 20ms = 60ms 連發一次 */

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
static int run = 0;                     /* 1 = 運轉中, 0 = 停止 */
static int dir = 1;                     /* 1 = 順時針, -1 = 逆時針 */
static int theta = 0;                   /* 目前基準葉片角度 (0~359 度) */
static int bladeCount = 4;              /* 目前葉片數量 (預設 4 葉) */
static int oldTipX[MAX_BLADES];         /* 上一幀各葉片尖端 X（用於局部擦除） */
static int oldTipY[MAX_BLADES];         /* 上一幀各葉片尖端 Y */
static uint16_t adcVal = 0;             /* 目前 VR1 讀取到的 ADC 值 (0~4095) */

/* [PB15 外部中斷預留旗標] */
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

/* ==================== 5. 硬體周邊驅動模組 (ADC / 7-Seg / LED) ==================== */

/* 初始化可變電阻 VR1 所在的 ADC Channel 7 (GPA7) */
static void init_ADC_VR1(void)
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
}

/* 單次轉換並讀取 VR1 (0 ~ 4095) */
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

/* 更新狀態 LED（低電位點亮：0 亮、1 滅） */
static void update_Status_LEDs(void)
{
    PC12 = (dir > 0) ? 0 : 1;   /* 順時針指示 */
    PC13 = (dir < 0) ? 0 : 1;   /* 逆時針指示 */
    PC14 = (run)     ? 0 : 1;   /* 運轉中指示 */
    PC15 = 1;
}

/* 掃描四顆七段顯示器顯示 4 位數數值（固定耗時 20ms，作為系統心跳） */
static void refresh_7Seg_Tick(uint16_t num)
{
    int d[4];
    int i;

    if (num > 9999) num = 9999;
    d[0] = (num / 1000) % 10;   /* 最左位 (Pos 3) */
    d[1] = (num / 100)  % 10;   /* 左二位 (Pos 2) */
    d[2] = (num / 10)   % 10;   /* 右二位 (Pos 1) */
    d[3] = num % 10;            /* 最右位 (Pos 0) */

    for (i = 0; i < 4; i++) {
        CloseSevenSegment();
        ShowSevenSegment(3 - i, d[i]);
        CLK_SysTickDelay(5000);
    }
    CloseSevenSegment();
}

/* ==================== 6. 風車幾何與局部繪圖模組 ==================== */

/* 依角度 deg (0度=正上方，順時針為正) 計算葉片尖端螢幕座標 */
static void calc_Blade_Tip(int deg, int *tx, int *ty)
{
    double rad = deg * PI / 180.0;
    double sx = sin(rad);
    double cy = -cos(rad);

    *tx = HUB_X + (int)(BLADE_LEN * sx + (sx >= 0.0 ? 0.5 : -0.5));
    *ty = HUB_Y + (int)(BLADE_LEN * cy + (cy >= 0.0 ? 0.5 : -0.5));
}

/* 繪製靜態風車塔身與轉軸圓心（每次擦除舊葉片後需呼叫以修補被擦傷的線條） */
static void draw_Windmill_Base(void)
{
    /* 塔身左右斜邊與底部橫線 */
    draw_Line(HUB_X, HUB_Y, HUB_X - TOWER_HALF_W, TOWER_BOT_Y, FG_COLOR, BG_COLOR);
    draw_Line(HUB_X, HUB_Y, HUB_X + TOWER_HALF_W, TOWER_BOT_Y, FG_COLOR, BG_COLOR);
    draw_Line(HUB_X - TOWER_HALF_W - 4, TOWER_BOT_Y,
              HUB_X + TOWER_HALF_W + 4, TOWER_BOT_Y, FG_COLOR, BG_COLOR);

    /* 轉軸圓心 */
    draw_Circle(HUB_X, HUB_Y, HUB_R, FG_COLOR, BG_COLOR);
}

/* 局部擦除舊葉片、修補塔身、並依目前 theta 畫出新葉片 */
static void render_Windmill_Blades(int eraseOld)
{
    int i, deg, nx, ny;
    int spacing = 360 / bladeCount;

    /* 1. 擦除上一幀葉片 */
    if (eraseOld) {
        for (i = 0; i < bladeCount; i++) {
            draw_Line(HUB_X, HUB_Y, oldTipX[i], oldTipY[i], BG_COLOR, BG_COLOR);
        }
    }

    /* 2. 修補被舊葉片擦掉的塔身與轉軸 */
    draw_Windmill_Base();

    /* 3. 計算並繪製新葉片，同時記錄尖端座標供下一幀擦除 */
    for (i = 0; i < bladeCount; i++) {
        deg = (theta + i * spacing) % 360;
        calc_Blade_Tip(deg, &nx, &ny);
        draw_Line(HUB_X, HUB_Y, nx, ny, FG_COLOR, BG_COLOR);
        oldTipX[i] = nx;
        oldTipY[i] = ny;
    }
}

/* ==================== 7. 控制邏輯與按鍵分派模組 ==================== */

/* 將 ADC 值 (0~4095) 轉換為每幀旋轉角度步進值 (MIN_STEP_DEG ~ MAX_STEP_DEG) */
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
    clear_LCD();
    render_Windmill_Blades(0);  /* 初始繪製不需要擦除舊線 */
    update_Status_LEDs();
}

static void handle_Keys(void)
{
    uint8_t kDown = Key_GetDown();

    if (kDown == 1) {           /* Key 1：啟動 */
        run = 1;
        update_Status_LEDs();
    } else if (kDown == 2) {    /* Key 2：停止 */
        run = 0;
        update_Status_LEDs();
    } else if (kDown == 3) {    /* Key 3：正反轉切換 */
        dir = -dir;
        update_Status_LEDs();
    } else if (kDown == 4) {    /* Key 4：切換 3 葉片 / 4 葉片 */
        /* 切換葉片數前先用舊的 bladeCount 擦乾淨舊葉片 */
        int i;
        for (i = 0; i < bladeCount; i++) {
            draw_Line(HUB_X, HUB_Y, oldTipX[i], oldTipY[i], BG_COLOR, BG_COLOR);
        }
        bladeCount = (bladeCount == 4) ? 3 : 4;
        render_Windmill_Blades(0);
    } else if (kDown == 5) {    /* Key 5：全部重置 */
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
    init_ADC_VR1();
    GPIO_SetMode(PC, BIT12 | BIT13 | BIT14 | BIT15, GPIO_MODE_OUTPUT);

    /* 若考題要求使用 PB15 外部中斷，取消下方這行註解即可 */
    /* init_PB15_Interrupt(); */

    reset_Windmill();

    while (1) {
        /* 1. 檢查 PB15 外部中斷事件（範例動作：切換啟動/停止） */
        if (pb15_event) {
            pb15_event = 0;
            run = !run;
            update_Status_LEDs();
        }

        /* 2. 更新三模態按鍵狀態並處理事件 */
        Key_Update();
        handle_Keys();

        /* 3. 讀取可變電阻 VR1 並換算當前轉速 */
        adcVal = read_ADC_VR1();
        stepDeg = map_ADC_To_Step(adcVal);

        /* 4. 運轉中則推進角度並局部重繪風車葉片 */
        if (run) {
            theta = (theta + dir * stepDeg + 360) % 360;
            render_Windmill_Blades(1);
        }

        /* 5. 刷新七段顯示器（顯示 ADC 數值，並固定消耗 20ms 維持全系統心跳） */
        refresh_7Seg_Tick(adcVal);
    }
}