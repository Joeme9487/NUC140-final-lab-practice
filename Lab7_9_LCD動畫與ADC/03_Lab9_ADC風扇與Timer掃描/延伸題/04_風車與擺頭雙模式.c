/* ============================================================================
 * 專案名稱：Lab 9.1 延伸題 4 - 擺頭電風扇與風車雙模式切換
 * 硬體平台：Nu-LB-NUC140 (Keil ARMCC C90 相容)
 * ----------------------------------------------------------------------------
 * 【功能說明】
 *   1. 按 Key 6 可即時切換兩種運作模式：
 *      - 風車模式 (MODE_360)：葉片進行 360° 順時針或逆時針連續旋轉。
 *      - 擺頭電風扇模式 (MODE_OSC)：主軸在正上方左右各 60° (-60° ~ +60°) 之間來回擺動，
 *        且畫面上會自動繪製左右 60° 擺動極限參考線。
 *   2. 兩模式下轉速皆由 VR1 可變電阻即時控制，七段顯示器顯示 ADC 數值。
 * ----------------------------------------------------------------------------
 * 【按鍵與周邊配置】
 *   - Key 1 / Key 2 / Key 3：啟動 / 停止 / 切換方向
 *   - Key 4 / Key 5        ：切換 3 葉片或 4 葉片 / 全部重置
 *   - Key 6                ：切換「360° 連續旋轉」與「±60° 擺頭模式」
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

#define MODE_360        0
#define MODE_OSC        1
#define OSC_MIN_DEG     (-60)
#define OSC_MAX_DEG     60

#define HUB_X           64
#define HUB_Y           26
#define HUB_R           3
#define BLADE_LEN       20
#define LIMIT_LINE_LEN  25
#define TOWER_BOT_Y     62
#define TOWER_HALF_W    12

#define MIN_STEP_DEG    1
#define MAX_STEP_DEG    10
#define MAX_BLADES      6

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
static int theta = 0;           /* 範圍統一維護在 -180 ~ +179 度 (0度=正上方) */
static int fanMode = MODE_360;  /* 0 = 360度全周, 1 = ±60度擺頭 */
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
    PC12 = (dir > 0) ? 0 : 1;
    PC13 = (dir < 0) ? 0 : 1;
    PC14 = (run)     ? 0 : 1;
    PC15 = (fanMode == MODE_OSC) ? 0 : 1;   /* PC15 亮代表擺頭模式 */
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
static void calc_Point_At_Deg(int deg, int len, int *tx, int *ty)
{
    double rad = deg * PI / 180.0;
    double sx = sin(rad);
    double cy = -cos(rad);

    *tx = HUB_X + (int)(len * sx + (sx >= 0.0 ? 0.5 : -0.5));
    *ty = HUB_Y + (int)(len * cy + (cy >= 0.0 ? 0.5 : -0.5));
}

/* 繪製塔身、轉軸，若為擺頭模式則額外畫出左右 ±60° 參考邊界線 */
static void draw_Windmill_Base(void)
{
    int lx, ly, rx, ry;

    draw_Line(HUB_X, HUB_Y, HUB_X - TOWER_HALF_W, TOWER_BOT_Y, FG_COLOR, BG_COLOR);
    draw_Line(HUB_X, HUB_Y, HUB_X + TOWER_HALF_W, TOWER_BOT_Y, FG_COLOR, BG_COLOR);
    draw_Line(HUB_X - TOWER_HALF_W - 4, TOWER_BOT_Y,
              HUB_X + TOWER_HALF_W + 4, TOWER_BOT_Y, FG_COLOR, BG_COLOR);
    draw_Circle(HUB_X, HUB_Y, HUB_R, FG_COLOR, BG_COLOR);

    if (fanMode == MODE_OSC) {
        calc_Point_At_Deg(OSC_MIN_DEG, LIMIT_LINE_LEN, &lx, &ly);
        calc_Point_At_Deg(OSC_MAX_DEG, LIMIT_LINE_LEN, &rx, &ry);
        draw_Line(HUB_X, HUB_Y, lx, ly, FG_COLOR, BG_COLOR);
        draw_Line(HUB_X, HUB_Y, rx, ry, FG_COLOR, BG_COLOR);
    }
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
        deg = theta + i * spacing;
        calc_Point_At_Deg(deg, BLADE_LEN, &nx, &ny);
        draw_Line(HUB_X, HUB_Y, nx, ny, FG_COLOR, BG_COLOR);
        oldTipX[i] = nx;
        oldTipY[i] = ny;
    }
}

/* ==================== 7. 角度推進與模式切換 ==================== */
static int map_ADC_To_Step(uint16_t val)
{
    int span = MAX_STEP_DEG - MIN_STEP_DEG;
    return MIN_STEP_DEG + (int)(((uint32_t)val * span) / 4095UL);
}

static void step_Angle(int stepDeg)
{
    theta += dir * stepDeg;

    if (fanMode == MODE_OSC) {
        if (theta >= OSC_MAX_DEG) {
            theta = OSC_MAX_DEG;
            dir = -1;
        } else if (theta <= OSC_MIN_DEG) {
            theta = OSC_MIN_DEG;
            dir = 1;
        }
    } else {
        if (theta >= 180)  theta -= 360;
        if (theta < -180)  theta += 360;
    }
}

static void toggle_Fan_Mode(void)
{
    fanMode = (fanMode == MODE_360) ? MODE_OSC : MODE_360;

    if (fanMode == MODE_OSC) {
        if (theta > OSC_MAX_DEG) {
            theta = OSC_MAX_DEG;
            dir = -1;
        } else if (theta < OSC_MIN_DEG) {
            theta = OSC_MIN_DEG;
            dir = 1;
        }
    }

    clear_LCD();
    render_Windmill_Blades(0);
    update_Status_LEDs();
}

static void reset_Windmill(void)
{
    run = 0;
    dir = 1;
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
        run = 1;
        update_Status_LEDs();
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
    } else if (kDown == 6) {
        toggle_Fan_Mode();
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
            toggle_Fan_Mode();
        }

        Key_Update();
        handle_Keys();

        adcVal = read_ADC_VR1();
        stepDeg = map_ADC_To_Step(adcVal);

        if (run) {
            step_Angle(stepDeg);
            render_Windmill_Blades(1);
        }

        refresh_7Seg_Tick(adcVal);
    }
}