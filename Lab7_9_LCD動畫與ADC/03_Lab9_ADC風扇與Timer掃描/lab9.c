//
// Lab9.1  Must have been the wind.
// 基底：ADC_VR1 範例 (ADC7 / PA7 讀取 VR1，Single-Cycle Scan Mode)
//
// 功能：
//   LCD  : 中央畫風扇（外框圓 + 半徑 5 的中心圓 + 5 片三角形扇葉）
//   7SEG : 顯示 ADC 讀到的 VR1 數值（0000 ~ 4095）
//   Key1 : 斷電 -> RGB LED 熄滅，風扇慢慢減速到停止
//   Key2 : 通電 -> RGB LED 白燈，依 VR1 範圍決定目標轉速，轉速慢慢遞增/遞減
//   Key3 : 反轉 -> 切換過程 RGB LED 黃燈（先減速到 0，換方向再慢慢加速），
//                  切換完成後亮綠燈
//
//   VR1      0 ~ 1023 : 慢
//         1024 ~ 2047 : 中
//         2048 ~ 3071 : 快
//         3072 ~ 4095 : 還要更快
//
#include <stdio.h>
#include <string.h>
#include "NUC100Series.h"
#include "MCU_init.h"
#include "SYS_init.h"
#include "LCD.h"
#include "Seven_Segment.h"
#include "Scankey.h"

// 專案的 MCU_init.h 若沒有 ADC 設定，這裡補上
#ifndef ADC_INPUT_MODE
#define ADC_INPUT_MODE        ADC_INPUT_MODE_SINGLE_END
#endif
#ifndef ADC_OPERATION_MODE
#define ADC_OPERATION_MODE    ADC_OPERATION_MODE_SINGLE_CYCLE
#endif
#ifndef ADC_CHANNEL_MASK
#define ADC_CHANNEL_MASK      ADC_CH_7_MASK
#endif

// ---------------- 可調參數 ----------------
#define FRAME_MS        30      // 每一幀 30 ms
#define ACCEL           2       // 每幀轉速變化量（越小加減速越慢）

// 轉速單位：1/8 度 / 幀
#define SPEED_SLOW      40      //  5 度/幀
#define SPEED_MID       96      // 12 度/幀
#define SPEED_FAST      168     // 21 度/幀
#define SPEED_FASTER    256     // 32 度/幀（5 片扇葉，超過 36 度/幀看起來會像倒轉）

// 風扇外型
#define FAN_CX          64
#define FAN_CY          32
#define FAN_OUTER_R     28      // 外框圓
#define FAN_HUB_R       5       // 中心圓（題目要求半徑 5）
#define BLADE_LEN       26      // 扇葉長度（外側兩角到中心的距離）
#define BLADE_HALF_DEG  17      // 扇葉半張角（度），越大扇葉越寬
#define BLADE_NUM       5
#define FAN_START_DEG   (-90)   // 初始一片扇葉朝正上方

// RGB LED (低電位點亮)：PA12 = Blue, PA13 = Green, PA14 = Red
#define LED_OFF()       do { PA12 = 1; PA13 = 1; PA14 = 1; } while (0)
#define LED_GREEN()     do { PA12 = 1; PA13 = 0; PA14 = 1; } while (0)
#define LED_YELLOW()    do { PA12 = 1; PA13 = 0; PA14 = 0; } while (0)
#define LED_WHITE()     do { PA12 = 0; PA13 = 0; PA14 = 0; } while (0)
#define LED_POWER_ON()  LED_WHITE()     // Key2 通電：白燈

// ---------------- 狀態 ----------------
typedef enum { ST_OFF = 0, ST_ON, ST_REVERSE } FanState;

volatile uint8_t  u8ADF;          // ADC 完成旗標（IRQ 設定）
volatile uint32_t g_ms = 0;       // 1 ms 計時（TMR0）
volatile uint16_t g_segValue = 0; // 七段顯示數值，初始 0000

static uint8_t  fb[128 * 8];      // LCD frame buffer（與 LCD.c 的格式相同）

// sin(0~90 度) * 1024
static const int16_t sinTab[91] = {
    0,18,36,54,71,89,107,125,143,160,178,195,213,230,248,265,282,299,316,333,
    350,367,384,400,416,433,449,465,481,496,512,527,543,558,573,587,602,616,630,644,
    658,672,685,698,711,724,737,749,761,773,784,796,807,818,828,839,849,859,868,878,
    887,896,904,912,920,928,935,943,949,956,962,968,974,979,984,989,994,998,1002,1005,
    1008,1011,1014,1016,1018,1020,1022,1023,1023,1024,1024
};

// ---------------- 中斷 ----------------
void ADC_IRQHandler(void)
{
    uint32_t u32Flag;

    // Get ADC conversion finish interrupt flag
    u32Flag = ADC_GET_INT_FLAG(ADC, ADC_ADF_INT);

    if (u32Flag & ADC_ADF_INT)
        u8ADF = 1;

    ADC_CLR_INT_FLAG(ADC, u32Flag);
}

// 1 kHz：計時 + 七段掃描（每次點亮一位，不會因 LCD 更新而閃爍）
void TMR0_IRQHandler(void)
{
    static uint8_t digit = 0;
    uint16_t v = g_segValue;
    uint8_t  n;

    TIMER0->TISR = TIMER_TISR_TIF_Msk;      // 清除中斷旗標
    g_ms++;

    switch (digit) {
        case 0:  n = v % 10;          break;   // 個位（最右）
        case 1:  n = (v / 10) % 10;   break;
        case 2:  n = (v / 100) % 10;  break;
        default: n = (v / 1000) % 10; break;   // 千位（最左）
    }
    CloseSevenSegment();
    ShowSevenSegment(digit, n);
    digit = (digit + 1) & 3;
}

// ---------------- 初始化 ----------------
void Init_ADC(void)
{
    // ADC clock = HXT(12MHz) / 1，PA7 設為 ADC7（不依賴 MCU_init.h）
    SYS_UnlockReg();
    CLK_EnableModuleClock(ADC_MODULE);
    CLK_SetModuleClock(ADC_MODULE, CLK_CLKSEL1_ADC_S_HXT, CLK_CLKDIV_ADC(1));
    SYS_LockReg();
    GPIO_SetMode(PA, BIT7, GPIO_MODE_INPUT);
    SYS->GPA_MFP |= (1UL << 7);             // PA7 -> ADC7

    ADC_Open(ADC, ADC_INPUT_MODE, ADC_OPERATION_MODE, ADC_CHANNEL_MASK);
    ADC_POWER_ON(ADC);
    ADC_EnableInt(ADC, ADC_ADF_INT);
    NVIC_EnableIRQ(ADC_IRQn);
}

void Init_Timer0(void)
{
    SYS_UnlockReg();
    CLK_EnableModuleClock(TMR0_MODULE);
    CLK_SetModuleClock(TMR0_MODULE, CLK_CLKSEL1_TMR0_S_HXT, 0);
    SYS_LockReg();

    // 12MHz / 12000 = 1 kHz（直接寫暫存器，不需要 timer.c）
    TIMER0->TCSR  = TIMER_PERIODIC_MODE | TIMER_TCSR_IE_Msk;
    TIMER0->TCMPR = 12000;
    NVIC_EnableIRQ(TMR0_IRQn);
    TIMER0->TCSR |= TIMER_TCSR_CEN_Msk;
}

void Init_RGBLED(void)
{
    GPIO_SetMode(PA, BIT12 | BIT13 | BIT14, GPIO_MODE_OUTPUT);
    LED_OFF();
}

// ---------------- ADC ----------------
uint32_t Read_VR1(void)
{
    uint32_t timeout = 200000;

    u8ADF = 0;
    ADC_START_CONV(ADC);
    while (u8ADF == 0 && --timeout);        // 加 timeout，避免 ADC 沒動作時卡死
    return ADC_GET_CONVERSION_DATA(ADC, 7) & 0xFFF;
}

int16_t TargetSpeed(uint32_t adc)
{
    if (adc < 1024) return SPEED_SLOW;
    if (adc < 2048) return SPEED_MID;
    if (adc < 3072) return SPEED_FAST;
    return SPEED_FASTER;
}

// ---------------- 繪圖（畫在 frame buffer）----------------
static int16_t iSin(int16_t deg)
{
    deg %= 360;
    if (deg < 0) deg += 360;
    if (deg <= 90)  return  sinTab[deg];
    if (deg <= 180) return  sinTab[180 - deg];
    if (deg <= 270) return -sinTab[deg - 180];
    return -sinTab[360 - deg];
}
static int16_t iCos(int16_t deg) { return iSin(deg + 90); }

static void fbPixel(int16_t x, int16_t y)
{
    if (x < 0 || x >= 128 || y < 0 || y >= 64) return;
    fb[x + (y >> 3) * 128] |= (uint8_t)(1 << (y & 7));
}

static void fbLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1)
{
    int16_t dx = (x1 > x0) ? (x1 - x0) : (x0 - x1);
    int16_t dy = (y1 > y0) ? (y0 - y1) : (y1 - y0);   // 負值
    int16_t sx = (x0 < x1) ? 1 : -1;
    int16_t sy = (y0 < y1) ? 1 : -1;
    int16_t err = dx + dy, e2;

    for (;;) {
        fbPixel(x0, y0);
        if (x0 == x1 && y0 == y1) break;
        e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

static void fbCircle(int16_t xc, int16_t yc, int16_t r)
{
    int16_t x = r, y = 0, err = 1 - r;

    while (x >= y) {
        fbPixel(xc + x, yc + y); fbPixel(xc - x, yc + y);
        fbPixel(xc + x, yc - y); fbPixel(xc - x, yc - y);
        fbPixel(xc + y, yc + x); fbPixel(xc - y, yc + x);
        fbPixel(xc + y, yc - x); fbPixel(xc - y, yc - x);
        y++;
        if (err < 0) err += 2 * y + 1;
        else { x--; err += 2 * (y - x) + 1; }
    }
}

// angle 單位：度
void DrawFan(int16_t angle)
{
    int16_t k, a1, a2, x1, y1, x2, y2;

    memset(fb, 0, sizeof(fb));
    fbCircle(FAN_CX, FAN_CY, FAN_OUTER_R);
    fbCircle(FAN_CX, FAN_CY, FAN_HUB_R);

    for (k = 0; k < BLADE_NUM; k++) {
        a1 = angle + FAN_START_DEG + k * (360 / BLADE_NUM) - BLADE_HALF_DEG;
        a2 = angle + FAN_START_DEG + k * (360 / BLADE_NUM) + BLADE_HALF_DEG;
        x1 = FAN_CX + (BLADE_LEN * iCos(a1)) / 1024;
        y1 = FAN_CY + (BLADE_LEN * iSin(a1)) / 1024;
        x2 = FAN_CX + (BLADE_LEN * iCos(a2)) / 1024;
        y2 = FAN_CY + (BLADE_LEN * iSin(a2)) / 1024;
        // 三角形：中心 -> 外點1 -> 外點2 -> 中心
        fbLine(FAN_CX, FAN_CY, x1, y1);
        fbLine(x1, y1, x2, y2);
        fbLine(x2, y2, FAN_CX, FAN_CY);
    }
    draw_LCD(fb);
}

// ---------------- main ----------------
int32_t main(void)
{
    FanState state = ST_OFF;
    uint8_t  key, lastKey = 0;
    uint8_t  reversePhase = 0;      // 0: 減速中, 1: 換向後加速中
    int16_t  speed = 0;             // 目前轉速 (1/8 度/幀)
    int16_t  target = 0;
    int8_t   dir = 1;               // 1 / -1
    int32_t  angle = 0;             // 1/8 度
    uint32_t adc, lastFrame;

    SYS_Init();
    init_LCD();
    clear_LCD();
    OpenSevenSegment();
    OpenKeyPad();
    Init_RGBLED();
    Init_ADC();
    Init_Timer0();

    DrawFan(0);                     // 初始：斷電、風扇靜止
    lastFrame = g_ms;

    while (1) {
        // ---- 固定幀率 ----
        while ((uint32_t)(g_ms - lastFrame) < FRAME_MS);
        lastFrame = g_ms;

        // ---- ADC -> 七段 ----
        adc = Read_VR1();
        g_segValue = (uint16_t)adc;

        // ---- 按鍵（只在按下瞬間觸發）----
        key = ScanKey();
        if (key != lastKey && key != 0) {
            if (key == 1) {                         // 斷電
                state = ST_OFF;
                LED_OFF();
            } else if (key == 2) {                  // 通電
                if (state == ST_OFF) {
                    state = ST_ON;
                    LED_POWER_ON();
                }
            } else if (key == 3) {                  // 反轉
                if (state == ST_ON) {
                    state = ST_REVERSE;
                    reversePhase = 0;
                    LED_YELLOW();               // 切換中：黃燈
                }
            }
        }
        lastKey = key;

        // ---- 決定目標轉速 ----
        switch (state) {
            case ST_OFF:
                target = 0;
                break;
            case ST_ON:
                target = TargetSpeed(adc);
                break;
            case ST_REVERSE:
                if (reversePhase == 0) {
                    target = 0;
                    if (speed == 0) {               // 已停下 -> 換方向
                        dir = -dir;
                        reversePhase = 1;
                    }
                }
                if (reversePhase == 1) {
                    target = TargetSpeed(adc);
                    if (speed == target) {          // 切換完成 -> 綠燈
                        state = ST_ON;
                        LED_GREEN();
                    }
                }
                break;
        }

        // ---- 轉速慢慢逼近目標 ----
        if (speed < target) {
            speed += ACCEL;
            if (speed > target) speed = target;
        } else if (speed > target) {
            speed -= ACCEL;
            if (speed < target) speed = target;
        }

        // ---- 更新角度並重畫 ----
        if (speed != 0) {
            angle += dir * speed;
            angle %= (360 * 8);
            if (angle < 0) angle += 360 * 8;
            DrawFan((int16_t)(angle / 8));
        }
    }
}