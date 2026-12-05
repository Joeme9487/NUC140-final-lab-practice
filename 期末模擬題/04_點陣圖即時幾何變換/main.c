/* ============================================================================
 * 專案名稱：期末考模擬題 4 - 點陣圖即時幾何變換器
 * 硬體平台：Nu-LB-NUC140 (Keil ARMCC C90 相容)
 * ----------------------------------------------------------------------------
 * 【功能說明】
 *   1. 操作 128x64 Page-Major 點陣畫布（8 pages x 128 cols = 1024 bytes）。
 *   2. 支援水平無縫循環捲動（左移、停止、右移）與三段速度調整。
 *   3. 支援三種即時幾何與色彩特效（可同時疊加）：
 *      - 水平鏡像（Mirror X）：左右顛倒映射 (127 - x)。
 *      - 垂直鏡像（Mirror Y）：上下顛倒映射 (7 - page) 且同步執行 Byte 內 8-bit 反轉。
 *      - 反白顯示（Invert）  ：黑白像素反轉 (~byte)。
 * ----------------------------------------------------------------------------
 * 【按鍵與周邊配置】
 *   - Key 1 / Key 2 / Key 3：向左捲動 / 停止 / 向右捲動
 *   - Key 4 / Key 5 / Key 6：切換 水平鏡像 / 垂直鏡像 / 反白顯示
 *   - Key 7                ：重置所有位移與特效回初始狀態
 *   - Key 8 / Key 9        ：捲動 加速 / 減速
 *   - PB15 (預留)          ：板載外部中斷按鈕（取消註解可作為一鍵重置鍵）
 *   - 板載 LED (PC12~PC15) ：PC12=水平鏡像、PC13=垂直鏡像、PC14=反白、PC15=捲動中
 * ============================================================================ */

#include <stdint.h>
#include "NUC100Series.h"
#include "MCU_init.h"
#include "SYS_init.h"
#include "LCD.h"
#include "Scankey.h"

/* ==================== 1. 參數設定區 ==================== */
#define LCD_WIDTH     128
#define LCD_PAGES     8
#define LCD_BYTES     (LCD_WIDTH * LCD_PAGES)
#define FRAME_US      10000     /* 主迴圈固定心跳 10ms */

#ifndef GPIO_MODE_OUTPUT
#define GPIO_MODE_OUTPUT GPIO_PMD_OUTPUT
#endif

/* ==================== 2. 畫布與狀態變數 ==================== */
static unsigned char srcBmp[LCD_BYTES];       /* 來源圖檔緩衝區 */
static unsigned char frame[LCD_BYTES];        /* 輸出至 LCD 的顯示緩衝區 */
static const int speedTicks[3] = {12, 6, 2};  /* 慢(120ms) / 中(60ms) / 快(20ms) */

static int offsetX = 0;       /* 水平循環位移 (0~127) */
static int dirX = 0;          /* 移動方向：-1=左, 0=停, 1=右 */
static int speed = 1;         /* 速度檔位：0~2 */

static int mirrorX = 0;       /* 1 = 開啟水平鏡像 */
static int mirrorY = 0;       /* 1 = 開啟垂直鏡像 (含 bit0~bit7 反轉) */
static int invertColor = 0;   /* 1 = 開啟反白模式 */
static int needRedraw = 1;    /* 1 = 畫面有變更，本圈需刷新 LCD */

/* [PB15 中斷預留旗標] */
static volatile uint8_t pb15_event = 0;

/* ==================== 3. PB15 外部中斷模組（需要時取消註解） ==================== */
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

/* ==================== 4. 硬體驅動與位元運算模組 ==================== */

/* 更新四顆 LED 狀態指示（低電位點亮：0 亮、1 滅） */
static void update_Status_LEDs(void)
{
    PC12 = mirrorX     ? 0 : 1;   /* 燈 1：水平鏡像指示 */
    PC13 = mirrorY     ? 0 : 1;   /* 燈 2：垂直鏡像指示 */
    PC14 = invertColor ? 0 : 1;   /* 燈 3：反白模式指示 */
    PC15 = (dirX != 0) ? 0 : 1;   /* 燈 4：正在捲動指示 */
}

/* 按鍵消抖與單次邊緣偵測（20ms 穩定確認） */
static uint8_t read_Key_Event(void)
{
    static uint8_t candidate = 0;
    static uint8_t stableKey = 0;
    static uint8_t samples = 0;
    uint8_t raw;

    raw = ScanKey();
    if (raw != candidate) {
        candidate = raw;
        samples = 1;
    } else if (samples < 2) {
        samples++;
    }

    if (samples >= 2 && stableKey != candidate) {
        stableKey = candidate;
        return stableKey;
    }
    return 0;
}

/* 將單一 Byte 的 8 個位元頭尾反轉 (bit0 <-> bit7, bit1 <-> bit6...)，用於垂直鏡像 */
static unsigned char reverse_Byte(unsigned char b)
{
    unsigned char res = 0;
    int i;
    for (i = 0; i < 8; i++) {
        res = (unsigned char)((res << 1) | (b & 0x01U));
        b >>= 1;
    }
    return res;
}

/* 產生測試用不對稱圖案（考試時若有老師提供的 BMP_MyName，可直接替換 get_Src_Byte） */
static void init_Source_Bmp(void)
{
    int p, x, y;
    for (p = 0; p < LCD_PAGES; p++) {
        for (x = 0; x < LCD_WIDTH; x++) {
            srcBmp[p * LCD_WIDTH + x] = 0x00;
        }
    }
    /* 在左上與中央畫出不對稱階梯箭頭，方便驗證水平/垂直鏡像效果 */
    for (x = 20; x < 90; x++) {
        for (y = 12; y < 52; y++) {
            if ((x < 35) || (y >= 12 && y <= 18) || (y >= 28 && y <= 34 && x < 70)) {
                srcBmp[(y >> 3) * LCD_WIDTH + x] |= (unsigned char)(1U << (y & 7));
            }
        }
    }
}

/* 讀取來源圖檔資料（考試換圖只需改這一行） */
static unsigned char get_Src_Byte(int idx)
{
    return srcBmp[idx];
}

/* ==================== 5. 幾何變換與繪圖管線 ==================== */

/* 依序套用：水平捲動 -> 水平鏡像 -> 垂直鏡像(含位元反轉) -> 反白 -> 輸出 LCD */
static void render_Frame(void)
{
    int page, x;
    int scrolledX, finalX, finalPage;
    unsigned char pixelByte;

    for (page = 0; page < LCD_PAGES; page++) {
        /* 1. 垂直鏡像：Page 索引上下對調 (0<->7, 1<->6...) */
        finalPage = mirrorY ? (LCD_PAGES - 1 - page) : page;

        for (x = 0; x < LCD_WIDTH; x++) {
            /* 2. 水平循環捲動 */
            scrolledX = (x + LCD_WIDTH - offsetX) % LCD_WIDTH;

            /* 3. 水平鏡像：行索引左右對調 (0<->127) */
            finalX = mirrorX ? (LCD_WIDTH - 1 - scrolledX) : scrolledX;

            pixelByte = get_Src_Byte(finalPage * LCD_WIDTH + finalX);

            /* 4. 垂直鏡像必須同時反轉 Byte 內部的 8 個垂直像素 */
            if (mirrorY) {
                pixelByte = reverse_Byte(pixelByte);
            }

            /* 5. 反白特效 */
            if (invertColor) {
                pixelByte = (unsigned char)(~pixelByte);
            }

            frame[page * LCD_WIDTH + x] = pixelByte;
        }
    }
    draw_LCD(frame);
}

/* ==================== 6. 按鍵與狀態控制模組 ==================== */

static void reset_Transform(void)
{
    offsetX = 0;
    dirX = 0;
    speed = 1;
    mirrorX = 0;
    mirrorY = 0;
    invertColor = 0;
    needRedraw = 1;
    update_Status_LEDs();
}

static void handle_Key(uint8_t key)
{
    switch (key) {
        case 1:  /* 向左捲動 */
            dirX = -1;
            update_Status_LEDs();
            break;
        case 2:  /* 停止捲動 */
            dirX = 0;
            update_Status_LEDs();
            break;
        case 3:  /* 向右捲動 */
            dirX = 1;
            update_Status_LEDs();
            break;
        case 4:  /* 切換水平鏡像 */
            mirrorX ^= 1;
            needRedraw = 1;
            update_Status_LEDs();
            break;
        case 5:  /* 切換垂直鏡像 */
            mirrorY ^= 1;
            needRedraw = 1;
            update_Status_LEDs();
            break;
        case 6:  /* 切換反白顯示 */
            invertColor ^= 1;
            needRedraw = 1;
            update_Status_LEDs();
            break;
        case 7:  /* 全部重置 */
            reset_Transform();
            break;
        case 8:  /* 加速 */
            if (speed < 2) speed++;
            break;
        case 9:  /* 減速 */
            if (speed > 0) speed--;
            break;
        default:
            break;
    }
}

/* ==================== 7. 主程式 ==================== */
int main(void)
{
    uint8_t key;
    int moveTick = 0;

    SYS_Init();
    init_LCD();
    clear_LCD();
    OpenKeyPad();
    GPIO_SetMode(PC, BIT12 | BIT13 | BIT14 | BIT15, GPIO_MODE_OUTPUT);

    /* 若考題要求使用 PB15 外部中斷，取消下方這行註解即可 */
    /* init_PB15_Interrupt(); */

    init_Source_Bmp();
    reset_Transform();

    while (1) {
        /* 檢查 PB15 中斷事件（範例動作：一鍵重置所有幾何變換） */
        if (pb15_event) {
            pb15_event = 0;
            reset_Transform();
        }

        key = read_Key_Event();
        if (key != 0) {
            handle_Key(key);
        }

        if (dirX != 0) {
            if (++moveTick >= speedTicks[speed]) {
                moveTick = 0;
                if (dirX > 0) offsetX = (offsetX + 1) % LCD_WIDTH;
                else         offsetX = (offsetX + LCD_WIDTH - 1) % LCD_WIDTH;
                needRedraw = 1;
            }
        }

        if (needRedraw) {
            render_Frame();
            needRedraw = 0;
        }

        CLK_SysTickDelay(FRAME_US);
    }
}