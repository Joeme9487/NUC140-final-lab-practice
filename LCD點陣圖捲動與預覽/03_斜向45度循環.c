/* ============================================================================
 * 專案名稱：LCD 點陣圖斜向 45 度循環捲動與圖片預覽 (Nu-LB-NUC140, C90 相容)
 * 功能說明：
 *   1. 同時維護水平偏移 offsetX (0~127) 與垂直偏移 offsetY (0~63)，每次計時到達
 *      時兩軸同步移動 1 像素，產生斜向 45 度無縫循環捲動效果。
 *   2. 按鍵 4~7 預覽指定圖片 3 秒，期間凍結原本名字的 (offsetX, offsetY) 座標，
 *      3 秒結束後自動從原位置繼續斜向捲動。
 * 按鍵配置：
 *   - 按鍵 1：往左上 45 度捲動 (dirX = -1, dirY = -1)
 *   - 按鍵 2：停止捲動
 *   - 按鍵 3：往右下 45 度捲動 (dirX = +1, dirY = +1)
 *   - 按鍵 4~7：預覽自己 / 助教1 / 助教2 / 老師圖片（3 秒）
 *   - 按鍵 8 / 9：加速 / 減速（PC12~PC14 指示慢/中/快）
 * ============================================================================ */

#include <stdio.h>
#include "NUC100Series.h"
#include "MCU_init.h"
#include "SYS_init.h"
#include "LCD.h"
#include "Scankey.h"

#define LCD_WIDTH     128
#define LCD_HEIGHT    64
#define LCD_PAGES     8
#define LCD_BYTES     (LCD_WIDTH * LCD_PAGES)
#define FRAME_US      10000    /* 主迴圈每圈 10ms */
#define PREVIEW_TICKS 300      /* 300 × 10ms = 3 秒 */

#ifndef GPIO_MODE_OUTPUT
#define GPIO_MODE_OUTPUT GPIO_PMD_OUTPUT
#endif

/* 沿用原本的四張 128x64 點陣圖陣列 (貼入 main.c 時保留原陣列定義並移除此四行) */
extern const unsigned char BMP_MyName[LCD_BYTES];
extern const unsigned char BMP_TA1Name[LCD_BYTES];
extern const unsigned char BMP_TA2Name[LCD_BYTES];
extern const unsigned char BMP_Teacher[LCD_BYTES];

/* ---------------- 狀態變數 ---------------- */
static unsigned char frame[LCD_BYTES];
static const int speedTicks[3] = {16, 8, 3};   /* 慢(160ms) / 中(80ms) / 快(30ms) */

static int offsetX = 0;      /* 水平向右捲動位移 (0~127) */
static int offsetY = 0;      /* 垂直向下捲動位移 (0~63) */
static int dirX = 0;         /* 水平方向：-1=左, 0=停, 1=右 */
static int dirY = 0;         /* 垂直方向：-1=上, 0=停, 1=下 */
static int speed = 1;        /* 速度檔位：0=慢, 1=中, 2=快 */
static int previewKey = 0;   /* 0=正常模式, 4~7=預覽對應圖片 */
static int previewTick = 0;
static int moveTick = 0;
static int needRedraw = 1;

static void updateSpeedLED(void)
{
    PC12 = (speed == 0) ? 0 : 1;
    PC13 = (speed == 1) ? 0 : 1;
    PC14 = (speed == 2) ? 0 : 1;
    PC15 = 1;
}

static uint8_t readKeyEvent(void)
{
    static uint8_t candidate = 0;
    static uint8_t stableKey = 0;
    static uint8_t samples = 0;
    uint8_t raw;

    raw = ScanKey();
    if (raw != candidate) {
        candidate = raw;
        samples = 1;
    } else if (samples < 2) samples++;

    if (samples >= 2 && stableKey != candidate) {
        stableKey = candidate;
        return stableKey;
    }
    return 0;
}

static unsigned char getBmpByte(int bmpId, int idx)
{
    switch (bmpId) {
        case 5:  return BMP_TA1Name[idx];
        case 6:  return BMP_TA2Name[idx];
        case 7:  return BMP_Teacher[idx];
        default: return BMP_MyName[idx];
    }
}

/* 同時套用水平 shiftX 與垂直 shiftY 的 2D 循環捲動繪圖 */
static void drawFrame(void)
{
    int page, x, srcX;
    int bmpId  = (previewKey != 0) ? previewKey : 4;
    int shiftX = (previewKey != 0) ? 0 : offsetX;   /* 預覽時水平歸零置中 */
    int shiftY = (previewKey != 0) ? 0 : offsetY;   /* 預覽時垂直歸零置中 */

    int pageShift = shiftY >> 3;                    /* 垂直整數 page 位移 (0~7) */
    int bitShift  = shiftY & 7;                     /* 垂直 byte 內位元位移 (0~7) */
    int upperPage, prevPage;
    unsigned char upperByte, prevByte;

    for (page = 0; page < LCD_PAGES; page++) {
        upperPage = (page + LCD_PAGES - pageShift) % LCD_PAGES;
        prevPage  = (upperPage + LCD_PAGES - 1) % LCD_PAGES;

        for (x = 0; x < LCD_WIDTH; x++) {
            /* 1. 計算水平循環來源行 */
            srcX = (x + LCD_WIDTH - shiftX) % LCD_WIDTH;

            /* 2. 從該來源行取出垂直對應的上下兩個 byte 進行拼接 */
            upperByte = getBmpByte(bmpId, upperPage * LCD_WIDTH + srcX);
            if (bitShift == 0) {
                frame[page * LCD_WIDTH + x] = upperByte;
            } else {
                prevByte = getBmpByte(bmpId, prevPage * LCD_WIDTH + srcX);
                frame[page * LCD_WIDTH + x] =
                    (unsigned char)((upperByte << bitShift) | (prevByte >> (8 - bitShift)));
            }
        }
    }
    draw_LCD(frame);
}

static void handleKey(uint8_t key)
{
    switch (key) {
        case 1:  /* 左上 45 度 (若要右上則改 dirX = 1, dirY = -1) */
            dirX = -1;
            dirY = -1;
            moveTick = 0;
            break;
        case 2:  /* 停止 */
            dirX = 0;
            dirY = 0;
            break;
        case 3:  /* 右下 45 度 (若要左下則改 dirX = -1, dirY = 1) */
            dirX = 1;
            dirY = 1;
            moveTick = 0;
            break;
        case 4:
        case 5:
        case 6:
        case 7:
            previewKey = key;
            previewTick = 0;
            needRedraw = 1;
            break;
        case 8:
            if (speed < 2) speed++;
            moveTick = 0;
            updateSpeedLED();
            break;
        case 9:
            if (speed > 0) speed--;
            moveTick = 0;
            updateSpeedLED();
            break;
        default:
            break;
    }
}

int main(void)
{
    uint8_t key;

    SYS_Init();
    init_LCD();
    clear_LCD();
    OpenKeyPad();
    GPIO_SetMode(PC, BIT12 | BIT13 | BIT14 | BIT15, GPIO_MODE_OUTPUT);
    updateSpeedLED();

    while (1) {
        key = readKeyEvent();
        if (key != 0) handleKey(key);

        if (previewKey != 0) {
            if (++previewTick >= PREVIEW_TICKS) {
                previewKey = 0;
                moveTick = 0;
                needRedraw = 1;
            }
        } else if (dirX != 0 || dirY != 0) {
            if (++moveTick >= speedTicks[speed]) {
                moveTick = 0;

                /* 同步更新 X 與 Y 位移，形成 45 度斜向移動 */
                if (dirX > 0)      offsetX = (offsetX + 1) % LCD_WIDTH;
                else if (dirX < 0) offsetX = (offsetX + LCD_WIDTH - 1) % LCD_WIDTH;

                if (dirY > 0)      offsetY = (offsetY + 1) % LCD_HEIGHT;
                else if (dirY < 0) offsetY = (offsetY + LCD_HEIGHT - 1) % LCD_HEIGHT;

                needRedraw = 1;
            }
        }

        if (needRedraw) {
            drawFrame();
            needRedraw = 0;
        }

        CLK_SysTickDelay(FRAME_US);
    }
}