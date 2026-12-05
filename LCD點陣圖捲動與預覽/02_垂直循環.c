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

/* 此處沿用原本的 BMP_MyName, BMP_TA1Name, BMP_TA2Name, BMP_Teacher 陣列 (各 1024 bytes) */
extern const unsigned char BMP_MyName[LCD_BYTES];
extern const unsigned char BMP_TA1Name[LCD_BYTES];
extern const unsigned char BMP_TA2Name[LCD_BYTES];
extern const unsigned char BMP_Teacher[LCD_BYTES];

/* ---------------- 狀態變數 ---------------- */
static unsigned char frame[LCD_BYTES];
static const int speedTicks[3] = {16, 8, 3};   /* 慢(160ms) / 中(80ms) / 快(30ms) */

static int offsetY = 0;      /* 垂直向下捲動位移 (0~63) */
static int dir = 0;          /* 移動方向：-1=上移, 0=停止, 1=下移 */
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

/* 垂直循環捲動繪圖：依 shiftY 拆解整數 page 與零頭 bit 後拼接 */
static void drawFrame(void)
{
    int page, x;
    int bmpId = (previewKey != 0) ? previewKey : 4;
    int shiftY = (previewKey != 0) ? 0 : offsetY;   /* 預覽時固定歸零置中 */

    int pageShift = shiftY >> 3;                    /* 整數 page 位移 (0~7) */
    int bitShift  = shiftY & 7;                     /* byte 內位元位移 (0~7) */
    int upperPage, prevPage;
    unsigned char upperByte, prevByte;

    for (page = 0; page < LCD_PAGES; page++) {
        upperPage = (page + LCD_PAGES - pageShift) % LCD_PAGES;
        prevPage  = (upperPage + LCD_PAGES - 1) % LCD_PAGES;

        for (x = 0; x < LCD_WIDTH; x++) {
            upperByte = getBmpByte(bmpId, upperPage * LCD_WIDTH + x);

            if (bitShift == 0) {
                /* 剛好對齊 page 邊界時不用移位，直接複製整顆 byte */
                frame[page * LCD_WIDTH + x] = upperByte;
            } else {
                prevByte = getBmpByte(bmpId, prevPage * LCD_WIDTH + x);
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
        case 1:  /* 向上捲動 */
            dir = -1;
            moveTick = 0;
            break;
        case 2:  /* 停止 */
            dir = 0;
            break;
        case 3:  /* 向下捲動 */
            dir = 1;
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
        } else if (dir != 0) {
            if (++moveTick >= speedTicks[speed]) {
                moveTick = 0;
                if (dir > 0) offsetY = (offsetY + 1) % LCD_HEIGHT;
                else         offsetY = (offsetY + LCD_HEIGHT - 1) % LCD_HEIGHT;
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