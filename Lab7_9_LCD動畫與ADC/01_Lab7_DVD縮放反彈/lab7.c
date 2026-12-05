#include <stdio.h>
#include <string.h>
#include "NUC100Series.h"
#include "MCU_init.h"
#include "SYS_init.h"
#include "LCD.h"
#include "Scankey.h"

#ifndef LCD_Xmax
#define LCD_Xmax 128
#endif
#ifndef LCD_Ymax
#define LCD_Ymax 64
#endif

#define BMP_SIZE   32
#define FRAME_US   20000     // 每一幀的延遲時間 20ms

// DVD 圖 32x32 (Bmp2asm 產生 : 4 個 page x 32 行, 每個 byte = 垂直 8 點, D0 為最上方)
unsigned char bmpDVD[BMP_SIZE * BMP_SIZE / 8] = {
    0x00,0x00,0x00,0x78,0x78,0x78,0x78,0x78,0xF8,0xF8,0xF8,0xF8,0xF8,0xF8,0x80,0x00,
    0x00,0x00,0x80,0xE0,0xF8,0xF8,0x78,0x78,0x78,0x78,0x78,0x78,0xF0,0xE0,0x80,0x00,
    0x00,0x80,0xFF,0xFF,0xFF,0x80,0xC0,0xC0,0xF0,0xFF,0x7F,0x0F,0x07,0xFF,0xFF,0xE0,
    0xFC,0xFC,0x3F,0x0F,0x03,0xFC,0xFF,0xFF,0x81,0x80,0xC0,0xE0,0xFF,0x7F,0x1F,0x00,
    0x00,0x03,0x83,0x83,0x83,0xC3,0xC3,0xC3,0xC1,0xC0,0xC0,0xC0,0xC0,0xE0,0xFF,0xE7,
    0xC1,0xC1,0xC0,0xC0,0xC0,0xC3,0xC3,0xC3,0xC3,0x83,0x83,0x01,0x01,0x00,0x00,0x00,
    0x02,0x07,0x07,0x0F,0x0F,0x0F,0x1F,0x1F,0x1F,0x1F,0x1F,0x19,0x19,0x18,0x18,0x19,
    0x19,0x19,0x1F,0x1F,0x1F,0x1F,0x1F,0x1F,0x0F,0x0F,0x0F,0x07,0x07,0x00,0x00,0x00,
};

// ---------------- RGB LED (6.2) ----------------
// Nu-LB-NUC140 : PA12 = 藍, PA13 = 綠, PA14 = 紅, 低電位點亮
#define COLOR_NUM 6
static const unsigned char colorTable[COLOR_NUM][3] = {   // {R, G, B}, 1 = 亮
    {0, 0, 1},   // 藍
    {0, 1, 1},   // 青
    {0, 1, 0},   // 綠
    {1, 1, 0},   // 黃
    {1, 0, 0},   // 紅
    {1, 0, 1},   // 紫
};

static void initRGB(void)
{
    GPIO_SetMode(PA, BIT12 | BIT13 | BIT14, GPIO_PMD_OUTPUT);
}

static void setRGB(int idx)
{
    PA14 = !colorTable[idx][0];   // 紅
    PA13 = !colorTable[idx][1];   // 綠
    PA12 = !colorTable[idx][2];   // 藍
}

// ---------------- [7.1] 縮放 / 上下翻轉 ----------------
static const int sizeTable[3] = {24, 32, 48};

static unsigned char frame[LCD_Xmax * LCD_Ymax / 8];   // 128x64 畫面緩衝區

// 取得來源圖 (sx, sy) 這一點的像素值
static int srcPixel(int sx, int sy)
{
    return (bmpDVD[(sy >> 3) * BMP_SIZE + sx] >> (sy & 7)) & 0x01;
}

// 在 frame buffer 上畫一個點 (超出範圍則忽略)
static void setPixel(int px, int py)
{
    if (px < 0 || px >= LCD_Xmax || py < 0 || py >= LCD_Ymax) return;
    frame[(py >> 3) * LCD_Xmax + px] |= (unsigned char)(1 << (py & 7));
}

// 把 32x32 點陣圖縮放成 s x s, 左上角放在 (x0, y0); flip = 1 時上下翻轉
static void drawScaled(int x0, int y0, int s, int flip)
{
    int tx, ty, sx, sy, row;
    for (ty = 0; ty < s; ty++) {
        row = flip ? (s - 1 - ty) : ty;          // 上下翻轉時由下往上取列
        sy  = row * BMP_SIZE / s;                // 目標列 → 對應的來源列
        for (tx = 0; tx < s; tx++) {
            sx = tx * BMP_SIZE / s;              // 目標行 → 對應的來源行
            if (srcPixel(sx, sy))
                setPixel(x0 + tx, y0 + ty);
        }
    }
}

// ---------------- 狀態 ----------------
static int x, y;            // DVD 圖左上角座標
static int dx, dy;          // 移動方向 (+1 / -1), 0 表示尚未開始移動
static int paused;          // 1 = 暫停
static int colorIdx;        // 目前 LED 顏色索引
static int needRedraw;      // 1 = 需要重繪畫面
static int sizeIdx;         // [7.1] 0:24  1:32  2:48
static int size;            // [7.1] 目前邊長
static int flipV;           // [7.1] 1 = 上下翻轉

static void drawDVD(void)
{
    memset(frame, 0x00, sizeof(frame));      // 清空緩衝區
    drawScaled(x, y, size, flipV);          // 畫 DVD
    draw_LCD(frame);                        // 整張送到 LCD
}

// [7.1] 把座標限制在畫面範圍內
static void clampPos(void)
{
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x > LCD_Xmax - size) x = LCD_Xmax - size;
    if (y > LCD_Ymax - size) y = LCD_Ymax - size;
}

// [7.1] 切換尺寸 : 以圖案中心為基準縮放, 並確保不超出畫面
static void setSize(int idx)
{
    int cx = x + size / 2;
    int cy = y + size / 2;
    sizeIdx = idx;
    size = sizeTable[sizeIdx];
    x = cx - size / 2;
    y = cy - size / 2;
    clampPos();
    needRedraw = 1;
}

static void resetState(void)
{
    sizeIdx = 1;                        // [7.1] 預設 32x32
    size = sizeTable[sizeIdx];
    flipV = 0;                          // [7.1] 不翻轉
    x = (LCD_Xmax - size) / 2;          // 置中
    y = (LCD_Ymax - size) / 2;
    dx = 0;                             // 一開始靜止
    dy = 0;
    paused = 0;
    colorIdx = 0;                       // 初始顏色
    setRGB(colorIdx);
    needRedraw = 1;
}

static void setDir(int ndx, int ndy)
{
    dx = ndx;
    dy = ndy;
    paused = 0;                         // 按方向鍵即開始 / 繼續移動
}

static void handleKey(int key)
{
    switch (key) {
        case 1: setDir(-1, -1); break;  // 左上
        case 3: setDir( 1, -1); break;  // 右上
        case 7: setDir(-1,  1); break;  // 左下
        case 9: setDir( 1,  1); break;  // 右下
        case 2: paused = !paused; break;  // S : 暫停 / 繼續 (保留目前的移動方向)
        case 5: resetState();   break;  // R : 重置回初始狀態
        case 4: if (sizeIdx > 0) setSize(sizeIdx - 1); break;   // [7.1] - : 縮小
        case 6: if (sizeIdx < 2) setSize(sizeIdx + 1); break;   // [7.1] + : 放大
        default: break;
    }
}

// 移動一步 + 碰壁反彈, 碰到邊界時回傳 1
// [7.1] 邊界改用目前的 size, 不再固定為 32
static int moveStep(void)
{
    int hit = 0;

    x += dx;
    y += dy;

    if (x <= 0)                    { x = 0;                 dx =  1; hit = 1; }
    else if (x >= LCD_Xmax - size) { x = LCD_Xmax - size;   dx = -1; hit = 1; }

    if (y <= 0)                    { y = 0;                 dy =  1; hit = 1; }
    else if (y >= LCD_Ymax - size) { y = LCD_Ymax - size;   dy = -1; hit = 1; }

    return hit;     // 只要碰壁 (X、Y 任一方向) 就回傳 1
}

int main(void)
{
    int key, lastKey = 0;

    SYS_Init();
    init_LCD();
    clear_LCD();
    OpenKeyPad();
    initRGB();

    resetState();

    while (1) {
        // 按鍵 : 只在按下的瞬間觸發一次
        key = ScanKey();
        if (key != 0 && key != lastKey)
            handleKey(key);
        lastKey = key;

        // 移動
        if (!paused && (dx != 0 || dy != 0)) {
            if (moveStep()) {
                colorIdx = (colorIdx + 1) % COLOR_NUM;   // 碰壁 → 換顏色 (6.2)
                setRGB(colorIdx);
                flipV ^= 1;                              // 碰壁 → 上下翻轉 (7.1), 每碰一次切換一次
            }
            needRedraw = 1;
        }

        // 有變動才重繪
        if (needRedraw) {
            drawDVD();
            needRedraw = 0;
        }

        CLK_SysTickDelay(FRAME_US);
    }
}