// Lab8.1 雷達，啟動!  (NUC140)
// Key1 啟動  Key2 關閉回初始  Key3 隨機替換雷達點
#include <stdlib.h>
#include <math.h>
#include "NUC100Series.h"
#include "MCU_init.h"
#include "SYS_init.h"
#include "LCD.h"
#include "Draw2D.h"
#include "Scankey.h"

#define PI   3.14159265
#define X0   64
#define Y0   32
#define R    30
#define N    5        // 雷達點數量
#define STEP 2        // 每格前進角度
#define DT   30000    // 每格 30 ms → 一圈約 5.4 秒
#define SHOW 33       // 33 x 30 ms ≈ 1 秒
#define FG   0xFFFF
#define BG   0x0000

int px[N] = {50, 78, 85, 58, 40}, py[N] = {20, 15, 40, 50, 35};  // 初始雷達點
int timer[N];
float ang[N];

void radar(void)      // 圓 + 十字
{
    draw_Circle(X0, Y0, R, FG, BG);
    draw_Line(X0 - R, Y0, X0 + R, Y0, FG, BG);
    draw_Line(X0, Y0 - R, X0, Y0 + R, FG, BG);
}

void init_screen(void)
{
    clear_LCD();
    radar();
    draw_Triangle(0, 0, 9, 0, 0, 9, FG, BG);
    draw_Triangle(127, 0, 118, 0, 127, 9, FG, BG);
    draw_Triangle(0, 63, 9, 63, 0, 54, FG, BG);
    draw_Triangle(127, 63, 118, 63, 127, 54, FG, BG);
}

void dot(int i, int c) { fill_Rectangle(px[i], py[i], px[i] + 1, py[i] + 1, c, BG); }

void calc_angle(void)  // 依掃描線公式反推每個點的角度，並清除顯示計時
{
    int i;
    for (i = 0; i < N; i++) {
        ang[i] = atan2(px[i] + 0.5 - X0, Y0 - py[i] - 0.5) * 180 / PI;
        if (ang[i] < 0) ang[i] += 360;
        timer[i] = 0;
    }
}

int main(void)
{
    int i, key, last = 0, run = 0, theta = 0, beep = 0, ox = X0, oy = Y0, nx, ny;
    unsigned int count = 0;
    float d;

    SYS_Init();
    init_LCD();
    OpenKeyPad();
    GPIO_SetMode(PB, BIT11, GPIO_PMD_OUTPUT);
    PB11 = 1;                                   // 蜂鳴器關
    calc_angle();
    init_screen();

    while (1) {
        count++;
        key = ScanKey();
        if (key != last) {                      // 只在按下瞬間觸發
            if (key == 1 && !run) { run = 1; theta = 0; ox = X0; oy = Y0; }
            if (key == 2) { run = 0; beep = 0; PB11 = 1; calc_angle(); init_screen(); }
            if (key == 3) {
                srand(count);
                for (i = 0; i < N; i++) {
                    if (timer[i]) dot(i, BG);   // 舊點不再顯示
                    do {
                        px[i] = X0 - R + rand() % (2 * R);
                        py[i] = Y0 - R + rand() % (2 * R);
                    } while ((px[i] - X0) * (px[i] - X0) + (py[i] - Y0) * (py[i] - Y0) > (R - 3) * (R - 3));
                }
                calc_angle();
                radar();
            }
        }
        last = key;
        if (beep && --beep == 0) PB11 = 1;

        if (run) {
            draw_Line(ox, oy, X0, Y0, BG, BG);  // 擦舊線
            for (i = 0; i < N; i++) {
                if (timer[i] && --timer[i] == 0) dot(i, BG);   // 1 秒到，點消失
                d = theta - ang[i];
                if (d < 0) d += 360;
                if (d < STEP && !timer[i]) { timer[i] = SHOW; beep = 2; PB11 = 0; }  // 掃到點
            }
            radar();                            // 補回被擦到的圓與十字
            for (i = 0; i < N; i++) if (timer[i]) dot(i, FG);
            nx = X0 + R * sin(theta * PI / 180) + 0.5;  // 0 度 = 北方
            ny = Y0 - R * cos(theta * PI / 180) + 0.5;
            draw_Line(nx, ny, X0, Y0, FG, BG);  // 畫新線
            ox = nx; oy = ny;
            theta = (theta + STEP) % 360;       // 順時鐘
        }
        CLK_SysTickDelay(DT);
    }
}