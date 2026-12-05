/* ============================================================================
 * 專案名稱：Lab8.1 雷達掃描矩形外框（支援按鍵切換 360度 / ±60度扇形 + 扇形目標限制及 PB15 中斷）
 * 硬體平台：Nu-LB-NUC140 (Keil ARMCC C90 相容)
 * 角度定義：正上方（北）= 0 度，順時針為正（+），逆時針為負（-）
 * 按鍵配置：
 *   - Key 1：啟動雷達掃描
 *   - Key 2：停止並重置回初始畫面
 *   - Key 3：隨機重新生成雷達目標點（扇形模式下僅生成於 -60° ~ +60° 內）
 *   - Key 4：切換掃描模式（左右 60 度扇形來回掃描 <-> 360 度順時針旋轉）
 * ============================================================================ */

#include <stdlib.h>
#include <math.h>
#include "NUC100Series.h"
#include "MCU_init.h"
#include "SYS_init.h"
#include "LCD.h"
#include "Draw2D.h"
#include "Scankey.h"

/* ---------------- 1. 參數設定區 ---------------- */
#define MODE_360      0
#define MODE_SECTOR   1

#define SCAN_MIN_DEG  (-60)         /* 扇形左邊界角度（正上方為 0 度） */
#define SCAN_MAX_DEG  60            /* 扇形右邊界角度 */

#define PI            3.14159265
#define X0            64            /* 雷達中心 X */
#define Y0            32            /* 雷達中心 Y */
#define HALF_W        55            /* 55 長方形，30 正方形 */
#define HALF_H        30            /* 半高 */
#define N             5             /* 雷達目標點數量 */
#define STEP          2             /* 每次移動角度（度） */
#define DT            30000         /* 主迴圈心跳 30 ms */
#define SHOW          33            /* 目標亮起時間：33 × 30 ms ≈ 1 秒 */
#define FG            0xFFFF
#define BG            0x0000

/* 1：PB15 切換外框。0：PB15 切換掃描模式。 */
#define PB15_SWITCH_FRAME 1
#define SQUARE_HALF_W     30

/* ---------------- 全域狀態變數 ---------------- */
static volatile uint32_t pb15_events = 0;
#if PB15_SWITCH_FRAME
static int radar_half_width = HALF_W;
#define CURRENT_HALF_W radar_half_width
#else
#define CURRENT_HALF_W HALF_W
#endif
/* 初始 5 個目標點皆位於正上方 ±60 度扇形區內 */
static int px[N] = {50, 78, 64, 54, 74};
static int py[N] = {20, 15, 10, 12, 22};
static int timer[N];
static float ang[N];

static int scan_mode = MODE_SECTOR; /* 預設為 ±60 度扇形模式，可按 Key 4 切換 */
static int run = 0;                 /* 1 = 掃描中, 0 = 停止 */
static int theta = 0;               /* 目前掃描線角度（度） */
static int dir = 1;                 /* 旋轉方向：+1 = 順時針(右), -1 = 逆時針(左) */
static int ox = X0;                 /* 上一幀掃描線終點 X */
static int oy = Y0;                 /* 上一幀掃描線終點 Y */
static int beep = 0;                /* 蜂鳴器剩餘響聲圈數 */

/* ---------------- 2. 幾何與角度模組 ---------------- */

/* 將雷達角度（0度=正北，順時針為正）轉換為螢幕座標 (x, y) */
static void deg_to_xy(int deg, int *x, int *y)
{
    double rad = deg * PI / 180.0;
    double sx = sin(rad);
    double cy = -cos(rad);
    double tx = (fabs(sx) > 1e-6) ? CURRENT_HALF_W / fabs(sx) : 1e9;
    double ty = (fabs(cy) > 1e-6) ? HALF_H / fabs(cy) : 1e9;
    double t = (tx < ty) ? tx : ty;
    double dx = t * sx;
    double dy = t * cy;

    *x = X0 + (int)(dx >= 0.0 ? dx + 0.5 : dx - 0.5);
    *y = Y0 + (int)(dy >= 0.0 ? dy + 0.5 : dy - 0.5);
}

/* 計算每個目標點相對於正北方的有號角度（範圍 -180 ~ +180 度） */
static void calc_angle(void)
{
    int i;
    for (i = 0; i < N; i++) {
        ang[i] = (float)(atan2(px[i] + 0.5 - X0, Y0 - py[i] - 0.5) * 180.0 / PI);
        timer[i] = 0;
    }
}

/* 判斷掃描線在目前方向 dir 下，是否剛掃過目標角度 target_deg */
static int is_target_hit(int cur_deg, float target_deg, int scan_dir)
{
    float diff = cur_deg - target_deg;
    float d;

    if (diff > 180.0f)  diff -= 360.0f;
    if (diff < -180.0f) diff += 360.0f;

    d = scan_dir * diff;
    return (d >= 0.0f && d < (float)STEP);
}

/* ---------------- 3. 畫面繪製模組 ---------------- */

/* 繪製雷達矩形外框、十字線；若為扇形模式則額外畫出左右邊界線 */
static void draw_radar_bg(void)
{
    int bx, by;

    draw_Line(X0 - CURRENT_HALF_W, Y0 - HALF_H, X0 + CURRENT_HALF_W, Y0 - HALF_H, FG, BG);
    draw_Line(X0 - CURRENT_HALF_W, Y0 + HALF_H, X0 + CURRENT_HALF_W, Y0 + HALF_H, FG, BG);
    draw_Line(X0 - CURRENT_HALF_W, Y0 - HALF_H, X0 - CURRENT_HALF_W, Y0 + HALF_H, FG, BG);
    draw_Line(X0 + CURRENT_HALF_W, Y0 - HALF_H, X0 + CURRENT_HALF_W, Y0 + HALF_H, FG, BG);

    draw_Line(X0 - CURRENT_HALF_W, Y0, X0 + CURRENT_HALF_W, Y0, FG, BG);
    draw_Line(X0, Y0 - HALF_H, X0, Y0 + HALF_H, FG, BG);

    if (scan_mode == MODE_SECTOR) {
        deg_to_xy(SCAN_MIN_DEG, &bx, &by);
        draw_Line(X0, Y0, bx, by, FG, BG);
        deg_to_xy(SCAN_MAX_DEG, &bx, &by);
        draw_Line(X0, Y0, bx, by, FG, BG);
    }
}

/* 繪製完整畫面（雷達背景 + 四角三角形） */
static void init_screen(void)
{
    clear_LCD();
    draw_radar_bg();
    draw_Triangle(0, 0, 9, 0, 0, 9, FG, BG);
    draw_Triangle(127, 0, 118, 0, 127, 9, FG, BG);
    draw_Triangle(0, 63, 9, 63, 0, 54, FG, BG);
    draw_Triangle(127, 63, 118, 63, 127, 54, FG, BG);
}

/* 繪製或擦除第 i 個雷達點 */
static void draw_dot(int i, uint16_t color)
{
    fill_Rectangle(px[i], py[i], px[i] + 1, py[i] + 1, color, BG);
}

/* ---------------- 4. 目標管理模組 ---------------- */

/* 隨機重新產生 N 個目標點（扇形模式下限制僅生成於 -60° ~ +60° 區間內） */
static void randomize_targets(unsigned int seed)
{
    int i, dx, dy, invalid;
    double deg;

    srand(seed);
    for (i = 0; i < N; i++) {
        if (timer[i]) draw_dot(i, BG);

        do {
            /* 在矩形內保留 3 像素邊距。 */
            px[i] = (X0 - CURRENT_HALF_W + 3) + rand() % (2 * CURRENT_HALF_W - 5);
            py[i] = (Y0 - HALF_H + 3) + rand() % (2 * HALF_H - 5);

            dx = px[i] - X0;
            dy = py[i] - Y0;
            invalid = (dx * dx + dy * dy < 25);

            if (!invalid && scan_mode == MODE_SECTOR) {
                deg = atan2(px[i] + 0.5 - X0, Y0 - py[i] - 0.5) * 180.0 / PI;
                if (deg < (double)SCAN_MIN_DEG || deg > (double)SCAN_MAX_DEG) {
                    invalid = 1;
                }
            }
        } while (invalid);
    }

    calc_angle();
    draw_radar_bg();
}

/* 更新所有目標的碰撞偵測與 1 秒消失倒數 */
static void update_targets(void)
{
    int i;
    for (i = 0; i < N; i++) {
        if (timer[i] && --timer[i] == 0) {
            draw_dot(i, BG);
        }
        if (!timer[i] && is_target_hit(theta, ang[i], dir)) {
            timer[i] = SHOW;
            beep = 2;
            PB11 = 0;
        }
    }
}

/* 重繪所有尚未過期的亮起目標點 */
static void redraw_active_dots(void)
{
    int i;
    for (i = 0; i < N; i++) {
        if (timer[i]) draw_dot(i, FG);
    }
}

/* ---------------- 5. 掃描控制模組 ---------------- */

/* 推進下一步掃描角度（處理扇形反彈或 360 度循環） */
static void step_scan_angle(void)
{
    theta += dir * STEP;

    if (scan_mode == MODE_SECTOR) {
        if (theta >= SCAN_MAX_DEG) {
            theta = SCAN_MAX_DEG;
            dir = -1;
        } else if (theta <= SCAN_MIN_DEG) {
            theta = SCAN_MIN_DEG;
            dir = 1;
        }
    } else {
        if (theta >= 180) theta -= 360;
        if (theta < -180) theta += 360;
    }
}

/* Key 4：切換 360 度旋轉與 ±60 度扇形掃描模式 */
static void toggle_scan_mode(void)
{
    scan_mode = (scan_mode == MODE_SECTOR) ? MODE_360 : MODE_SECTOR;

    if (scan_mode == MODE_SECTOR) {
        /* 切回扇形時，若目前角度在 ±60° 外，拉回最近邊界並朝內掃描 */
        if (theta > SCAN_MAX_DEG) {
            theta = SCAN_MAX_DEG;
            dir = -1;
        } else if (theta < SCAN_MIN_DEG) {
            theta = SCAN_MIN_DEG;
            dir = 1;
        }
    } else {
        /* 切到 360 度模式時，固定恢復順時針旋轉 */
        dir = 1;
    }

    init_screen();          /* 重畫背景以新增或移除扇形邊界線 */
    redraw_active_dots();   /* 保留目前仍亮著的目標點 */
    ox = X0;                /* 畫面已重畫，避免下一幀誤擦舊掃描線 */
    oy = Y0;
}

/* Key 2：停止掃描並重置回初始狀態 */
static void reset_radar(void)
{
    run = 0;
    theta = 0;
    dir = 1;
    ox = X0;
    oy = Y0;
    beep = 0;
    PB11 = 1;
    calc_angle();
    init_screen();
}

/* 處理按鍵事件 */
static void handle_key(int key, unsigned int count)
{
    if (key == 1 && !run) {
        run = 1;
        theta = 0;
        dir = 1;
        ox = X0;
        oy = Y0;
    } else if (key == 2) {
        reset_radar();
    } else if (key == 3) {
        randomize_targets(count);
    } else if (key == 4) {
        toggle_scan_mode();
    }
}

/* PB15 平時由電阻拉高，按下時產生下降緣。 */
void EINT1_IRQHandler(void)
{
    GPIO_CLR_INT_FLAG(PB, BIT15);
    ++pb15_events;
}

static void init_pb15_interrupt(void)
{
    SYS_UnlockReg();
    CLK_EnableXtalRC(CLK_PWRCON_OSC10K_EN_Msk);
    CLK_WaitClockReady(CLK_CLKSTATUS_OSC10K_STB_Msk);
    SYS->GPB_MFP = (SYS->GPB_MFP & ~SYS_PB_H_MFP_PB15_MFP_Msk)
                  | SYS_PB_H_MFP_PB15_MFP_EINT1;
    SYS_LockReg();

    GPIO_SetMode(PB, BIT15, GPIO_PMD_INPUT);
    GPIO_SET_DEBOUNCE_TIME(GPIO_DBCLKSRC_LIRC, GPIO_DBCLKSEL_64);
    GPIO_ENABLE_DEBOUNCE(PB, BIT15);
    GPIO_EnableEINT1(PB, 15, GPIO_INT_FALLING);
    GPIO_CLR_INT_FLAG(PB, BIT15);
    NVIC_ClearPendingIRQ(EINT1_IRQn);
    NVIC_EnableIRQ(EINT1_IRQn);
}

static int take_pb15_event(void)
{
    uint32_t previous_mask = __get_PRIMASK();
    int pending;

    __disable_irq();
    pending = (pb15_events != 0);
    if (pending) --pb15_events;
    __set_PRIMASK(previous_mask);
    return pending;
}

static void handle_pb15_event(unsigned int count)
{
#if PB15_SWITCH_FRAME
    radar_half_width = (radar_half_width == HALF_W) ? SQUARE_HALF_W : HALF_W;
    randomize_targets(count);  /* 按新外框重新選點，重設點的顯示計時 */
    init_screen();
    ox = X0;
    oy = Y0;
#else
    (void)count;
    toggle_scan_mode();
#endif
}

/* ---------------- 主程式 ---------------- */
int main(void)
{
    int key, last = 0, nx, ny;
    unsigned int count = 0;

    SYS_Init();
    init_LCD();
    OpenKeyPad();
    GPIO_SetMode(PB, BIT11, GPIO_PMD_OUTPUT);
    reset_radar();
    init_pb15_interrupt();

    while (1) {
        count++;
        key = ScanKey();
        if (key != last) {
            handle_key(key, count);
        }
        last = key;

        if (take_pb15_event()) {
            handle_pb15_event(count);
        }

        if (beep && --beep == 0) PB11 = 1;

        if (run) {
            draw_Line(ox, oy, X0, Y0, BG, BG);  /* 1. 擦除舊掃描線 */
            update_targets();                   /* 2. 更新目標碰撞與計時 */
            draw_radar_bg();                    /* 3. 修補被擦到的背景與邊界線 */
            redraw_active_dots();               /* 4. 補畫亮著的目標點 */

            deg_to_xy(theta, &nx, &ny);         /* 5. 計算並畫出新掃描線 */
            draw_Line(nx, ny, X0, Y0, FG, BG);
            ox = nx;
            oy = ny;

            step_scan_angle();                  /* 6. 推進角度 */
        }

        CLK_SysTickDelay(DT);
    }
}