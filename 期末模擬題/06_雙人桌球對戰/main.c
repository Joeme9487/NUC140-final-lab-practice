/* ============================================================================
 * 專案名稱：期末考模擬題 6 - 雙人桌球對戰 (Pong Game)
 * 硬體平台：Nu-LB-NUC140 (Keil ARMCC C90 相容)
 * ----------------------------------------------------------------------------
 * 【功能說明】
 *   1. 畫面中央繪製虛線球網，左右兩側各有可上下移動的球拍。
 *   2. 球在上下牆面與左右球拍之間反彈；每連續來回擊球 3 次，球速自動加快一階。
 *   3. 任一方漏接時，對手得 1 分、RGB LED 閃紅燈且蜂鳴器長鳴，隨後中央重新發球；
 *      先獲得 WIN_SCORE (5分) 者獲勝，進入結束鎖定狀態。
 *   4. 七段顯示器即時顯示比分：[左方分數] [空白] [空白] [右方分數]。
 * ----------------------------------------------------------------------------
 * 【按鍵與周邊配置】
 *   - Key 1 / Key 7：左方球拍 上移 / 下移（支援按住連續移動）
 *   - Key 3 / Key 9：右方球拍 上移 / 下移（支援按住連續移動）
 *   - Key 5        ：開始發球 / 隨時重置比賽
 *   - PB15 (預留)  ：板載外部中斷按鈕（預設註解，取消註解可設為緊急暫停/重置）
 *   - 七段顯示器   ：Pos 3 顯示左方分數、Pos 0 顯示右方分數（固定 20ms 掃描心跳）
 *   - RGB LED      ：PA12(藍)=右拍擊球、PA13(綠)=左拍擊球、PA14(紅)=得分/結束
 *   - 蜂鳴器 (PB11)：撞牆短鳴(20ms)、擊球短鳴(40ms)、得分長鳴(160ms)
 * ============================================================================ */

#include <stdint.h>
#include "NUC100Series.h"
#include "MCU_init.h"
#include "SYS_init.h"
#include "LCD.h"
#include "Draw2D.h"
#include "Scankey.h"
#include "Seven_Segment.h"

/* ==================== 1. 參數設定區（改題時優先修改此區） ==================== */
#define LCD_W         128
#define LCD_H         64
#define FG_COLOR      0xFFFF
#define BG_COLOR      0x0000

#define WIN_SCORE     5       /* 獲勝目標分數 */
#define PAD_W         2       /* 球拍寬度 (像素) */
#define PAD_H         14      /* 球拍高度 (像素) */
#define PAD_STEP      2       /* 球拍每次移動像素 */
#define LEFT_PAD_X    4       /* 左球拍 X 座標 */
#define RIGHT_PAD_X   122     /* 右球拍 X 座標 */
#define BALL_SIZE     3       /* 球體邊長 (3x3 像素) */

/* 遊戲狀態機定義 */
#define STATE_READY   0       /* 開機待機 / 發球前 */
#define STATE_PLAY    1       /* 對戰進行中 */
#define STATE_PAUSE   2       /* 暫停狀態（可搭配 PB15 中斷切換） */
#define STATE_OVER    3       /* 比賽結束（鎖定球拍，僅能按 Key 5 重開） */

#ifndef GPIO_MODE_OUTPUT
#define GPIO_MODE_OUTPUT GPIO_PMD_OUTPUT
#endif

/* ==================== 2. 全域狀態變數 ==================== */
static int gameState = STATE_READY;
static int scoreL = 0;        /* 左方得分 */
static int scoreR = 0;        /* 右方得分 */

static int leftY = 25;        /* 左球拍左上角 Y */
static int rightY = 25;       /* 右球拍左上角 Y */

static int ballX = 62;        /* 球目前左上角 X */
static int ballY = 30;        /* 球目前左上角 Y */
static int oldBallX = 62;     /* 球上一幀 X（用於局部擦除） */
static int oldBallY = 30;     /* 球上一幀 Y */
static int dirX = 1;          /* 球水平方向 (+1 右, -1 左) */
static int dirY = 1;          /* 球垂直方向 (+1 下, -1 上) */
static int hitCount = 0;      /* 本回合連續擊球次數（用於加速） */
static int ballSpeedTick = 3; /* 球移動週期：3=慢(60ms), 2=中(40ms), 1=快(20ms) */

static int beepTicks = 0;     /* 蜂鳴器剩餘響聲圈數 (1 圈 = 20ms) */
static int rgbTicks = 0;      /* RGB LED 亮燈剩餘圈數 */

/* [PB15 中斷預留旗標] 若啟用下方 PB15 中斷，ISR 內僅修改此旗標，由主迴圈處理動作 */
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

/* ==================== 4. 硬體周邊驅動模組 ==================== */

/* 初始化蜂鳴器 (PB11) 與 RGB LED (PA12~PA14)，皆為低電位觸發 */
static void init_Peripherals(void)
{
    GPIO_SetMode(PB, BIT11, GPIO_MODE_OUTPUT);
    PB11 = 1; /* 關閉蜂鳴器 */

    GPIO_SetMode(PA, BIT12 | BIT13 | BIT14, GPIO_MODE_OUTPUT);
    PA12 = 1; PA13 = 1; PA14 = 1; /* 關閉 RGB LED */
}

/* 觸發蜂鳴器短鳴（非阻塞，由主迴圈倒數關閉） */
static void trigger_Buzzer(int ticks)
{
    beepTicks = ticks;
    PB11 = 0;
}

/* 觸發 RGB LED 顏色提示 (1=紅, 2=綠, 3=藍) */
static void trigger_RGB(int color, int ticks)
{
    PA14 = (color == 1) ? 0 : 1; /* 紅 */
    PA13 = (color == 2) ? 0 : 1; /* 綠 */
    PA12 = (color == 3) ? 0 : 1; /* 藍 */
    rgbTicks = ticks;
}

/* 更新背景音效與燈號計時器（每 20ms 呼叫一次） */
static void update_Indicators(void)
{
    if (beepTicks > 0) {
        if (--beepTicks == 0) PB11 = 1;
    }
    if (rgbTicks > 0) {
        if (--rgbTicks == 0) {
            PA12 = 1; PA13 = 1; PA14 = 1;
        }
    }
}

/* 掃描七段顯示器（固定耗時 20ms，同時作為全系統心跳基準） */
static void refresh_7Seg_Tick(void)
{
    /* Pos 3 (最左)：左方分數 */
    CloseSevenSegment();
    ShowSevenSegment(3, scoreL);
    CLK_SysTickDelay(5000);

    /* Pos 2 (左二)：空白分隔（仍等 5ms 維持 20ms 總時間） */
    CloseSevenSegment();
    CLK_SysTickDelay(5000);

    /* Pos 1 (右二)：空白分隔 */
    CloseSevenSegment();
    CLK_SysTickDelay(5000);

    /* Pos 0 (最右)：右方分數 */
    CloseSevenSegment();
    ShowSevenSegment(0, scoreR);
    CLK_SysTickDelay(5000);

    CloseSevenSegment();
}

/* ==================== 5. Draw2D 局部繪圖模組 ==================== */

/* 繪製球場上下邊框與中央虛線球網（用於初始繪製及擦除球後的修補） */
static void draw_Court(void)
{
    int y;
    draw_Line(0, 0, LCD_W - 1, 0, FG_COLOR, BG_COLOR);
    draw_Line(0, LCD_H - 1, LCD_W - 1, LCD_H - 1, FG_COLOR, BG_COLOR);

    for (y = 2; y < LCD_H - 2; y += 6) {
        draw_Line(LCD_W / 2, y, LCD_W / 2, y + 2, FG_COLOR, BG_COLOR);
    }
}

static void draw_Paddle(int x, int y, uint16_t color)
{
    fill_Rectangle(x, y, x + PAD_W - 1, y + PAD_H - 1, color, BG_COLOR);
}

static void draw_Ball(int x, int y, uint16_t color)
{
    fill_Rectangle(x, y, x + BALL_SIZE - 1, y + BALL_SIZE - 1, color, BG_COLOR);
}

/* ==================== 6. 遊戲邏輯與物理模組 ==================== */

/* 重置球的位置到中央並重設球速 */
static void serve_Ball(int serveDirX)
{
    draw_Ball(oldBallX, oldBallY, BG_COLOR);
    ballX = (LCD_W - BALL_SIZE) / 2;
    ballY = (LCD_H - BALL_SIZE) / 2;
    oldBallX = ballX;
    oldBallY = ballY;
    dirX = serveDirX;
    dirY = 1;
    hitCount = 0;
    ballSpeedTick = 3;
    draw_Court();
    draw_Ball(ballX, ballY, FG_COLOR);
}

/* 重置整場比賽 */
static void reset_Match(void)
{
    scoreL = 0;
    scoreR = 0;
    leftY = (LCD_H - PAD_H) / 2;
    rightY = (LCD_H - PAD_H) / 2;
    gameState = STATE_READY;

    clear_LCD();
    draw_Court();
    draw_Paddle(LEFT_PAD_X, leftY, FG_COLOR);
    draw_Paddle(RIGHT_PAD_X, rightY, FG_COLOR);
    serve_Ball(1);
}

/* 推進球體移動、碰撞偵測與得分判定 */
static void step_Ball_Physics(void)
{
    /* 1. 擦除舊球並修補可能被挖空的球場中線與邊框 */
    draw_Ball(oldBallX, oldBallY, BG_COLOR);
    draw_Court();

    /* 2. 計算新座標 */
    ballX += dirX;
    ballY += dirY;

    /* 3. 上下牆壁反彈 */
    if (ballY <= 1) {
        ballY = 1;
        dirY = 1;
        trigger_Buzzer(1);
    } else if (ballY >= LCD_H - 1 - BALL_SIZE) {
        ballY = LCD_H - 1 - BALL_SIZE;
        dirY = -1;
        trigger_Buzzer(1);
    }

    /* 4. 左球拍碰撞檢測 */
    if (dirX < 0 &&
        ballX <= LEFT_PAD_X + PAD_W &&
        ballX + BALL_SIZE >= LEFT_PAD_X &&
        ballY + BALL_SIZE - 1 >= leftY &&
        ballY <= leftY + PAD_H - 1) {
        ballX = LEFT_PAD_X + PAD_W;
        dirX = 1;
        hitCount++;
        if (hitCount >= 6) ballSpeedTick = 1;
        else if (hitCount >= 3) ballSpeedTick = 2;
        trigger_RGB(2, 6); /* 綠燈閃爍 */
        trigger_Buzzer(2);
    }

    /* 5. 右球拍碰撞檢測 */
    if (dirX > 0 &&
        ballX + BALL_SIZE - 1 >= RIGHT_PAD_X &&
        ballX <= RIGHT_PAD_X + PAD_W &&
        ballY + BALL_SIZE - 1 >= rightY &&
        ballY <= rightY + PAD_H - 1) {
        ballX = RIGHT_PAD_X - BALL_SIZE;
        dirX = -1;
        hitCount++;
        if (hitCount >= 6) ballSpeedTick = 1;
        else if (hitCount >= 3) ballSpeedTick = 2;
        trigger_RGB(3, 6); /* 藍燈閃爍 */
        trigger_Buzzer(2);
    }

    /* 6. 左右邊界漏接得分判定 */
    if (ballX < 0) {
        scoreR++;
        trigger_RGB(1, 15); /* 紅燈提示 */
        trigger_Buzzer(8);
        if (scoreR >= WIN_SCORE) {
            gameState = STATE_OVER;
        } else {
            serve_Ball(-1);
        }
        return;
    } else if (ballX > LCD_W - BALL_SIZE) {
        scoreL++;
        trigger_RGB(1, 15);
        trigger_Buzzer(8);
        if (scoreL >= WIN_SCORE) {
            gameState = STATE_OVER;
        } else {
            serve_Ball(1);
        }
        return;
    }

    /* 7. 繪製新球並更新舊座標 */
    draw_Ball(ballX, ballY, FG_COLOR);
    oldBallX = ballX;
    oldBallY = ballY;
}

/* 處理按鍵：功能鍵採用邊緣觸發，方向鍵允許按住連續移動 */
static void process_Keys(int allowMove)
{
    static uint8_t lastKey = 0;
    uint8_t key;
    int nextY;

    key = ScanKey();

    /* 單次邊緣觸發：Key 5 開始 / 重置 */
    if (key != lastKey) {
        if (key == 5) {
            if (gameState == STATE_READY) {
                gameState = STATE_PLAY;
            } else {
                reset_Match();
            }
        }
    }
    lastKey = key;

    /* 連續移動：對戰進行中才允許移動球拍 */
    if (gameState != STATE_PLAY || !allowMove) return;

    if (key == 1) {          /* 左拍上移 */
        nextY = leftY - PAD_STEP;
        if (nextY < 1) nextY = 1;
        if (nextY != leftY) {
            draw_Paddle(LEFT_PAD_X, leftY, BG_COLOR);
            leftY = nextY;
            draw_Paddle(LEFT_PAD_X, leftY, FG_COLOR);
        }
    } else if (key == 7) {   /* 左拍下移 */
        nextY = leftY + PAD_STEP;
        if (nextY > LCD_H - 1 - PAD_H) nextY = LCD_H - 1 - PAD_H;
        if (nextY != leftY) {
            draw_Paddle(LEFT_PAD_X, leftY, BG_COLOR);
            leftY = nextY;
            draw_Paddle(LEFT_PAD_X, leftY, FG_COLOR);
        }
    } else if (key == 3) {   /* 右拍上移 */
        nextY = rightY - PAD_STEP;
        if (nextY < 1) nextY = 1;
        if (nextY != rightY) {
            draw_Paddle(RIGHT_PAD_X, rightY, BG_COLOR);
            rightY = nextY;
            draw_Paddle(RIGHT_PAD_X, rightY, FG_COLOR);
        }
    } else if (key == 9) {   /* 右拍下移 */
        nextY = rightY + PAD_STEP;
        if (nextY > LCD_H - 1 - PAD_H) nextY = LCD_H - 1 - PAD_H;
        if (nextY != rightY) {
            draw_Paddle(RIGHT_PAD_X, rightY, BG_COLOR);
            rightY = nextY;
            draw_Paddle(RIGHT_PAD_X, rightY, FG_COLOR);
        }
    }
}

/* ==================== 7. 主程式 ==================== */
int main(void)
{
    int padTick = 0;
    int ballTick = 0;

    SYS_Init();
    init_LCD();
    clear_LCD();
    OpenKeyPad();
    OpenSevenSegment();
    init_Peripherals();

    /* 若考題要求使用 PB15 外部中斷，取消下方這行註解即可 */
    /* init_PB15_Interrupt(); */

    reset_Match();

    while (1) {
        /* 檢查 PB15 中斷事件（範例動作：在遊戲中與暫停之間切換） */
        if (pb15_event) {
            pb15_event = 0;
            if (gameState == STATE_PLAY) gameState = STATE_PAUSE;
            else if (gameState == STATE_PAUSE) gameState = STATE_PLAY;
        }

        /* 每 2 圈 (40ms) 允許球拍移動一次，手感最平順 */
        padTick = (padTick + 1) % 2;
        process_Keys(padTick == 0);

        /* 對戰中依當前速度推進球體 */
        if (gameState == STATE_PLAY) {
            if (++ballTick >= ballSpeedTick) {
                ballTick = 0;
                step_Ball_Physics();
            }
        }

        update_Indicators();
        refresh_7Seg_Tick(); /* 固定 20ms 心跳 */
    }
}