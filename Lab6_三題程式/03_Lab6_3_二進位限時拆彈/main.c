/* ============================================================================
 * 專案名稱：Lab 6.3 二進位限時拆彈 (Nu-LB-NUC140)
 * 功能說明：
 *   1. 開機處於待機狀態（IDLE），按下按鍵 9 開始新局：隨機產生 0~15 的目標數字，
 *      玩家擁有 3 條命與 15 秒倒數時間。
 *   2. 玩家依序按鍵 1（位元 0）或按鍵 2（位元 1）湊滿 4 位元，系統自動換算十進位：
 *      - 猜對：進入 WIN，倒數凍結，顯示 DEFUSED!，LED 啟動跑馬燈（200ms/格）。
 *      - 猜錯：扣 1 條命並顯示 WRONG!；若還有命，下次輸入自動清空舊位元。
 *   3. 生命歸零或時間歸零進入 LOSE，顯示 BOOM!，4 顆 LED 同步閃爍（200ms 切換）。
 *   4. 結束後鎖定按鍵 1、2、3，僅能按 9 重新開局。
 * 按鍵配置：
 *   - 按鍵 1：輸入位元 '0'
 *   - 按鍵 2：輸入位元 '1'
 *   - 按鍵 3：清除目前輸入（不影響時間與生命）
 *   - 按鍵 9：開始新局 / 隨時重置
 * 七段顯示器配置：
 *   - Pos 3（最左）：剩餘生命數 (3~0)
 *   - Pos 2（左二）：刻意留白作分隔（仍等待 5ms 以維持 20ms 總心跳）
 *   - Pos 1~0（右二）：剩餘秒數 (15~00)
 * 核心架構：
 *   - 4 狀態有限狀態機（IDLE / PLAY / WIN / LOSE）統一控管按鍵權限與計時。
 *   - 非阻塞倒數：在 20ms 主迴圈中以 secTick 數滿 50 圈扣 1 秒，倒數期間仍可即時按鍵。
 * ============================================================================ */

#include <stdio.h>
#include <stdlib.h>
#include "NUC100Series.h"
#include "MCU_init.h"
#include "SYS_init.h"
#include "LCD.h"
#include "Scankey.h"
#include "Seven_Segment.h"

#define STUDENT_ID "STUDENT_ID"
#define MAX_LIVES  3
#define TIME_LIMIT 15

#define KEY_BIT0   1
#define KEY_BIT1   2
#define KEY_CLEAR  3
#define KEY_START  9

/* 有限狀態機定義 */
#define STATE_IDLE 0
#define STATE_PLAY 1
#define STATE_WIN  2
#define STATE_LOSE 3

#ifndef GPIO_MODE_OUTPUT
#define GPIO_MODE_OUTPUT GPIO_PMD_OUTPUT
#endif

/* 遊戲狀態與計時變數 */
static uint32_t count = 0;            /* 亂數種子計數器 */
static int state = STATE_IDLE;        /* 目前狀態機狀態 */
static int target = 0;                /* 目標十進位數字 (0~15) */
static int lives = MAX_LIVES;         /* 剩餘生命 (3~0) */
static int timeLeft = TIME_LIMIT;     /* 剩餘秒數 (15~0) */
static char bits[5] = "";             /* 4 位元輸入緩衝區 + '\0' */
static int bitLen = 0;                /* 目前已輸入位元數 (0~4) */
static int guessVal = 0;              /* 4 位元換算後的十進位值 */
static const char *statusText = "READY";

static int secTick = 0;               /* 非阻塞倒數圈數 (50 圈 = 1 秒) */
static int ledPos = 0;                /* WIN 狀態跑馬燈位置 */
static int ledTick = 0;               /* LED 動畫圈數 (10 圈 = 200ms) */
static int ledBlinkOn = 0;            /* LOSE 狀態全體閃爍切換旗標 */

/* 以空白補滿 16 字元後印出至 LCD，避免舊字殘影 */
static void showLine(int line, const char *s)
{
    char buf[17];
    int i;

    for (i = 0; i < 16; i++) buf[i] = ' ';
    for (i = 0; i < 16 && s[i] != '\0'; i++) buf[i] = s[i];
    buf[16] = '\0';
    print_Line(line, buf);
}

/* 僅在狀態或輸入改變時呼叫，避免高頻重刷 LCD 拖慢 20ms 心跳 */
static void drawAll(void)
{
    char buf[17];

    showLine(0, STUDENT_ID);

    if (state == STATE_IDLE) {
        showLine(1, "Press 9 to Start");
        showLine(2, "");
        showLine(3, "READY");
        return;
    }

    sprintf(buf, "Target: %d", target);
    showLine(1, buf);

    if (bitLen == 4) {
        sprintf(buf, "Bin: %s = %d", bits, guessVal);
    } else {
        sprintf(buf, "Bin: %s", bits);
    }
    showLine(2, buf);

    showLine(3, statusText);
}

/* 掃描七段顯示器（固定耗時 20ms）：顯示格式為 [生命] [空白] [秒數十位] [秒數個位] */
static void refresh7Seg(void)
{
    if (state == STATE_IDLE) {
        CloseSevenSegment();
        CLK_SysTickDelay(20000);
        return;
    }

    /* Pos 3：剩餘生命 */
    CloseSevenSegment();
    ShowSevenSegment(3, lives);
    CLK_SysTickDelay(5000);

    /* Pos 2：刻意留白，仍需等待 5ms 以維持 20ms 精準心跳 */
    CloseSevenSegment();
    CLK_SysTickDelay(5000);

    /* Pos 1：剩餘秒數十位數 */
    CloseSevenSegment();
    ShowSevenSegment(1, timeLeft / 10);
    CLK_SysTickDelay(5000);

    /* Pos 0：剩餘秒數個位數 */
    CloseSevenSegment();
    ShowSevenSegment(0, timeLeft % 10);
    CLK_SysTickDelay(5000);

    CloseSevenSegment();
}

/* 按鍵消抖與邊緣偵測 */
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

/* LED 控制（低電位觸發：1 滅、0 亮） */
static void ledsOff(void)
{
    PC12 = 1; PC13 = 1; PC14 = 1; PC15 = 1;
}

static void ledsOn(void)
{
    PC12 = 0; PC13 = 0; PC14 = 0; PC15 = 0;
}

static void ledStep(void)
{
    ledsOff();
    switch (ledPos) {
        case 0: PC12 = 0; break;
        case 1: PC13 = 0; break;
        case 2: PC14 = 0; break;
        case 3: PC15 = 0; break;
    }
    ledPos = (ledPos + 1) % 4;
}

/* 清空目前輸入的二進位緩衝區 */
static void clearBits(void)
{
    bits[0] = '\0';
    bitLen = 0;
    guessVal = 0;
}

/* 進入引爆失敗狀態：顯示 BOOM! 並立刻點亮全部 LED 開始閃爍 */
static void enterLose(void)
{
    state = STATE_LOSE;
    statusText = "BOOM!";
    ledTick = 0;
    ledBlinkOn = 1;
    ledsOn();
    drawAll();
}

/* 按鍵 9：抽新題目並重置所有遊戲與計時狀態 */
static void startGame(void)
{
    srand(count);
    target = rand() % 16;
    lives = MAX_LIVES;
    timeLeft = TIME_LIMIT;
    state = STATE_PLAY;
    statusText = "GO!";
    secTick = 0;
    ledPos = 0;
    ledTick = 0;
    ledBlinkOn = 0;
    clearBits();
    ledsOff();
    drawAll();
}

/* 處理 4 位元輸入、位元位移轉十進位與勝負判定 */
static void inputBit(char bitChar)
{
    int i;

    if (state != STATE_PLAY) return;

    /* 若上一輪剛猜錯（已滿 4 位），按新鍵時自動清空重來 */
    if (bitLen == 4) {
        clearBits();
        statusText = "GO!";
    }

    bits[bitLen++] = bitChar;
    bits[bitLen] = '\0';

    if (bitLen == 4) {
        /* 透過左移與位元 OR 將 4 位元字串轉成十進位整數 */
        guessVal = 0;
        for (i = 0; i < 4; i++) {
            guessVal = (guessVal << 1) | (bits[i] - '0');
        }

        if (guessVal == target) {
            state = STATE_WIN;
            statusText = "DEFUSED!";
            ledPos = 0;
            ledTick = 0;
            ledStep();
            drawAll();
        } else {
            lives--;
            if (lives <= 0) {
                enterLose();
            } else {
                statusText = "WRONG!";
                drawAll();
            }
        }
    } else {
        drawAll();
    }
}

/* 按鍵事件分派：除按鍵 9 外，僅 STATE_PLAY 允許操作 */
static void handleKey(uint8_t keyin)
{
    if (keyin == 0) return;

    if (keyin == KEY_START) {
        startGame();
        return;
    }

    if (state != STATE_PLAY) return;

    if (keyin == KEY_BIT0) {
        inputBit('0');
    } else if (keyin == KEY_BIT1) {
        inputBit('1');
    } else if (keyin == KEY_CLEAR) {
        clearBits();
        statusText = "GO!";
        drawAll();
    }
}

int main(void)
{
    uint8_t keyin;

    SYS_Init();
    init_LCD();
    clear_LCD();
    OpenKeyPad();
    OpenSevenSegment();
    GPIO_SetMode(PC, BIT12 | BIT13 | BIT14 | BIT15, GPIO_MODE_OUTPUT);
    ledsOff();
    drawAll();

    /* 主迴圈：先處理按鍵再推進倒數，避免最後一圈猜對卻被誤判逾時 */
    while (1) {
        count++;
        keyin = readKeyEvent();
        handleKey(keyin);

        if (state == STATE_PLAY) {
            if (++secTick >= 50) { /* 50 × 20ms = 1 秒 */
                secTick = 0;
                timeLeft--;
                if (timeLeft <= 0) {
                    enterLose();
                }
            }
        } else if (state == STATE_WIN) {
            if (++ledTick >= 10) { /* 10 × 20ms = 200ms */
                ledTick = 0;
                ledStep();
            }
        } else if (state == STATE_LOSE) {
            if (++ledTick >= 10) {
                ledTick = 0;
                ledBlinkOn = !ledBlinkOn;
                if (ledBlinkOn) ledsOn();
                else ledsOff();
            }
        }

        refresh7Seg();
    }
}