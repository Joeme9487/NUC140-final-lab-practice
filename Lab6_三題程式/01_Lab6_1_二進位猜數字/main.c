/* ============================================================================
 * 專案名稱：Lab 6.1 二進位猜數字小遊戲 (Nu-LB-NUC140)
 * 功能說明：
 *   1. 系統隨機產生 0~3 的整數作為答案，玩家每局共有 3 次猜測機會。
 *   2. 依序輸入 2 個位元組成二進位數（00~11），輸滿 2 位自動換算十進位並比對。
 *   3. 猜測結果分為：WIN（猜對）、TOO HIGH（太大）、TOO LOW（太小）。
 *   4. 猜對或 3 次皆猜錯（顯示 GAME OVER 與正確答案）後鎖定輸入，僅能按重製鍵開新局。
 * 按鍵配置：
 *   - 按鍵 1：輸入位元 '0'
 *   - 按鍵 2：輸入位元 '1'
 *   - 按鍵 3：清除並重新開始遊戲
 * LCD 顯示排版：
 *   - 第 0 行：學號
 *   - 第 1 行：Round X: BB 或 Round X: BB = D（輸滿 2 位時顯示十進位）
 *   - 第 2 行：猜測結果（WIN / TOO HIGH / TOO LOW / GAME OVER）
 *   - 第 3 行：三次皆錯時顯示 Answer: X，其餘時間空白
 * 核心架構：
 *   - 20ms 固定輪詢節奏 + 兩次取樣按鍵消抖與邊緣偵測（避免長按連發）。
 *   - 延遲播種：於第一局首次按鍵時以 count 當作 srand() 種子，避免開機固定答案。
 * ============================================================================ */

#include <stdio.h>
#include <stdlib.h>
#include "NUC100Series.h"
#include "MCU_init.h"
#include "SYS_init.h"
#include "LCD.h"
#include "Scankey.h"

#define STUDENT_ID "STUDENT_ID"
#define MAX_ROUNDS 3
#define KEY_BIT0   1
#define KEY_BIT1   2
#define KEY_RESET  3

/* 系統狀態變數 */
static uint32_t count = 0;            /* 每 20ms 遞增，作為亂數種子來源 */
static int answer = 0;                /* 正確答案 (0~3) */
static int answerReady = 0;           /* 是否已於本局抽出答案 */
static int roundNum = 1;              /* 目前回合數 (1~3) */
static char bits[3] = "";             /* 儲存 2 個位元字元 + '\0' */
static int bitLen = 0;                /* 目前已輸入位元數 (0~2) */
static int guessVal = 0;              /* 換算後的十進位猜測值 */
static const char *resultText = "";   /* 第 2 行結果文字指標 */
static int gameOver = 0;              /* 1 代表本局已結束，鎖定按鍵 1、2 */
static int showAnswer = 0;            /* 1 代表三次猜錯，需在第 3 行顯示正解 */

/* 將字串補滿 16 個空白後印到指定行，避免舊字殘留 */
static void showLine(int line, const char *s)
{
    char buf[17];
    int i;

    for (i = 0; i < 16; i++) buf[i] = ' ';
    for (i = 0; i < 16 && s[i] != '\0'; i++) buf[i] = s[i];
    buf[16] = '\0';
    print_Line(line, buf);
}

/* 單一畫面重繪入口：依目前所有狀態變數統一更新 LCD 四行 */
static void drawAll(void)
{
    char buf[17];

    showLine(0, STUDENT_ID);

    if (bitLen == 2) {
        sprintf(buf, "Round %d: %s = %d", roundNum, bits, guessVal);
    } else {
        sprintf(buf, "Round %d: %s", roundNum, bits);
    }
    showLine(1, buf);

    showLine(2, resultText);

    if (showAnswer) {
        sprintf(buf, "Answer: %d", answer);
        showLine(3, buf);
    } else {
        showLine(3, "");
    }
}

/* 按鍵消抖與邊緣偵測：連續兩次（約 20ms）讀到相同值才確認，長按只觸發一次 */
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

/* 重置所有遊戲狀態並重繪初始畫面 */
static void resetGame(void)
{
    answerReady = 0;
    roundNum = 1;
    bits[0] = '\0';
    bitLen = 0;
    guessVal = 0;
    resultText = "";
    gameOver = 0;
    showAnswer = 0;
    drawAll();
}

/* 處理位元輸入、二進位轉十進位與勝負判定 */
static void inputBit(char bitChar)
{
    if (gameOver) return;

    /* 首次按鍵時才播種抽題，確保每次重開機第一局答案皆不同 */
    if (!answerReady) {
        srand(count);
        answer = rand() % 4;
        answerReady = 1;
    }

    /* 若上一回合已輸滿 2 位且尚未結束，按新鍵時自動進入下一回合 */
    if (bitLen == 2) {
        roundNum++;
        bits[0] = '\0';
        bitLen = 0;
        resultText = "";
    }

    bits[bitLen++] = bitChar;
    bits[bitLen] = '\0';

    /* 輸滿 2 位元後自動換算十進位並比對 */
    if (bitLen == 2) {
        guessVal = (bits[0] - '0') * 2 + (bits[1] - '0');
        if (guessVal == answer) {
            resultText = "WIN";
            gameOver = 1;
        } else if (roundNum >= MAX_ROUNDS) {
            resultText = "GAME OVER";
            showAnswer = 1;
            gameOver = 1;
        } else if (guessVal > answer) {
            resultText = "TOO HIGH";
        } else {
            resultText = "TOO LOW";
        }
    }
    drawAll();
}

/* 按鍵事件分派 */
static void handleKey(uint8_t keyin)
{
    if (keyin == KEY_RESET) {
        resetGame();
    } else if (keyin == KEY_BIT0) {
        inputBit('0');
    } else if (keyin == KEY_BIT1) {
        inputBit('1');
    }
}

int main(void)
{
    uint8_t keyin;

    SYS_Init();
    init_LCD();
    clear_LCD();
    OpenKeyPad();
    resetGame();

    /* 主迴圈固定每 20ms 執行一次 */
    while (1) {
        count++;
        keyin = readKeyEvent();
        if (keyin != 0) handleKey(keyin);
        CLK_SysTickDelay(20000);
    }
}
