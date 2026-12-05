/* ============================================================================
 * 專案名稱：Lab 6.2 四位數電子密碼鎖 (Nu-LB-NUC140)
 * 功能說明：
 *   1. 按下出題鍵產生 4 位數隨機密碼（每位數 1~6），並持續顯示於七段顯示器。
 *   2. 玩家輸入最多 4 位數後按下解鎖鍵比對密碼；按錯累積 3 次觸發 3 秒鎖定倒數。
 *   3. 解鎖成功顯示 PASS，板載 4 顆 LED（PC12~PC15）啟動跑馬燈，按任意鍵即停止。
 *   4. 按下清除鍵清空輸入並將 LCD 畫面全黑（不重置已產生的密碼與錯誤次數）。
 * 按鍵配置：
 *   - 按鍵 1~6：輸入密碼數字
 *   - 按鍵 7 (R)：產生新密碼
 *   - 按鍵 8 (O)：確認解鎖（防連點重複扣錯）
 *   - 按鍵 9 (C)：清除輸入並清空 LCD
 * 核心架構：
 *   - 以七段顯示器掃描（4 位 × 5ms = 20ms）作為全系統心跳（Tick）。
 *   - LED 跑馬燈採非阻塞計數（10 圈 = 200ms 移一格）；3 秒鎖定採刻意阻塞
 *     （每秒跑 50 圈 refresh7Seg），確保凍結按鍵期間七段顯示器仍正常發亮。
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
#define MAX_ERRORS 3
#define WAIT_SEC   3
#define KEY_R      7
#define KEY_O      8
#define KEY_C      9

/* 相容不同版本 NUC100 BSP 函式庫的 GPIO 輸出模式巨集 */
#ifndef GPIO_MODE_OUTPUT
#define GPIO_MODE_OUTPUT GPIO_PMD_OUTPUT
#endif

/* 系統狀態變數 */
static uint32_t count = 0;     /* 亂數種子計數器 */
static int pwd[4];             /* 四位數密碼 (1~6) */
static int hasPwd = 0;         /* 是否已產生密碼 */
static char input[5] = "";     /* 玩家輸入字串 (4 碼 + '\0') */
static int inLen = 0;          /* 目前已輸入長度 */
static int errors = 0;         /* 連續錯誤次數 */
static int waitSec = 0;        /* 鎖定倒數剩餘秒數 */
static int passFlag = 0;       /* 1 代表解鎖成功，啟動跑馬燈 */
static int resultShown = 0;    /* 防呆旗標：剛驗完密碼，防止連按 O 重複扣錯 */
static int ledPos = 0;         /* 跑馬燈目前亮燈位置 (0~3) */
static int ledTick = 0;        /* 跑馬燈計時圈數 (10 圈 = 200ms) */

/* 以空白填滿 16 字元後輸出至 LCD，消除舊文字殘影 */
static void showLine(int line, const char *s)
{
    char buf[17];
    int i;

    for (i = 0; i < 16; i++) buf[i] = ' ';
    for (i = 0; i < 16 && s[i] != '\0'; i++) buf[i] = s[i];
    buf[16] = '\0';
    print_Line(line, buf);
}

/* 依目前狀態重繪 LCD 四行 */
static void drawAll(void)
{
    char buf[17];

    showLine(0, STUDENT_ID);
    sprintf(buf, "Input: %s", input);
    showLine(1, buf);
    if (passFlag) showLine(2, "PASS");
    else {
        sprintf(buf, "Errors: %d", errors);
        showLine(2, buf);
    }
    sprintf(buf, "Wait: %d s", waitSec);
    showLine(3, buf);
}

/* 掃描四顆七段顯示器，固定耗時約 20ms，作為全系統時間基準 */
static void refresh7Seg(void)
{
    int i;

    if (!hasPwd) {
        CloseSevenSegment();
        CLK_SysTickDelay(20000); /* 沒密碼時仍補滿 20ms，維持消抖與心跳一致 */
        return;
    }
    for (i = 0; i < 4; i++) {
        CloseSevenSegment();              /* 切換前先關閉，防止鬼影 */
        ShowSevenSegment(3 - i, pwd[i]);  /* 3 為最左位、0 為最右位 */
        CLK_SysTickDelay(5000);
    }
    CloseSevenSegment();
}

/* 按鍵消抖與邊緣偵測（兩次取樣一致且狀態改變時回傳按鍵值） */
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

/* 板載 LED 為低電位觸發（1 滅、0 亮） */
static void ledsOff(void)
{
    PC12 = 1; PC13 = 1; PC14 = 1; PC15 = 1;
}

/* 跑馬燈推進一格（非阻塞） */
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

/* 清空輸入緩衝區 */
static void clearInput(void)
{
    input[0] = '\0';
    inLen = 0;
}

/* 按 R 鍵：以 count 播種產生四位新密碼 (1~6) */
static void newPassword(void)
{
    int i;

    srand(count);
    for (i = 0; i < 4; i++) pwd[i] = rand() % 6 + 1;
    hasPwd = 1;
    clearInput();
    passFlag = 0;
    resultShown = 0;
    ledsOff();
    drawAll();
}

/* 處理 1~6 數字輸入 */
static void inputDigit(int d)
{
    /* 若上一輪剛驗完密碼，按新數字時自動清空重打 */
    if (resultShown) {
        clearInput();
        passFlag = 0;
        resultShown = 0;
        ledsOff();
    }
    if (inLen < 4) {
        input[inLen++] = (char)('0' + d);
        input[inLen] = '\0';
    }
    drawAll();
}

/* 錯誤達 3 次時鎖定 3 秒：刻意阻塞按鍵，但持續呼叫 refresh7Seg() 維持七段亮起 */
static void lockout(void)
{
    int s, t;

    for (s = WAIT_SEC; s > 0; s--) {
        waitSec = s;
        drawAll();
        for (t = 0; t < 50; t++) refresh7Seg(); /* 50 × 20ms = 1 秒 */
    }
    waitSec = 0;
    errors = 0;
    clearInput();
    resultShown = 0;
    drawAll();
}

/* 按 O 鍵：比對密碼並決定解鎖或計錯 */
static void unlock(void)
{
    int i, ok = 1;

    /* 尚未出題、未輸入、或剛驗證過皆直接忽略 */
    if (!hasPwd || inLen == 0 || resultShown) return;
    if (inLen < 4) ok = 0;
    for (i = 0; i < inLen && ok; i++) {
        if (input[i] - '0' != pwd[i]) ok = 0;
    }
    resultShown = 1;
    if (ok) {
        passFlag = 1;
        errors = 0;
        ledPos = 0;
        ledTick = 0;
        ledStep(); /* 立刻亮起第一顆 LED，不延遲 200ms */
        drawAll();
    } else {
        errors++;
        drawAll();
        if (errors >= MAX_ERRORS) lockout();
    }
}

/* 按鍵總分派器 */
static void handleKey(uint8_t keyin)
{
    if (keyin < 1 || keyin > 9) return;

    /* 按下任意有效鍵即停止跑馬燈 */
    passFlag = 0;
    ledTick = 0;
    ledsOff();

    if (keyin == KEY_R) newPassword();
    else if (keyin == KEY_C) {
        clearInput();
        resultShown = 0;
        clear_LCD(); /* 規格要求按 C 後 LCD 保持全黑，不可呼叫 drawAll() */
    } else if (hasPwd) {
        if (keyin >= 1 && keyin <= 6) inputDigit(keyin);
        else if (keyin == KEY_O) unlock();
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
    showLine(0, STUDENT_ID);

    /* 主迴圈四拍子：累積熵值 -> 讀鍵處理 -> 更新跑馬燈 -> 20ms 七段掃描 */
    while (1) {
        count++;
        keyin = readKeyEvent();
        handleKey(keyin);

        if (passFlag && ++ledTick >= 10) {
            ledTick = 0;
            ledStep();
        }
        refresh7Seg();
    }
}