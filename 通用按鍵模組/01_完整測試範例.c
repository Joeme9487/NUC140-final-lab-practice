/* ============================================================================
 * 專案名稱：Nu-LB-NUC140 通用三模態按鍵模組與測試範例
 * 硬體平台：Nu-LB-NUC140 (Keil ARMCC C90 相容)
 * ----------------------------------------------------------------------------
 * 【模組功能】
 *   1. Key_GetDown()   ：按下去只跑一次，一直按著不會重複觸發。
 *   2. Key_GetRepeat() ：按下去立刻跑一次，持續按住會自動重複執行。
 *   3. Key_GetUp()     ：按下去與按住都不動，放開那一瞬間才觸發（並紀錄按住時間）。
 * ----------------------------------------------------------------------------
 * 【本範例測試配置 (主迴圈 20ms 一拍)】
 *   - Key 1：測試 Down 模式（按住不放數字也只會 +1）
 *   - Key 2：測試 Repeat 模式（按住不放數字會持續連加）
 *   - Key 3：測試 Up 模式（放開瞬間才 +1，並顯示剛才按住了幾毫秒）
 *   - Key 9：全部計數歸零
 * ============================================================================ */

#include <stdio.h>
#include <stdint.h>
#include "NUC100Series.h"
#include "MCU_init.h"
#include "SYS_init.h"
#include "LCD.h"
#include "Scankey.h"

#define STUDENT_ID "STUDENT_ID"
#define LOOP_MS    20    /* 主迴圈心跳週期 (20ms) */

/* ============================================================================
 * 【通用按鍵模組】考試時整塊複製到你的程式上方即可使用
 * ============================================================================ */
#define KEY_DEBOUNCE_TICKS  2   /* 消抖門檻：連續 2 拍相同才確認 (2 * 20ms = 40ms) */
#define KEY_REPEAT_DELAY    15  /* 長按連發前的延遲拍數 (15 * 20ms = 300ms；設 0 則無延遲直接連發) */
#define KEY_REPEAT_RATE     3   /* 連發間隔拍數 (3 * 20ms = 60ms 觸發一次) */

static uint8_t  keyDownEvt   = 0;
static uint8_t  keyRepeatEvt = 0;
static uint8_t  keyUpEvt     = 0;
static uint16_t keyLastHold  = 0;

/* 每一個主迴圈心跳 (10ms 或 20ms) 呼叫一次，統一更新所有按鍵事件 */
static void Key_Update(void)
{
    static uint8_t  candidate = 0;
    static uint8_t  stableKey = 0;
    static uint8_t  samples   = 0;
    static uint16_t holdTicks = 0;
    uint8_t prevStable;
    uint8_t raw;

    /* 每拍開始先清空上一拍的單次事件 */
    keyDownEvt   = 0;
    keyRepeatEvt = 0;
    keyUpEvt     = 0;

    raw = (uint8_t)ScanKey();
    if (raw > 9) raw = 0;

    /* 1. 軟體消抖濾波 */
    if (raw != candidate) {
        candidate = raw;
        samples = 1;
    } else if (samples < KEY_DEBOUNCE_TICKS) {
        samples++;
    }

    prevStable = stableKey;
    if (samples >= KEY_DEBOUNCE_TICKS) {
        stableKey = candidate;
    }

    /* 2. 放開瞬間偵測 (Release Edge) */
    if (prevStable != 0 && stableKey != prevStable) {
        keyUpEvt    = prevStable;
        keyLastHold = holdTicks;   /* 保存這次總共按住了幾拍，供短按/長按判斷 */
        holdTicks   = 0;
    }

    /* 3. 按下瞬間偵測 (Press Edge) 與長按連發 (Hold Repeat) */
    if (stableKey != 0) {
        if (stableKey != prevStable) {
            /* 剛按下去的第一拍：同時觸發 Down 與首次 Repeat */
            keyDownEvt   = stableKey;
            keyRepeatEvt = stableKey;
            holdTicks    = 1;
        } else {
            /* 持續按住中：只累計時間與判斷 Repeat，絕不觸發 Down */
            holdTicks++;
            if (holdTicks > KEY_REPEAT_DELAY) {
                if (((holdTicks - 1 - KEY_REPEAT_DELAY) % KEY_REPEAT_RATE) == 0) {
                    keyRepeatEvt = stableKey;
                }
            }
        }
    }
}

/* 查詢函式 1：按下去跑一次，按住不重複 */
static uint8_t Key_GetDown(void)   { return keyDownEvt; }

/* 查詢函式 2：按下去會重複執行 */
static uint8_t Key_GetRepeat(void) { return keyRepeatEvt; }

/* 查詢函式 3：放開那一瞬間才動 */
static uint8_t Key_GetUp(void)     { return keyUpEvt; }

/* 輔助查詢：取得剛剛放開那顆鍵總共按住了幾拍（搭配 Key_GetUp 使用） */
static uint16_t Key_GetLastHoldTicks(void) { return keyLastHold; }
/* ============================= 通用按鍵模組結束 ============================= */

/* ---------------- 測試範例畫面輸出 ---------------- */
static int cntDown   = 0;
static int cntRepeat = 0;
static int cntUp     = 0;
static uint32_t lastHoldMs = 0;

static void showLine(int line, const char *s)
{
    char buf[17];
    int i;

    for (i = 0; i < 16; i++) buf[i] = ' ';
    for (i = 0; i < 16 && s[i] != '\0'; i++) buf[i] = s[i];
    buf[16] = '\0';
    print_Line(line, buf);
}

static void drawAll(void)
{
    char buf[17];

    showLine(0, STUDENT_ID);

    sprintf(buf, "K1 Down  : %d", cntDown);
    showLine(1, buf);

    sprintf(buf, "K2 Repeat: %d", cntRepeat);
    showLine(2, buf);

    sprintf(buf, "K3 Up:%d (%lums)", cntUp, (unsigned long)lastHoldMs);
    showLine(3, buf);
}

int main(void)
{
    uint8_t kDown, kRep, kUp;
    int dirty = 1;

    SYS_Init();
    init_LCD();
    clear_LCD();
    OpenKeyPad();

    while (1) {
        /* 1. 每拍最開頭呼叫一次更新 */
        Key_Update();

        /* 2. 依照各顆按鍵需要的手感，分開讀取對應事件 */
        kDown = Key_GetDown();
        kRep  = Key_GetRepeat();
        kUp   = Key_GetUp();

        /* 模式 A：單次觸發（按住不會連加） */
        if (kDown == 1) {
            cntDown++;
            dirty = 1;
        } else if (kDown == 9) {
            cntDown = 0;
            cntRepeat = 0;
            cntUp = 0;
            lastHoldMs = 0;
            dirty = 1;
        }

        /* 模式 B：長按連發（按住持續連加） */
        if (kRep == 2) {
            cntRepeat++;
            dirty = 1;
        }

        /* 模式 C：放開才觸發（並讀取剛才按住了多久） */
        if (kUp == 3) {
            cntUp++;
            lastHoldMs = (uint32_t)Key_GetLastHoldTicks() * LOOP_MS;
            dirty = 1;
        }

        /* 3. 有數值變動才刷新 LCD */
        if (dirty) {
            drawAll();
            dirty = 0;
        }

        /* 4. 固定 20ms 心跳（若有七段顯示器，這裡就放 refresh7Seg()） */
        CLK_SysTickDelay(LOOP_MS * 1000);
    }
}