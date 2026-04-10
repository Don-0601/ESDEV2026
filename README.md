# ESDEV2026
#include "tcs34725.h"
#include "i2c.h"
#include "usart.h"
#include "motor_control.h"
#include <stdio.h>
#include <string.h>

/* ================= CAU HINH ID DOI THI ================= */
#define TEAM_ID "ESDEV01"

/* Define color labels */
typedef enum {
    COLOR_UNKNOWN = 0,
    COLOR_RED = 1,
    COLOR_GREEN = 2,
    COLOR_BLUE = 3,
    COLOR_WHITE = 4
} Color_Type;

typedef enum {
    RECOVER_FORWARD = 0,
    RECOVER_LEFT = 1,
    RECOVER_RIGHT = 2
} Recover_Dir;

typedef enum {
    MODE_TRACK_FORWARD = 0,
    MODE_TRACK_LEFT = 1,
    MODE_TRACK_RIGHT = 2,
    MODE_RECOVER = 3,
    MODE_STOP = 4
} Control_Mode;

/* ================= BIEN LOGIC KHOA MAU & HUONG DI ================= */
char current_target[20] = "LUNGCU";       // Diem den hien tai (Mac dinh xuat phat la Lung Cu)
Color_Type locked_color = COLOR_UNKNOWN;  // Mau line dang duoc khoa de chay
Color_Type pending_color = COLOR_UNKNOWN; // Mau line dang nam trong thoi gian cho xac nhan
uint16_t color_lock_timer = 0;            // Bo dem thoi gian xac nhan mau
const uint16_t COLOR_LOCK_THRESHOLD = 40; // Can ~40 vong lap tren cung 1 mau de khoa (Chong nhieu)

uint16_t white_stop_timer = 0;            // Bo dem de xac dinh dung xe khi ve dich
uint8_t  mission_finished = 0;            // Co bao hieu hoan thanh

static const char* getModeName(Control_Mode mode) {
    switch(mode) {
        case MODE_TRACK_FORWARD: return "TRACK_FORWARD";
        case MODE_TRACK_LEFT:    return "TRACK_LEFT";
        case MODE_TRACK_RIGHT:   return "TRACK_RIGHT";
        case MODE_RECOVER:       return "RECOVER";
        case MODE_STOP:          return "STOP";
        default:                 return "UNKNOWN_MODE";
    }
}

void init_LED_PC13(){
    RCC->APB2ENR |= (1 << 4);
    GPIOC->CRH &= ~(0xF << 20);
    GPIOC->CRH |=  (0x2 << 20);
}

void delay(uint32_t t){ while(t--); }

void Blink_LED(){
    GPIOC->ODR &= ~(1 << 13);
    delay(500000);
    GPIOC->ODR |= (1 << 13);
    delay(500000);
}

static void log_line(const char *msg) {
    USART_Send_bytes((uint8_t *)msg, (uint8_t)strlen(msg));
}

Color_Type detectColor(int R, int G, int B, uint16_t clear) {
    if (clear < 150) return COLOR_UNKNOWN;
    int max_val = R;
    if (G > max_val) max_val = G;
    if (B > max_val) max_val = B;
    if (clear >= 4500) return COLOR_WHITE;

    if (R == max_val && R > G + 10 && R > B) return COLOR_RED;
    if (G > R + 25 && G > B - 20) return COLOR_GREEN;
    if (B == max_val && B > R + 15 && B > G + 15) return COLOR_BLUE;

    return COLOR_UNKNOWN;
}

const char* getColorName(Color_Type color) {
    switch(color) {
        case COLOR_RED:   return "RED";
        case COLOR_GREEN: return "GREEN";
        case COLOR_BLUE:  return "BLUE";
        case COLOR_WHITE: return "WHITE";
        default:          return "UNKNOWN";
    }
}

/* ================= HAM XAC DINH MAU DUOC PHEP CHAY ================= */
static int isRunColor(Color_Type color) {
    if (color == COLOR_UNKNOWN || color == COLOR_WHITE) return 0;

    // Khi chua co mau khoa (moi xuat phat), nhan tat ca cac mau hop le
    if (locked_color == COLOR_UNKNOWN) return 1;

    // Chi bam theo mau DA KHOA hoac mau DANG TRONG QUA TRINH XAC NHAN
    // (Cho phep bam theo pending_color de xe khong bi mat lai khi dang chuyen mau)
    if (color == locked_color || color == pending_color) return 1;

    return 0; // Bo qua cac mau nhieu khac
}

void Zigbee_SendForward(const char* location) {
    char st[120];
    int i;
    for(i = 0; i < 3; i++) {
        snprintf(st, sizeof(st), "%s: FW-%s\r\n", TEAM_ID, location);
        USART_Send_bytes((uint8_t *)st, strlen(st));
        delay(100000);
    }
}

int main(void)
{
    char st[120];

    int normR1, normG1, normB1;
    uint16_t rawC1;
    Color_Type color1;

    int normR2, normG2, normB2;
    uint16_t rawC2;
    Color_Type color2;

    uint8_t whiteMissCount = 0;
    Recover_Dir lastRecoverDir = RECOVER_FORWARD;
    Control_Mode prevMode = MODE_STOP;
    Control_Mode currentMode = MODE_STOP;

    const uint16_t speedStraightBoost = 1600;
    const uint16_t speedStraightTransitionBoost = 1600;
    const uint16_t speedStraightCruise = 610;
    const uint16_t speedTurn = 300;
    const uint16_t speedTurnTransitionBoost = 500;
    const uint16_t speedRecover = 610;
    const uint16_t speedRecoverTransitionBoost = 760;
    const uint8_t whiteStopFrames = 12;
    const uint8_t forwardBoostWindow = 3;
    const uint8_t forwardTransitionBoostWindow = 2;
    const uint16_t forwardRampStepUp = 45;
    const uint16_t forwardRampStepDown = 25;

    uint8_t forwardBoostTicks = 0;
    uint8_t forwardTransitionBoostTicks = 0;
    uint16_t currentForwardPulse = 0;
    unsigned int loopCounter = 0;
    const uint8_t logDivider = 6;

    init_LED_PC13();
    Blink_LED();
    Usart_Int(115200);
    I2C_Peripheral_Init(I2C1);
    I2C_Peripheral_Init(I2C2);
    tcs3272_init(I2C1);
    tcs3272_init(I2C2);
    MotorControl_Init();
    Motor_Stop();
    delay(1000000);

    /* ================= KHOI DONG HANH TRINH ================= */
    snprintf(st, sizeof(st), "%s: XP-HA NOI\r\n", TEAM_ID);
    USART_Send_bytes((uint8_t *)st, strlen(st));
    delay(100000);

    // Xac dinh huong di dau tien la Lung Cu
    strcpy(current_target, "LUNGCU");
    Zigbee_SendForward(current_target);

    while(1)
    {
        if (mission_finished) {
            Motor_Stop();
            Blink_LED();
            continue;
        }
        loopCounter++;

        /* Doc cam bien */
        getRGB(I2C1, &normR1, &normG1, &normB1, &rawC1);
        color1 = detectColor(normR1, normG1, normB1, rawC1);
        getRGB(I2C2, &normR2, &normG2, &normB2, &rawC2);
        color2 = detectColor(normR2, normG2, normB2, rawC2);

        /* ================= LOGIC KHOA MAU & RE NHANH ================= */
        // Tim mau noi bat nhat ma xe dang di tren do (Bo qua Trang/Unknown)
        Color_Type seen_color = COLOR_UNKNOWN;
        if (color1 == COLOR_RED || color1 == COLOR_GREEN || color1 == COLOR_BLUE) seen_color = color1;
        else if (color2 == COLOR_RED || color2 == COLOR_GREEN || color2 == COLOR_BLUE) seen_color = color2;

        if (seen_color != COLOR_UNKNOWN) {
            if (seen_color != locked_color) { // Neu thay mau khac mau dang khoa
                if (seen_color == pending_color) {
                    color_lock_timer++; // Tang thoi gian xac nhan

                    if (color_lock_timer > COLOR_LOCK_THRESHOLD) {
                        // ==== THOI GIAN DU: CHINH THUC KHOA MAU MOI ====
                        Color_Type old_locked = locked_color;
                        locked_color = seen_color;
                        color_lock_timer = 0;

                        // Gui log de biet xe da chuyen line
                        snprintf(st, sizeof(st), "[LOG] Locked to %s\r\n", getColorName(locked_color));
                        USART_Send_bytes((uint8_t *)st, strlen(st));

                        // Neu khong phai lan khoa dau tien -> Day la luc xe chuyen nhanh tai Checkpoint
                        if (old_locked != COLOR_UNKNOWN) {
                            // 1. Xe da den muc tieu cu -> Gui CK
                            snprintf(st, sizeof(st), "%s: CK-%s\r\n", TEAM_ID, current_target);
                            USART_Send_bytes((uint8_t *)st, strlen(st));

                            // 2. Cap nhat muc tieu moi dua tren mau cua nhanh re (Logic Giang Vien)
                            if (locked_color == COLOR_GREEN) {
                                strcpy(current_target, "PHUQUOC");
                            } else if (locked_color == COLOR_BLUE) {
                                strcpy(current_target, "TRUONGSA");
                            } else if (locked_color == COLOR_RED) {
                                // Vi du: Do -> Ve Ha Noi hoac di Ca Mau, ban co the sua ten Diem o day
                                strcpy(current_target, "HANOI");
                            }

                            // 3. Gui tin hieu di vao nhanh moi 3 lan
                            Zigbee_SendForward(current_target);
                        }
                    }
                } else {
                    // Bat dau nhin thay mau la -> Chuyen vao trang thai cho (Pending)
                    pending_color = seen_color;
                    color_lock_timer = 1;
                }
            } else {
                // Van dang tren dung line cu -> Reset bo dem
                color_lock_timer = 0;
            }
        }

        /* ================= LOGIC DUNG XE KHI VE DICH ================= */
        // Neu muc tieu hien tai la HANOI va ca 2 mat nhin thay mau trang lien tuc (Ve den khu vuc dung)
        if (strcmp(current_target, "HANOI") == 0 && color1 == COLOR_WHITE && color2 == COLOR_WHITE) {
            white_stop_timer++;
            if (white_stop_timer > 100) {
                snprintf(st, sizeof(st), "%s: KT-HANOI\r\n", TEAM_ID);
                USART_Send_bytes((uint8_t *)st, strlen(st));
                mission_finished = 1;
            }
        } else {
            white_stop_timer = 0;
        }


        /* ================= DUAL SENSOR LINE FOLLOWING ================= */
        uint8_t leftOnLine = isRunColor(color1);
        uint8_t rightOnLine = isRunColor(color2);

        if (leftOnLine && rightOnLine) {
            uint16_t targetForwardPulse;
            if (prevMode != MODE_TRACK_FORWARD) {
                forwardBoostTicks = forwardBoostWindow;
                forwardTransitionBoostTicks = forwardTransitionBoostWindow;
            }
            Motor_MoveForward();
            if (forwardTransitionBoostTicks > 0) {
                targetForwardPulse = speedStraightTransitionBoost;
                forwardTransitionBoostTicks--;
            } else if (forwardBoostTicks > 0) {
                targetForwardPulse = speedStraightBoost;
                forwardBoostTicks--;
            } else {
                targetForwardPulse = speedStraightCruise;
            }

            if (currentForwardPulse < targetForwardPulse) {
                uint16_t up = currentForwardPulse + forwardRampStepUp;
                if (up > targetForwardPulse) currentForwardPulse = targetForwardPulse;
                else currentForwardPulse = up;
            } else if (currentForwardPulse > targetForwardPulse) {
                if (currentForwardPulse > (targetForwardPulse + forwardRampStepDown)) currentForwardPulse -= forwardRampStepDown;
                else currentForwardPulse = targetForwardPulse;
            }

            MotorControl_SetSpeedPulse(currentForwardPulse);
            whiteMissCount = 0;
            lastRecoverDir = RECOVER_FORWARD;
            currentMode = MODE_TRACK_FORWARD;
        } else if (leftOnLine && !rightOnLine) {
            forwardBoostTicks = 0;
            forwardTransitionBoostTicks = 0;
            currentForwardPulse = 0;
            Motor_TurnLeft();
            if (prevMode != MODE_TRACK_LEFT) MotorControl_SetSpeedPulse(speedTurnTransitionBoost);
            else MotorControl_SetSpeedPulse(speedTurn);
            whiteMissCount = 0;
            lastRecoverDir = RECOVER_LEFT;
            currentMode = MODE_TRACK_LEFT;
        } else if (!leftOnLine && rightOnLine) {
            forwardBoostTicks = 0;
            forwardTransitionBoostTicks = 0;
            currentForwardPulse = 0;
            Motor_TurnRight();
            if (prevMode != MODE_TRACK_RIGHT) MotorControl_SetSpeedPulse(speedTurnTransitionBoost);
            else MotorControl_SetSpeedPulse(speedTurn);
            whiteMissCount = 0;
            lastRecoverDir = RECOVER_RIGHT;
            currentMode = MODE_TRACK_RIGHT;
        } else {
            forwardBoostTicks = 0;
            forwardTransitionBoostTicks = 0;
            currentForwardPulse = 0;
            whiteMissCount++;

            if (whiteMissCount <= whiteStopFrames) {
                if (lastRecoverDir == RECOVER_LEFT) Motor_TurnRight();
                else if (lastRecoverDir == RECOVER_RIGHT) Motor_TurnLeft();
                else Motor_MoveBackward();

                if (prevMode != MODE_RECOVER) MotorControl_SetSpeedPulse(speedRecoverTransitionBoost);
                else MotorControl_SetSpeedPulse(speedRecover);
                currentMode = MODE_RECOVER;
            } else {
                Motor_Stop();
                currentMode = MODE_STOP;
            }
        }

        if (currentMode != prevMode) {
            prevMode = currentMode;
        }
    }
}
