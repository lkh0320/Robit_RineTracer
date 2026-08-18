/*
 * main.c
 *
 *
 * [하드웨어 요약]
 *   - 모터: L298N, Timer1 Fast PWM(5kHz)으로 속도 제어
 *       좌측 모터 방향: PB0(IN1), PB1(IN2) / 속도: PB5(OC1A, ENA)
 *       우측 모터 방향: PB2(IN3), PB3(IN4) / 속도: PB6(OC1B, ENB)
 *   - IR 라인센서: 6개, ADC로 읽음. 0번(맨왼쪽)~5번(맨오른쪽)
 *       채널 매핑: {6, 4, 2, 3, 5, 7} (PF6,PF4,PF2,PF3,PF5,PF7)
 *       판정: ADC값 < 임계값 이면 검정(라인)으로 판단
 *       -> Sensor_SetInvertMode(1) 호출 시 흑/백이 반전된 맵도 대응 가능
 *   - PSD(적외선 거리센서) 2개: PF0(ADC0, 우측), PF1(ADC1, 전방)
 *   - LED: PORTA(PA0~PA5)에 센서 감지 상태를 그대로 표시
 *   - 버튼0: PC0, 내부 풀업 사용(누르면 Low) - 시작 버튼
 *   - 버튼(PD2/INT2): 누르면 missionCount +1 (인터럽트)
 *   - 버튼(PD3/INT3): 누르면 missionCount -1 (인터럽트, 0 밑으로는 안 내려감)
 *   - LCD: I2C(PCF8574T) 백팩 HD44780, lcd_i2c.h/i2c.h 참고
 *
 * [센서 판정 파이프라인]
 *   1단계 : 메디안 3샘플    -> 순간적으로 튀는 스파이크 제거
 *   2단계 : EMA 저역통과    -> 잔잔한 흔들림 제거
 *   3단계 : 히스테리시스    -> 경계에서 0/1이 떨리는 채터링 제거
 *
 *   ※ EMA는 이전 값을 기억하므로, 센서를 읽지 않고 100ms 이상 움직인 직후에는
 *      반드시 Sensor_ResetFilter() 또는 Sensor_ReadFresh()를 호출할 것.
 *      그렇지 않으면 "이동 전 위치의 값"이 절반 섞여서 오판이 난다.
 *
 * [동작 순서]
 *   1) 전원 인가 후 정지 상태로 버튼0 입력 대기
 *      (PD2를 누른 채 리셋하면 센서 raw ADC 모니터로 진입)
 *   2) 버튼0 누르면 0.5초 직진 후 라인트레이싱 시작
 *   3) 라인트레이싱 중 양끝(0번, 5번) IR센서가 동시에 검출되면 "미션 지점"으로 판단
 *   4) 미션 동작은 switch문(Mission_Execute)으로 구성 -> 추가/수정 용이
 *
 * Author : lkh06
 */

#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdlib.h>

#include "lcd_i2c.h"
#include "psd.h"


/* ========================================================================
 *  PSD (차단봉 / 벽) 판정 기준
 * ========================================================================
 * PSD는 물체가 가까울수록 ADC 값이 커진다.
 * 아래 두 값은 반드시 실측(LCD 2번째 줄 ADC 표시)으로 튜닝할 것.
 *
 *   거리(cm) = 27222 / ADC - 27.1  기준 대략값
 *     20cm -> ADC 약 576 / 25cm -> 약 521 / 30cm -> 약 476
 *
 * NEAR 와 CLEAR 사이에 간격(히스테리시스)을 둬야
 * 경계값에서 붙었다 떨어졌다 하는 채터링을 막을 수 있다.
 */

#define BARRIER_ADC_NEAR      550   // 이 값 이상 -> 차단봉 가까이 있음(정지)
#define BARRIER_ADC_CLEAR     400   // 이 값 이하 -> 차단봉 올라감(출발)
#define BARRIER_NEAR_STREAK     3

#define BARRIER_NEAR_STREAK     2   // 연속 3회 NEAR 여야 진짜 정지
#define BARRIER_CLEAR_STREAK    8   // 연속 8회 CLEAR 여야 진짜 출발

#define PSD_LCD_PERIOD          8   // 루프 8회마다 LCD 2번째 줄 갱신


#define M5_CROSS_LIMIT      15   // 교차선 이 횟수를 지나면 구간 종료
#define M5_SPEED            45   // 주행 속도(%). 느릴수록 안정적
#define M5_STEER_GAIN        8   // 비례 조향 세기. 흔들리면 낮추고 굼뜨면 올린다
#define M5_STEP_MS          12   // 제어 주기(ms)
#define M5_ENTRY_MS        250   // 진입 마커 통과 직진 시간
#define M5_EXIT_MS         250   // 종료 후 다음 구간으로 빠져나가는 직진 시간
#define M5_CROSS_PASS_MS   380   // 교차선 통과 직진 시간
#define M5_CORNER_PASS_MS  120   // 코너 판정 전 직진 시간
#define M5_REARM_CLEAR       4   // 양끝이 이 횟수 연속 풀려야 다음 교차선을 센다
#define M5_LOCK_LOOPS       14   // 이벤트 직후 재트리거 금지 루프 수
#define M5_LOST_LIMIT        4   // 연속 미검출 이 횟수 넘으면 진짜 실종
#define M5_WIDE_BITS         4   // 이 개수 이상 켜지면 "넓게 검출" = 코너
#define M5_TURN_TIMEOUT   2500   // 정렬 회전 최대 시간(ms)
#define M5_SCAN_TIMEOUT   1800   // 한 방향 스캔 최대 시간(ms)
#define M5_BACK_MS         250   // 라인 실종 시 후진량(ms)
#define M5_GUARD_LOOPS    4000   // 무한루프 방지 상한
#define M5_WIN_LOOPS         10   // 교차로 판정 시간창 (루프 수)
#define M5_CROSS_BITS        5   // 시간창 안에서 이 개수 이상 켜지면 교차로
/* ========================================================================
 *  모터 설정
 * ======================================================================== */

// 방향 제어 핀
#define MOTOR_L_IN1     PB0
#define MOTOR_L_IN2     PB1
#define MOTOR_R_IN1     PB2
#define MOTOR_R_IN2     PB3

// PWM(속도) 핀 - Timer1 하드웨어 고정: OC1A=PB5, OC1B=PB6
#define MOTOR_L_PWM_PIN PB5
#define MOTOR_R_PWM_PIN PB6

// 모터 장착 방향 보정 (실측 기준: 우측만 반전 필요)
#define MOTOR_L_INVERT  0
#define MOTOR_R_INVERT  1

// PWM TOP값 (5kHz = 16MHz / (8 * (399+1)))
#define MOTOR_PWM_TOP   399

// 기본 주행 속도 초기값 (0~100%). 실제 사용값은 motorBaseSpeed 변수이며
// Motor_SetBaseSpeed()로 런타임에 바꿀 수 있다.
#define BASE_SPEED_DEFAULT   60


static uint8_t Motor_ClampPercent(int16_t value)
{
    if (value < 0)   return 0;
    if (value > 100) return 100;
    return (uint8_t)value;
}



// 현재 적용 중인 기본 주행 속도 (0~100%)
static uint8_t motorBaseSpeed = BASE_SPEED_DEFAULT;

// 기본 주행 속도를 변경한다. 범위를 벗어나면 0~100으로 자동 clamp된다.
// 이후 Motor_Forward / Motor_TurnLeft 등 모든 이동 함수가 이 값을 사용한다.
static void Motor_SetBaseSpeed(uint8_t percent)
{
    motorBaseSpeed = Motor_ClampPercent(percent);
}

static void Motor_SetSpeed(uint8_t leftPercent, uint8_t rightPercent)
{
    leftPercent  = Motor_ClampPercent(leftPercent);
    rightPercent = Motor_ClampPercent(rightPercent);

    OCR1A = (uint16_t)((uint32_t)MOTOR_PWM_TOP * leftPercent  / 100);
    OCR1B = (uint16_t)((uint32_t)MOTOR_PWM_TOP * rightPercent / 100);
}

static void Motor_SetLeftDir(uint8_t forward)
{
#if MOTOR_L_INVERT
    forward = !forward;
#endif
    if (forward)
    {
        PORTB |=  (1 << MOTOR_L_IN1);
        PORTB &= ~(1 << MOTOR_L_IN2);
    }
    else
    {
        PORTB &= ~(1 << MOTOR_L_IN1);
        PORTB |=  (1 << MOTOR_L_IN2);
    }
}

static void Motor_SetRightDir(uint8_t forward)
{
#if MOTOR_R_INVERT
    forward = !forward;
#endif
    if (forward)
    {
        PORTB |=  (1 << MOTOR_R_IN1);
        PORTB &= ~(1 << MOTOR_R_IN2);
    }
    else
    {
        PORTB &= ~(1 << MOTOR_R_IN1);
        PORTB |=  (1 << MOTOR_R_IN2);
    }
}

static void Motor_Init(void)
{
    DDRB |= (1 << MOTOR_L_IN1) | (1 << MOTOR_L_IN2) |
            (1 << MOTOR_R_IN1) | (1 << MOTOR_R_IN2) |
            (1 << MOTOR_L_PWM_PIN) | (1 << MOTOR_R_PWM_PIN);

    PORTB &= ~((1 << MOTOR_L_IN1) | (1 << MOTOR_L_IN2) |
               (1 << MOTOR_R_IN1) | (1 << MOTOR_R_IN2));

    // Timer1 Fast PWM(모드14, ICR1=TOP), OC1A/OC1B 비반전, 분주비 8
    ICR1 = MOTOR_PWM_TOP;
    TCCR1A = (1 << COM1A1) | (1 << COM1B1) | (1 << WGM11);
    TCCR1B = (1 << WGM13)  | (1 << WGM12)  | (1 << CS11);

    OCR1A = 0;
    OCR1B = 0;
}

static void Motor_Stop(void)
{
    PORTB &= ~((1 << MOTOR_L_IN1) | (1 << MOTOR_L_IN2) |
               (1 << MOTOR_R_IN1) | (1 << MOTOR_R_IN2));
    Motor_SetSpeed(0, 0);
}

static void Motor_Forward(void)
{
    Motor_SetLeftDir(1);
    Motor_SetRightDir(1);
    Motor_SetSpeed(motorBaseSpeed, motorBaseSpeed);
}

static void Motor_Backward(void)
{
    Motor_SetLeftDir(0);
    Motor_SetRightDir(0);
    Motor_SetSpeed(motorBaseSpeed, motorBaseSpeed);
}

static void Motor_TurnLeft(void)
{
    Motor_SetRightDir(1);
    Motor_SetSpeed(0, motorBaseSpeed);
}

static void Motor_TurnRight(void)
{
    Motor_SetLeftDir(1);
    Motor_SetSpeed(motorBaseSpeed, 0);
}

static void Motor_PivotLeft(void)
{
    Motor_SetLeftDir(0);
    Motor_SetRightDir(1);
    Motor_SetSpeed(motorBaseSpeed, motorBaseSpeed);
}

static void Motor_PivotRight(void)
{
    Motor_SetLeftDir(1);
    Motor_SetRightDir(0);
    Motor_SetSpeed(motorBaseSpeed, motorBaseSpeed);
}


/* ========================================================================
 *  IR 라인센서 설정
 * ======================================================================== */

#define SENSOR_COUNT      6

// 양끝(맨 왼쪽 0번 + 맨 오른쪽 5번) IR센서가 "동시에" 검출되었는지 볼 때 쓰는 마스크
#define SENSOR_END_MASK   ((1 << 0) | (1 << (SENSOR_COUNT - 1)))  // 0x21

// 왼쪽(0번)부터 오른쪽(5번) 순서의 ADC 채널 번호
static const uint8_t SENSOR_CHANNEL[SENSOR_COUNT] = { 6, 4, 2, 3, 5, 7 };

// 일반 맵 : ADC값이 이 값보다 작으면 검정(라인)으로 판단
static const uint16_t SENSOR_THRESHOLD[SENSOR_COUNT]     = { 165, 300, 300, 300, 300, 300 };

// 반전 맵 : ADC값이 이 값보다 크면 흰색(라인)으로 판단
static const uint16_t SENSOR_THRESHOLD_INV[SENSOR_COUNT] = { 130, 130, 130, 130, 130, 130 };

#define ADC_TIMEOUT_LOOPS  10000

/* ===== 센서 필터 파라미터 ===== */
#define SENSOR_EMA_SHIFT   1       // LPF 세기. 0(끔) / 1(빠름) ~ 3(느림/부드러움)
#define SENSOR_HYST        25      // 일반 맵 히스테리시스 폭(ADC LSB)
#define SENSOR_HYST_INV    15      // 반전 맵 히스테리시스 폭(마진이 좁으므로 작게)
#define SENSOR_SAMPLE_GAP  30      // 메디안 샘플 간격(us). PWM 위상을 분산시킴
#define ADC_INVALID        0xFFFFu // ADC 실패 표시(진짜 0과 구분하기 위함)

static uint16_t sensorAcc[SENSOR_COUNT];  // EMA 누산기 (실제값 << SHIFT)
static uint16_t sensorLast[SENSOR_COUNT];  // 마지막 필터 통과값 (표시/진단용)
static uint8_t  sensorState = 0;          // 히스테리시스용 직전 판정 결과

static void Sensor_ResetFilter(void);     // 전방 선언

// 맵의 흑/백이 반전된 경우(라인이 밝은 색, 바닥이 어두운 색)를 대비한 반전 모드
// 0 = 기본(어두운 값 감지 시 라인으로 판단), 1 = 반전
static uint8_t sensorInvertMode = 0;

static void Sensor_SetInvertMode(uint8_t invert)
{
    uint8_t next = invert ? 1 : 0;
    if (next != sensorInvertMode)
    {
        sensorInvertMode = next;
        Sensor_ResetFilter();   // 임계 의미가 뒤집히므로 필터/상태 리셋
    }
}

static void Sensor_DisableJTAG(void)
{
    uint8_t sregBackup = SREG;
    cli();
    MCUCSR |= (1 << JTD);
    MCUCSR |= (1 << JTD);
    SREG = sregBackup;
}

static void Sensor_Init(void)
{
    Sensor_DisableJTAG(); // PF4~PF7을 ADC/GPIO로 쓰기 위해 JTAG 비활성화

    DDRF &= ~((1 << PF2) | (1 << PF3) | (1 << PF4) |
              (1 << PF5) | (1 << PF6) | (1 << PF7));
    PORTF &= ~((1 << PF2) | (1 << PF3) | (1 << PF4) |
               (1 << PF5) | (1 << PF6) | (1 << PF7));

    ADMUX  = (1 << REFS0); // 기준전압 AVCC, 오른쪽 정렬
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0); // 분주비 128

    Sensor_ResetFilter();  // 기동 시 필터를 현재값으로 미리 채움
}

static uint16_t Sensor_ReadChannel(uint8_t channel)
{
    ADMUX = (ADMUX & 0xE0) | (channel & 0x1F);
    _delay_us(10);            // MUX 전환 후 S/H 안정화
    ADCSRA |= (1 << ADSC);

    uint16_t timeoutCounter = 0;
    while (ADCSRA & (1 << ADSC))
    {
        if (++timeoutCounter >= ADC_TIMEOUT_LOOPS)
        {
            ADCSRA &= ~(1 << ADSC);
            ADCSRA |=  (1 << ADEN);
            return ADC_INVALID;   // 0 대신 별도 값 (진짜 ADC 0과 구분)
        }
    }
    return ADC;
}

static uint16_t Sensor_Median3(uint16_t a, uint16_t b, uint16_t c)
{
    uint16_t t;
    if (a > b) { t = a; a = b; b = t; }
    if (b > c) { t = b; b = c; c = t; }
    if (a > b) { t = a; a = b; b = t; }
    return b;   // 중앙값
}

// 필터를 현재 센서값으로 즉시 채운다 (기동 / 모드전환 / 긴 이동 직후)
static void Sensor_ResetFilter(void)
{
    for (uint8_t i = 0; i < SENSOR_COUNT; i++)
    {
        uint16_t v = Sensor_ReadChannel(SENSOR_CHANNEL[i]);
        if (v == ADC_INVALID) v = 512;
        sensorAcc[i] = (uint16_t)(v << SENSOR_EMA_SHIFT);
    }
    sensorState = 0;
}

// 한 채널을 3회 읽어 중앙값을 취하고, EMA(1차 IIR LPF)를 통과시킨 값을 반환
static uint16_t Sensor_ReadFiltered(uint8_t index)
{
    uint16_t s[3];
    uint8_t  n = 0;
    uint16_t med;
    uint16_t acc = sensorAcc[index];

    for (uint8_t k = 0; k < 3; k++)
    {
        uint16_t v = Sensor_ReadChannel(SENSOR_CHANNEL[index]);
        if (v != ADC_INVALID) s[n++] = v;
        _delay_us(SENSOR_SAMPLE_GAP);
    }

    if (n == 0) return (uint16_t)(acc >> SENSOR_EMA_SHIFT);  // 전부 실패 -> 이전값 유지

    if      (n == 1) med = s[0];
    else if (n == 2) med = (uint16_t)((s[0] + s[1]) >> 1);
    else             med = Sensor_Median3(s[0], s[1], s[2]);

    // EMA :  acc = acc - acc/2^k + med   ,   filt = acc / 2^k
    // (누산기를 2^k배로 유지해서 정수 나눗셈 손실 없이 소수부를 보존한다)
    acc = (uint16_t)(acc - (acc >> SENSOR_EMA_SHIFT) + med);
    sensorAcc[index] = acc;

    return (uint16_t)(acc >> SENSOR_EMA_SHIFT);
}

// 6개 센서의 감지 여부를 비트마스크로 반환한다. bit0=왼쪽 ... bit5=오른쪽
// ON 조건은 원래 임계값 그대로, OFF 조건만 HYST만큼 어렵게 두는 비대칭 히스테리시스.
// -> 검출 감도는 유지하면서 경계에서의 채터링만 사라진다.
static uint8_t Sensor_ReadDigitalAll(void)
{
    for (uint8_t i = 0; i < SENSOR_COUNT; i++)
    {
        int16_t v  = (int16_t)Sensor_ReadFiltered(i);
		sensorLast[i] = (uint16_t)v; 
        int16_t th = sensorInvertMode ? (int16_t)SENSOR_THRESHOLD_INV[i]
                                      : (int16_t)SENSOR_THRESHOLD[i];
        uint8_t on = (uint8_t)((sensorState >> i) & 1);

        if (sensorInvertMode)
        {
            // 밝은(값이 큰) 쪽이 라인
            if      (!on && v > th)                   on = 1;
            else if ( on && v < th - SENSOR_HYST_INV) on = 0;
        }
        else
        {
            // 어두운(값이 작은) 쪽이 라인
            if      (!on && v < th)               on = 1;
            else if ( on && v > th + SENSOR_HYST) on = 0;
        }

        if (on) sensorState |=  (uint8_t)(1 << i);
        else    sensorState &= (uint8_t)~(1 << i);
    }
    return sensorState;
}

// 이동 직후처럼 "지금 이 위치의 값"이 필요할 때 사용한다.
// 필터 이력과 히스테리시스 상태를 모두 버리고 새로 측정한다.
// (연속 주행 중에는 쓰지 말 것 - EMA 효과가 사라진다)
static uint8_t Sensor_ReadFresh(void)
{
    Sensor_ResetFilter();       // 누산기를 현재 측정값으로 재충전 + sensorState = 0
    Sensor_ReadDigitalAll();    // 워밍업 1회
    return Sensor_ReadDigitalAll();
}


/* ========================================================================
 *  LED 설정
 * ======================================================================== */

#define LED_DDR     DDRA
#define LED_PORT    PORTA
#define LED_MASK    0x3F   // PA0~PA5 (센서 0~5번에 대응)

static void LED_Init(void)
{
    LED_DDR  |= LED_MASK;
    LED_PORT |= LED_MASK; // active-low LED: High = 꺼짐 -> 초기 상태는 전부 꺼짐
}

static void LED_ShowSensors(uint8_t detectedMask)
{
    LED_PORT = (LED_PORT & ~LED_MASK) | (~detectedMask & LED_MASK);
}


/* ========================================================================
 *  미션 카운트 (전역 상태)
 * ======================================================================== */

// 현재 진행 중인 미션 번호.
// - 라인트레이싱 중 미션 지점(양끝 센서 동시 검출) 도달 시 메인 루프에서 +1
// - PD2/PD3 버튼 인터럽트로 수동 증감도 가능
volatile uint8_t missionCount = 0;

// ISR 안에서 직접 LCD(I2C)를 갱신하면 인터럽트가 오래 걸리므로,
// ISR은 이 플래그만 세우고 실제 LCD 갱신은 메인 루프에서 수행한다.
static volatile uint8_t missionDisplayDirty = 0;


/* ========================================================================
 *  버튼0 (PC0) 설정
 * ======================================================================== */

#define BUTTON0_DDR   DDRC
#define BUTTON0_PORT  PORTC
#define BUTTON0_PIN   PINC
#define BUTTON0_BIT   PC0

static void Button_Init(void)
{
    BUTTON0_DDR  &= ~(1 << BUTTON0_BIT);
    BUTTON0_PORT |=  (1 << BUTTON0_BIT); // 내부 풀업 사용 -> 누르면 Low
}

static uint8_t Button0_IsPressed(void)
{
    return !(BUTTON0_PIN & (1 << BUTTON0_BIT));
}

// 버튼0이 눌릴 때까지 대기(디바운스 포함), 눌렀다 떼는 것까지 확인 후 리턴
static void Button_WaitForStart(void)
{
    while (1)
    {
        if (Button0_IsPressed())
        {
            _delay_ms(20); // 디바운스
            if (Button0_IsPressed())
            {
                break;
            }
        }
    }

    // 버튼을 뗄 때까지 대기 (한 번 누름당 한 번만 시작되도록)
    while (Button0_IsPressed());
    _delay_ms(20);
}


/* ========================================================================
 *  PD2 / PD3 미션 카운트 수동 증감 인터럽트 (INT2 / INT3)
 *   - PD2(INT2) 누르면 missionCount + 1
 *   - PD3(INT3) 누르면 missionCount - 1 (0 밑으로는 내려가지 않음)
 * ======================================================================== */

static void MissionButtons_Init(void)
{
    // PD2, PD3 입력 + 내부 풀업 (버튼 누르면 Low)
    DDRD  &= ~((1 << PD2) | (1 << PD3));
    PORTD |=  (1 << PD2) | (1 << PD3);

    // 하강 에지(누르는 순간)에서 인터럽트 발생하도록 설정
    EICRA |= (1 << ISC21) | (1 << ISC31);

    // 설정 전에 이미 걸려있을 수 있는 인터럽트 플래그 클리어
    EIFR |= (1 << INTF2) | (1 << INTF3);

    // INT2, INT3 인터럽트 활성화
    EIMSK |= (1 << INT2) | (1 << INT3);
}

// PD2 -> missionCount + 1
ISR(INT2_vect)
{
    _delay_ms(20); // 디바운스 대기

    if (!(PIND & (1 << PD2))) // 대기 후에도 여전히 눌려있으면 유효한 입력으로 인정
    {
        missionCount++;
        missionDisplayDirty = 1;
    }

    EIFR |= (1 << INTF2); // 디바운스 중 발생했을 수 있는 추가 에지(바운스) 무시
}

// PD3 -> missionCount - 1
ISR(INT3_vect)
{
    _delay_ms(20); // 디바운스 대기

    if (!(PIND & (1 << PD3)))
    {
        if (missionCount > 0)
        {
            missionCount--;
        }
        missionDisplayDirty = 1;
    }

    EIFR |= (1 << INTF3);
}


/* ========================================================================
 *  LCD 표시 헬퍼
 * ======================================================================== */

static void LCD_ShowMission(uint8_t missionNumber)
{
    char buf[6];

    LCD_Clear();
    LCD_StringXY(0, 0, "Mission:");

    itoa(missionNumber + 1, buf, 10);
    LCD_StringXY(0, 9, buf);
}

static uint8_t Sensor_FormatOne(char *dst, uint8_t index, uint16_t value)
{
    char num[8];
    uint8_t i = 0;
    const char *p;

    dst[i++] = (char)('0' + index);
    dst[i++] = ':';
    itoa(value, num, 10);
    for (p = num; *p; p++) dst[i++] = *p;

    return i;
}

// LCD 2번째 줄에 "C:3 [..##..]" 형태로 표시 (교차선 카운트 + 센서 비트맵)
static void LCD_ShowStep(uint8_t step, uint8_t detected)
{
    char line[17];
    char num[8];
    uint8_t i = 0;
    const char *p;

    line[i++] = 'C';
    line[i++] = ':';
    itoa(step, num, 10);
    for (p = num; *p; p++) line[i++] = *p;

    line[i++] = ' ';
    line[i++] = '[';
    for (uint8_t s = 0; s < SENSOR_COUNT; s++)
    {
        line[i++] = (detected & (1 << s)) ? '#' : '.';
    }
    line[i++] = ']';

    while (i < 16) line[i++] = ' ';
    line[i] = '\0';

    LCD_StringXY(1, 0, line);
}

// LCD 1번째 줄에 "0:245 5:812" 형태로 0번/5번 센서 값 표시
static void LCD_ShowEnds(uint16_t v0, uint16_t v5)
{
	char line[17];
	uint8_t i;

	i  = Sensor_FormatOne(line, 0, v0);
	line[i++] = ' ';
	i += Sensor_FormatOne(&line[i], 5, v5);
	while (i < 16) line[i++] = ' ';
	line[i] = '\0';

	LCD_StringXY(0, 0, line);
}

// LCD 2번째 줄에 "A:576 D:20.1" 형태로 표시한다.
// LCD_Clear()를 쓰지 않고 공백으로 채워서 덮어쓰므로 깜빡임이 없고,
// 1번째 줄(Mission 표시)도 그대로 유지된다.
static void LCD_ShowPSD(uint16_t adc, int16_t dist10)
{
    char line[17];
    char num[8];
    uint8_t i = 0;
    const char *p;

    line[i++] = 'A';
    line[i++] = ':';
    itoa(adc, num, 10);
    for (p = num; *p; p++) line[i++] = *p;

    line[i++] = ' ';
    line[i++] = 'D';
    line[i++] = ':';
    if (dist10 < 0) dist10 = 0;
    itoa(dist10 / 10, num, 10);
    for (p = num; *p; p++) line[i++] = *p;
    line[i++] = '.';
    line[i++] = (char)('0' + (dist10 % 10));

    while (i < 16) line[i++] = ' ';   // 남은 칸 공백으로 지우기
    line[i] = '\0';

    LCD_StringXY(1, 0, line);
}


/* ========================================================================
 *  센서 실측 모니터
 *   1줄 : 센서 2개씩 필터 통과 ADC 값 (PD2로 페이지 전환)
 *   2줄 : N/I(모드) + 검출 비트맵
 *   PD3 : 일반 <-> 반전 모드 토글  /  버튼0 : 종료
 *
 *  ※ 반드시 sei() 이전에 호출할 것 (PD2/PD3를 폴링으로 쓰기 때문)
 * ======================================================================== */

static void Sensor_RawMonitor(void)
{
    uint8_t page = 0;

    // 진입할 때 누르고 있던 PD2를 뗄 때까지 대기
    while (!(PIND & (1 << PD2)));
    _delay_ms(50);

    LCD_Clear();

    while (!Button0_IsPressed())
    {
        uint16_t raw[SENSOR_COUNT];
        char line[17];
        uint8_t i;
        uint8_t base = (uint8_t)(page * 2);
        uint8_t detected;

        for (i = 0; i < SENSOR_COUNT; i++)
        {
            raw[i] = Sensor_ReadFiltered(i);
        }

        detected = Sensor_ReadDigitalAll();
        LED_ShowSensors(detected);

        // --- 1줄 : ADC 값 2개 ---
        i  = Sensor_FormatOne(line, base, raw[base]);
        line[i++] = ' ';
        i += Sensor_FormatOne(&line[i], (uint8_t)(base + 1), raw[base + 1]);
        while (i < 16) line[i++] = ' ';
        line[i] = '\0';
        LCD_StringXY(0, 0, line);

        // --- 2줄 : 모드 + 검출 비트맵 ---
        i = 0;
        line[i++] = sensorInvertMode ? 'I' : 'N';
        line[i++] = '[';
        for (uint8_t s = 0; s < SENSOR_COUNT; s++)
        {
            line[i++] = (detected & (1 << s)) ? '#' : '.';
        }
        line[i++] = ']';
        while (i < 16) line[i++] = ' ';
        line[i] = '\0';
        LCD_StringXY(1, 0, line);

        // PD2 : 페이지 전환 (0,1 -> 2,3 -> 4,5)
        if (!(PIND & (1 << PD2)))
        {
            page = (uint8_t)((page + 1) % 3);
            _delay_ms(300);
        }

        // PD3 : 반전 모드 토글
        if (!(PIND & (1 << PD3)))
        {
            Sensor_SetInvertMode(!sensorInvertMode);
            _delay_ms(300);
        }

        _delay_ms(120);
    }

    Sensor_SetInvertMode(0);   // 모니터 종료 시 일반 모드로 복구
    while (Button0_IsPressed());
    _delay_ms(50);
}


/* ========================================================================
 *  라인 판정 / 주행 헬퍼
 * ======================================================================== */

// 기본 라인트레이싱 한 스텝 (5분기 if/else 방식)
static void LineTracing(uint8_t detected)
{
    if (detected & (1 << 0))
    {
        // 맨 왼쪽 감지 -> 제자리 좌회전
        Motor_PivotLeft();
    }
    else if (detected & (1 << 5))
    {
        // 맨 오른쪽 감지 -> 제자리 우회전
        Motor_PivotRight();
    }
    else if (detected & (1 << 1))
    {
        // 1번 감지 -> 좌회전
        Motor_TurnLeft();
    }
    else if (detected & (1 << 4))
    {
        // 4번 감지 -> 우회전
        Motor_TurnRight();
    }
    else
    {
        // 2,3번 감지 또는 전부 미감지 -> 직진
        Motor_Forward();
    }

    _delay_ms(15);
}

static uint8_t Bits_Count(uint8_t v)
{
    uint8_t n = 0;
    while (v) { n += (v & 1); v >>= 1; }
    return n;
}

static uint8_t Line_HasCenter(uint8_t d) { return (d & ((1 << 2) | (1 << 3))) ? 1 : 0; }
static uint8_t Line_OnLeft(uint8_t d)    { return (d & ((1 << 0) | (1 << 1))) ? 1 : 0; }

// 라인 중심 오차. -5(맨왼쪽) ~ +5(맨오른쪽). 라인 없으면 0
static int8_t Line_Error(uint8_t d)
{
    static const int8_t W[SENSOR_COUNT] = { -5, -3, -1, 1, 3, 5 };
    int16_t sum = 0;
    uint8_t n = 0;

    for (uint8_t i = 0; i < SENSOR_COUNT; i++)
    {
        if (d & (1 << i)) { sum += W[i]; n++; }
    }
    if (n == 0) return 0;
    return (int8_t)(sum / n);
}

// 비례 조향. 오차가 크면 안쪽 바퀴가 역방향으로 돌아 자연스럽게 급회전이 된다.
// 5분기 if/else(LineTracing)보다 좌우 흔들림이 훨씬 적다.
static void Line_Steer(int8_t err)
{
    int16_t base = (int16_t)motorBaseSpeed;
    int16_t adj  = (int16_t)err * M5_STEER_GAIN;
    int16_t l    = base + adj;
    int16_t r    = base - adj;

    Motor_SetLeftDir(l >= 0);
    Motor_SetRightDir(r >= 0);
    Motor_SetSpeed((uint8_t)(l < 0 ? -l : l), (uint8_t)(r < 0 ? -r : r));
}

static void Drive_Straight(uint16_t ms)
{
    Motor_SetLeftDir(1);
    Motor_SetRightDir(1);
    Motor_SetSpeed(motorBaseSpeed, motorBaseSpeed);
    for (uint16_t t = 0; t < ms; t += 10) _delay_ms(10);
}

static void Drive_Back(uint16_t ms)
{
    Motor_Backward();
    for (uint16_t t = 0; t < ms; t += 10) _delay_ms(10);
    Motor_Stop();
}

static uint8_t Sensor_ReadStable(void)
{
	return Sensor_ReadDigitalAll();   // 이미 메디안+EMA+히스테리시스 적용됨
}

// 제자리 회전하며 중앙 센서가 라인을 잡을 때까지. 1=성공 0=타임아웃
static uint8_t Turn_UntilCenter(uint8_t left, uint16_t timeoutMs)
{
    uint16_t elapsed = 0;

    while (elapsed < timeoutMs)
    {
        uint8_t d = Sensor_ReadDigitalAll();
        LED_ShowSensors(d);

        if (Line_HasCenter(d))
        {
            Motor_Stop();
            _delay_ms(50);
            return 1;
        }

        if (left) Motor_PivotLeft();
        else      Motor_PivotRight();

        _delay_ms(M5_STEP_MS);
        elapsed += (M5_STEP_MS + 3);   // 센서 읽기 시간까지 대략 반영
    }

    Motor_Stop();
    return 0;
}

static uint8_t Scan_ForLine(void)
{
	Drive_Back(M5_BACK_MS);
	_delay_ms(80);
	
	if (Bits_Count(Sensor_ReadStable()) != 0) return 1;
	
	if (Turn_UntilCenter(0, M5_SCAN_TIMEOUT))     return 1;  // 오른쪽 훑기
	if (Turn_UntilCenter(1, M5_SCAN_TIMEOUT * 2)) return 1;  // 되돌아오며 왼쪽까지
	
	Motor_Stop();
	return 0;
}

// 제자리 회전으로 다음 라인을 잡는다.
// blindMs 동안은 센서를 무시하고 무조건 돈다 -> 진입 라인을 확실히 벗어난다.
// 그 뒤부터 중앙 센서가 라인을 잡으면 정지. 1=성공 0=타임아웃
// 90도가 넘는 회전은 blindMs를 크게 줘서 목표 라인 근처까지 밀어 넣는다.
static uint8_t Turn_ToLine(uint8_t left, uint16_t blindMs, uint16_t timeoutMs)
{
	uint16_t elapsed;

	if (left) Motor_PivotLeft();
	else      Motor_PivotRight();

	for (uint16_t t = 0; t < blindMs; t += 10) _delay_ms(10);
	elapsed = blindMs;

	Sensor_ResetFilter();   // 회전 중 쌓인 필터 이력 폐기

	while (elapsed < timeoutMs)
	{
		uint8_t d = Sensor_ReadDigitalAll();
		LED_ShowSensors(d);

		if (Line_HasCenter(d))
		{
			Motor_Stop();
			_delay_ms(50);
			return 1;
		}

		if (left) Motor_PivotLeft();
		else      Motor_PivotRight();

		_delay_ms(M5_STEP_MS);
		elapsed += (M5_STEP_MS + 3);
	}

	Motor_Stop();
	return 0;
}


// 0번(맨 왼쪽) 센서가 라인을 잡을 때까지 지정한 방식으로 계속 움직인다.
//   dir : 1=전진 2=우회전 3=제자리우회전 4=좌회전 5=제자리좌회전 6=후진
static void Until_Left(int dir)
{
    uint8_t detect = 0;
    while (detect != 1)
    {
        uint8_t detected = Sensor_ReadDigitalAll();
        LED_ShowSensors(detected);

        if (detected & (1 << 0)) detect = 1;

        if      (dir == 1) { Motor_Forward();    _delay_ms(10); }
        else if (dir == 2) { Motor_TurnRight();  }
        else if (dir == 3) { Motor_PivotRight(); }
        else if (dir == 4) { Motor_TurnLeft();   }
        else if (dir == 5) { Motor_PivotLeft();  }
        else if (dir == 6) { Motor_Backward();   }

        _delay_ms(15);
    }
}

// 5번(맨 오른쪽) 센서가 라인을 잡을 때까지 지정한 방식으로 계속 움직인다.
static void Until_Right(int dir)
{
    uint8_t detect = 0;
    while (detect != 1)
    {
        uint8_t detected = Sensor_ReadDigitalAll();
        LED_ShowSensors(detected);

        if (detected & (1 << 5)) detect = 1;

        if      (dir == 1) { Motor_Forward();    _delay_ms(10); }
        else if (dir == 2) { Motor_TurnRight();  }
        else if (dir == 3) { Motor_PivotRight(); }
        else if (dir == 4) { Motor_TurnLeft();   }
        else if (dir == 5) { Motor_PivotLeft();  }
        else if (dir == 6) { Motor_Backward();   }

        _delay_ms(15);
    }
}


/* ========================================================================
 *  미션 수행 (switch문 기반, 미션 추가/수정은 case만 늘리면 됨)
 * ======================================================================== */

static void Mission_Execute(uint8_t missionNumber)
{
    switch (missionNumber)
    {
        case 1:
        {
            // 미션 지점 진입 -> 좌회전 후 정지
            Motor_Forward();
            _delay_ms(200);
            Motor_Stop();
            _delay_ms(100);
            Until_Left(5);
            Motor_Stop();
            _delay_ms(100);

            uint8_t count = 1;
            while (count != 3)
            {
                uint8_t detected = Sensor_ReadDigitalAll();
                LineTracing(detected);
                LED_ShowSensors(detected);

                if ((detected & SENSOR_END_MASK) == SENSOR_END_MASK && (count == 1))
                {
                    Motor_Forward();
                    _delay_ms(400);
                    Until_Right(2);
                    Motor_Stop();
                    _delay_ms(300);
                    Motor_Forward();
                    _delay_ms(200);
                    count++;
                }
                else if ((detected & SENSOR_END_MASK) == SENSOR_END_MASK && (count == 2))
                {
                    Motor_Forward();
                    _delay_ms(200);
                    Motor_Stop();
                    _delay_ms(100);
                    Until_Right(3);
                    Motor_Stop();
                    _delay_ms(100);
                    count++;
                }
            }

            Motor_Backward();
            _delay_ms(200);
            break;
        }

        case 2:
        {
            Motor_Forward();
            _delay_ms(300);
            Motor_Stop();
            _delay_ms(50);
            Sensor_ResetFilter();   // 진입 이동 중 쌓인 필터 이력 폐기

            uint8_t count = 1;
            while (count != 2)
            {
                uint8_t detected = Sensor_ReadDigitalAll();
                LED_ShowSensors(detected);
                _delay_ms(5);

                if (detected & (1 << 0) || detected & (1 << 1))
                {
                    Motor_Stop();
                    _delay_ms(100);
                    Motor_Backward();
                    _delay_ms(300);
                    Motor_PivotRight();
                    _delay_ms(330);
                    Motor_Stop();
                    _delay_ms(500);

                    Sensor_ResetFilter();
                }
                else if (detected & (1 << 4) || detected & (1 << 5))
                {
                    Motor_Stop();
                    _delay_ms(100);
                    Motor_Backward();
                    _delay_ms(400);
                    Motor_PivotLeft();
                    _delay_ms(420);
                    Motor_Forward();
                    _delay_ms(150);
                    Motor_Stop();
                    _delay_ms(100);

                    uint8_t detected2 = Sensor_ReadFresh();
                    LED_ShowSensors(detected2);
                    _delay_ms(500);

                    if (detected2 & (1 << 4) || detected2 & (1 << 2) || detected2 & (1 << 3) ||
                        detected2 & (1 << 0) || detected2 & (1 << 1))
                    {
                        PORTA = 0x00;

                        Motor_PivotRight();
                        _delay_ms(150);
                        Motor_Forward();
                        _delay_ms(1000);
                        Until_Right(4);
                        Motor_Stop();
                        _delay_ms(100);
                        PORTA = 0xFF;
                        count++;
                        break;
                    }

                    Sensor_ResetFilter();
                    Motor_PivotLeft();
                    _delay_ms(100);
                    Motor_Forward();
                    _delay_ms(150);
                    Motor_Stop();
                    _delay_ms(100);

                    detected2 = Sensor_ReadFresh();
                    LED_ShowSensors(detected2);
                    _delay_ms(500);

                    if (detected2 & (1 << 4) || detected2 & (1 << 2) || detected2 & (1 << 3) ||
                        detected2 & (1 << 0) || detected2 & (1 << 1))
                    {
                        PORTA = 0x00;
                        _delay_ms(100);
                        Motor_PivotRight();
                        _delay_ms(80);
                        Motor_Forward();
                        _delay_ms(1200);
                        Until_Right(5);
                        Motor_Stop();
                        _delay_ms(100);
                        PORTA = 0xFF;
                        count++;
                        break;
                    }

                    Motor_Stop();
                    _delay_ms(100);
                    Motor_Backward();
                    _delay_ms(350);
                    Motor_PivotLeft();
                    _delay_ms(100);
                    Motor_Stop();
                    _delay_ms(100);

                    Sensor_ResetFilter();
                }
                else
                {
                    Motor_Forward();
                }

                _delay_ms(10);
            }

            missionCount++;
			_delay_ms(10);
			LCD_ShowMission(missionCount);
			Mission_Execute(missionCount);
            break;
        }

        case 3:
        {
            Motor_SetBaseSpeed(50);
			Motor_Forward();
            _delay_ms(500);
			Motor_Stop();
			_delay_ms(500);
			
			// ------------------------------------------------------------
            // 3번 미션 : 차단봉
            //   1) 전방 PSD 필터를 채워서 평균값 안정화
            //   2) 라인트레이싱을 계속하면서 차단봉까지 접근
            //   3) 연속 BARRIER_NEAR_STREAK 회 근접 판정되면 정지
            //   4) 차단봉이 올라가서 연속 BARRIER_CLEAR_STREAK 회 열림이면 재출발
            //   * 진행 내내 LCD 1줄 = Mission, 2줄 = 필터 ADC / 거리
            // ------------------------------------------------------------

            PSD_Prime(&psdFront);           // 필터 리셋 + 미리 채우기 (약 40ms)
            LCD_ShowMission(missionNumber); // 1번째 줄 다시 그림 (Clear 포함)

            uint8_t nearStreak = 0;
            uint8_t lcdTick    = 0;

            // --- 차단봉 앞까지 라인트레이싱으로 접근 ---
            while (nearStreak < BARRIER_NEAR_STREAK)
            {
                uint8_t detected = Sensor_ReadDigitalAll();
                LED_ShowSensors(detected);
                LineTracing(detected);

                PSD_Update(&psdFront);

                /* 정지 판정은 원시값으로 -> 이동평균 지연(약 36ms)을 없앤다.
                 * 연속 BARRIER_NEAR_STREAK 회 조건이 스파이크를 걸러 준다. */
                uint16_t raw = PSD_GetRawADC(&psdFront);

                if (raw >= BARRIER_ADC_NEAR) nearStreak++;
                else                         nearStreak = 0;

                if (++lcdTick >= PSD_LCD_PERIOD)
                {
                    lcdTick = 0;
                    LCD_ShowPSD(raw, PSD_GetDistance10(&psdFront));
                }
            }

            Motor_Stop();
            _delay_ms(100);

            // --- 차단봉이 올라갈 때까지 정지 대기 ---
            uint8_t clearStreak = 0;
            while (clearStreak < BARRIER_CLEAR_STREAK)
            {
                PSD_Update(&psdFront);
                uint16_t adc = PSD_GetADC(&psdFront);

                if (adc <= BARRIER_ADC_CLEAR) clearStreak++;
                else                          clearStreak = 0;

                if (++lcdTick >= PSD_LCD_PERIOD)
                {
                    lcdTick = 0;
                    LCD_ShowPSD(adc, PSD_GetDistance10(&psdFront));
                }

                _delay_ms(10);
            }

            // --- 차단봉 통과 ---
            Motor_SetBaseSpeed(BASE_SPEED_DEFAULT);   // <-- 추가
            Motor_PivotLeft();
            _delay_ms(150);
            Motor_Forward();
            _delay_ms(300);
            Sensor_ResetFilter();
            missionCount++;
            break;
        }

        case 4:
        {
            Motor_Forward();
            _delay_ms(500);
            Motor_Stop();
            _delay_ms(100);
            Until_Left(5);
            Motor_Stop();
            _delay_ms(100);
            Motor_PivotLeft();
            _delay_ms(100);
            Motor_Stop();
            _delay_ms(100);
            Sensor_ResetFilter();

            int count = 0;
            while (count == 0)
            {
                uint8_t detected = Sensor_ReadDigitalAll();
                LED_ShowSensors(detected);

                if ((detected & SENSOR_END_MASK) == SENSOR_END_MASK)
                {
                    Motor_Forward();
                    _delay_ms(100);
                    Motor_Stop();
                    _delay_ms(2000);
                    count++;
                    break;
                }
                LineTracing(detected);
            }

            Motor_PivotRight();
            _delay_ms(500);
            Motor_Stop();
            _delay_ms(100);
            Until_Right(3);
            Motor_Stop();
            Sensor_ResetFilter();

            while (count == 1)
            {
                uint8_t detected = Sensor_ReadDigitalAll();
                LED_ShowSensors(detected);
                LineTracing(detected);

                if ((detected & SENSOR_END_MASK) == SENSOR_END_MASK)
                {
                    Motor_Forward();
                    _delay_ms(200);
                    Motor_Stop();
                    _delay_ms(100);
                    Until_Left(5);
                    Motor_Stop();
                    _delay_ms(100);
                    count++;
                    break;
                }
            }
            break;
        }

        case 5:
        {
	        Sensor_SetInvertMode(1);
	        Motor_SetBaseSpeed(M5_SPEED);

	        Drive_Straight(M5_ENTRY_MS);   // 진입 마커를 확실히 벗어난다
	        Motor_Stop();
	        _delay_ms(80);
	        Sensor_ResetFilter();          // 진입 이동 중 쌓인 필터 이력 폐기

	        uint8_t  crossCount = 0;
	        uint8_t  crossArmed = 1;   // 1 = 다음 교차선을 셀 준비됨
	        uint8_t  clearRun   = 0;   // 양끝이 연속으로 풀린 횟수
	        uint8_t  lostCount  = 0;
	        uint8_t  lock       = 0;
	        uint8_t  lcdTick    = 0;
	        uint16_t guard      = 0;
	        uint16_t max0 = 0, max5 = 0;     // 구간 내 최댓값 (임계값 튜닝용)
	        uint8_t  winBuf[M5_WIN_LOOPS];   // 최근 N루프의 센서 패턴 링버퍼
	        uint8_t  winIdx = 0;
	        for (uint8_t i = 0; i < M5_WIN_LOOPS; i++) winBuf[i] = 0;

	        while (crossCount < M5_CROSS_LIMIT && ++guard < M5_GUARD_LOOPS)
	        {
		        uint8_t d = Sensor_ReadDigitalAll();
		        uint8_t n = Bits_Count(d);
		        winBuf[winIdx] = d;
		        winIdx = (uint8_t)((winIdx + 1) % M5_WIN_LOOPS);

		        uint8_t acc = 0;
		        for (uint8_t i = 0; i < M5_WIN_LOOPS; i++) acc |= winBuf[i];
		        uint8_t accBits = Bits_Count(acc);

		        uint8_t bothEnds = (accBits >= M5_CROSS_BITS) ? 1 : 0;

		        LED_ShowSensors(d);
		        if (sensorLast[0] > max0) max0 = sensorLast[0];
		        if (sensorLast[5] > max5) max5 = sensorLast[5];

		        if (lock) lock--;

		        /* --- 재무장 : 양끝이 확실히 풀려야 다음 교차선을 센다 --- */
		        if (bothEnds)
		        {
			        clearRun = 0;
		        }
		        else if (clearRun < M5_REARM_CLEAR)
		        {
			        if (++clearRun >= M5_REARM_CLEAR) crossArmed = 1;
		        }

		        if (++lcdTick >= 8)
		        {
			        lcdTick = 0;
			        LCD_ShowEnds(sensorLast[0], sensorLast[5]);  // 1줄: 0번/5번 실측값
			        LCD_ShowStep(crossCount, d);                 // 2줄: C:n [비트맵]
		        }

		        /* ---------- (A) 교차선 ---------- */
		        if (bothEnds && crossArmed && !lock)
		        {
			        crossCount++;
			        crossArmed = 0;
			        clearRun   = 0;
			        for (uint8_t i = 0; i < M5_WIN_LOOPS; i++) winBuf[i] = 0;

			        LCD_ShowStep(crossCount, d);

			        Drive_Straight(M5_CROSS_PASS_MS);
			        Motor_Stop();
			        _delay_ms(50);
			        Sensor_ResetFilter();

			        if (crossCount >= M5_CROSS_LIMIT) break;   // 목표 도달

			        uint8_t d2 = Sensor_ReadDigitalAll();
			        LED_ShowSensors(d2);

			        // 중앙을 잃고 한쪽에만 라인이 남았다 -> 그쪽으로 정렬
			        if (!Line_HasCenter(d2) && Bits_Count(d2) != 0)
			        {
				        Turn_UntilCenter(Line_OnLeft(d2), M5_TURN_TIMEOUT);
				        Sensor_ResetFilter();
			        }

			        lock = M5_LOCK_LOOPS;
			        continue;
		        }

		        /* ---------- (B) 라인 완전 실종 = 되꺾임 코너 ---------- */
		        if (n == 0)
		        {
			        if (++lostCount < M5_LOST_LIMIT)
			        {
				        // 짧은 끊김일 수 있으니 잠깐만 그대로 간다
				        Motor_Forward();
				        _delay_ms(M5_STEP_MS);
				        continue;
			        }

			        Motor_Stop();
			        _delay_ms(80);

			        if (!Scan_ForLine()) break;   // 어디에도 라인이 없다 -> 비상 종료

			        Sensor_ResetFilter();
			        lostCount = 0;
			        lock = M5_LOCK_LOOPS;
			        continue;
		        }
		        lostCount = 0;

		        /* ---------- (C) 한쪽만 넓게 = 코너 ---------- */
		        /* bothEnds일 때는 (A)의 영역이므로 여기서 제외한다 */
		        if (!lock && !bothEnds && n >= M5_WIDE_BITS)
		        {
			        uint8_t goLeft = Line_OnLeft(d);

			        Drive_Straight(M5_CORNER_PASS_MS);
			        Motor_Stop();
			        _delay_ms(50);
			        Sensor_ResetFilter();

			        uint8_t d2 = Sensor_ReadDigitalAll();
			        LED_ShowSensors(d2);

			        // 중앙이 살아 있으면 스쳐 지나가는 선이었다 -> 직진 유지
			        if (!Line_HasCenter(d2))
			        {
				        Turn_UntilCenter(goLeft, M5_TURN_TIMEOUT);
				        Sensor_ResetFilter();
			        }

			        lock = M5_LOCK_LOOPS;
			        continue;
		        }

		        /* ---------- (D) 평상시 : 비례 조향 ---------- */
		        Line_Steer(Line_Error(d));
		        _delay_ms(M5_STEP_MS);
	        }

	        /* --- 종료 처리 --- */
	        Motor_Stop();
	        _delay_ms(100);
	        Motor_Forward();
	        _delay_ms(100);
	        Motor_Stop();
	        _delay_ms(100);

	        Motor_SetBaseSpeed(BASE_SPEED_DEFAULT);
	        Sensor_ResetFilter();
	        // 다음 구간(벽 탐지)도 흑백 반전 영역이므로 invert는 켠 채로 둔다.
	        break;
        }

        case 6:
        {
            // 6번 미션 : 벽 탐지 -> 벽 앞까지 전진 후 좌회전, 라인 재획득
            Motor_SetBaseSpeed(50);
            Motor_Forward();
            _delay_ms(300);
            Motor_Stop();
            _delay_ms(500);
            
            // ------------------------------------------------------------
            // 3번 미션 : 차단봉
            //   1) 전방 PSD 필터를 채워서 평균값 안정화
            //   2) 라인트레이싱을 계속하면서 차단봉까지 접근
            //   3) 연속 BARRIER_NEAR_STREAK 회 근접 판정되면 정지
            //   4) 차단봉이 올라가서 연속 BARRIER_CLEAR_STREAK 회 열림이면 재출발
            //   * 진행 내내 LCD 1줄 = Mission, 2줄 = 필터 ADC / 거리
            // ------------------------------------------------------------

            PSD_Prime(&psdFront);           // 필터 리셋 + 미리 채우기 (약 40ms)
            LCD_ShowMission(missionNumber); // 1번째 줄 다시 그림 (Clear 포함)

            uint8_t nearStreak = 0;
            uint8_t lcdTick    = 0;

            // --- 차단봉 앞까지 라인트레이싱으로 접근 ---
            while (nearStreak < BARRIER_NEAR_STREAK)
            {
	            uint8_t detected = Sensor_ReadDigitalAll();
	            LED_ShowSensors(detected);
	            Motor_Forward();
				_delay_ms(15);          

	            PSD_Update(&psdFront);
	            uint16_t adc = PSD_GetADC(&psdFront);

	            if (adc >= BARRIER_ADC_NEAR) nearStreak++;
	            else                         nearStreak = 0;

	            if (++lcdTick >= PSD_LCD_PERIOD)
	            {
		            lcdTick = 0;
		            LCD_ShowPSD(adc, PSD_GetDistance10(&psdFront));
	            }
            }
			Motor_SetBaseSpeed(BASE_SPEED_DEFAULT);
            Motor_Forward();
            _delay_ms(450);
            Motor_Stop();
            _delay_ms(500);

            Motor_PivotLeft();
            _delay_ms(900);
            Motor_Stop();
            _delay_ms(100);
            Sensor_ResetFilter();

            int line = 0;
            while (line == 0)
            {
                uint8_t detected = Sensor_ReadDigitalAll();
                LED_ShowSensors(detected);

                if (detected & (1 << 2) && detected & (1 << 3))
                {
                    Motor_Forward();
                    _delay_ms(100);
                    Motor_Stop();
                    _delay_ms(1000);
                    line++;
                    break;
                }
                Motor_Forward();
				_delay_ms(10);
            }
            break;
        }
		
		case 7:
		{
				int escape = 0;
				while (escape == 0)
				{
					uint8_t detected = Sensor_ReadDigitalAll();
					LED_ShowSensors(detected);
					if (detected & (1 << 4) && detected & (1 << 1))
					{
						int escape2 = 0;
						while(escape2 == 0)
						{
							Motor_Forward();
							if (detected & (1 << 5) && detected & (1 << 0))
							{
								
							}
						}
						break;
					}
					LineTracing(detected);
				}
				break;
		}
        default:
            // 정의되지 않은 미션 번호 -> 아무 동작 안 함
            break;
    }
}


/* ========================================================================
 *  메인
 * ======================================================================== */

int main(void)
{
    Motor_Init();
    Sensor_Init();
    LED_Init();
    Button_Init();
    MissionButtons_Init();
    PSD_Init();
    LCD_Init();

    Motor_Stop();

    // PD2를 누른 채로 리셋하면 센서 ADC 모니터로 진입
    _delay_ms(50);
    if (!(PIND & (1 << PD2)))
    {
        Sensor_RawMonitor();
    }

    sei();

    // 흑/백이 반전된 맵으로 시작할 경우 아래 줄의 주석을 해제
    // Sensor_SetInvertMode(1);

    // 주행 속도를 초기값과 다르게 쓰고 싶으면 아래처럼 변경
    // Motor_SetBaseSpeed(70);

    LCD_Clear();
    LCD_StringXY(0, 0, "Press Btn0");
    LCD_StringXY(1, 0, "to Start");

    // 버튼0이 눌릴 때까지 정지 상태로 대기
    Button_WaitForStart();

    LCD_Clear();
    LCD_StringXY(0, 0, "Start!");

    // 출발: 0.5초 직진 후 라인트레이싱 시작
    Motor_Forward();
    _delay_ms(500);
    Sensor_ResetFilter();

    missionCount = 0;
    LCD_ShowMission(missionCount);
	int count = 0;
    while (1)
    {
        // PD2/PD3 인터럽트로 missionCount가 바뀌었으면 LCD 갱신
        if (missionDisplayDirty)
        {
            cli();
            missionDisplayDirty = 0;
            uint8_t currentMission = missionCount;
            sei();

            LCD_ShowMission(currentMission);
        }

        uint8_t detected = Sensor_ReadDigitalAll(); // invert 모드 자동 반영
        LED_ShowSensors(detected);

        if ((detected & SENSOR_END_MASK) == SENSOR_END_MASK)
        {
            // 공통 중복 인식 방지: 미션 지점에서 최소한 이동시켜 놓는다.
            Motor_Forward();
            _delay_ms(50);
            Motor_Stop();

            // 미션 번호를 먼저 올린 뒤에 표시/실행해야
            // 첫 번째 지점에서 case 1이 정상적으로 실행된다.
            // (PD2/PD3 인터럽트와 동시에 missionCount를 건드릴 수 있으므로
            //  증가시키는 동안만 인터럽트를 잠깐 막아 값이 꼬이지 않게 한다)
            cli();
            missionCount++;
            missionDisplayDirty = 0;
            sei();

            LCD_ShowMission(missionCount);
            Mission_Execute(missionCount);

            continue; // 미션 처리 후 즉시 다음 루프에서 라인 재탐색
        }

        
        else if (missionCount == 4 && detected & (1 << 0) && detected & (1 << 1) && count == 0)
        {
            LCD_ShowMission(missionCount);
            Mission_Execute(missionCount);
            count++;
            continue;
        }else if (missionCount == 6 && detected & (1 << 4) && detected & (1 << 5))
        {
	        Motor_Forward();
			_delay_ms(300);
	        continue;
        }

        LineTracing(detected);
    }

    return 0;
}