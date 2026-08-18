/*
 * psd.h
 *
 * PSD(적외선 거리센서) 공용 모듈 - ATmega128
 *
 *  - 센서 1개당 PSD_t 구조체 1개를 만들어서 사용한다.
 *    (현재는 전방 psdFront / 우측 psdRight 2개를 기본 제공)
 *  - 각 센서마다 독립적인 이동평균(moving average) 링버퍼를 가진다.
 *  - 함수는 전부 PSD_t* 를 받으므로, 센서를 몇 개로 늘려도 그대로 재사용 가능.
 *
 *  [사용 순서]
 *      PSD_Init();                       // 최초 1회 (ADC + 핀 설정)
 *      PSD_Prime(&psdFront);             // 필터 버퍼를 미리 채워 안정화
 *      ...
 *      PSD_Update(&psdFront);            // 루프 안에서 주기적으로 호출
 *      uint16_t adc = PSD_GetADC(&psdFront);
 *      int16_t  d10 = PSD_GetDistance10(&psdFront);   // 25.3cm -> 253
 */

#ifndef PSD_H_
#define PSD_H_

#include <avr/io.h>
#include <stdint.h>

/* ---------------- 채널 매핑 ---------------- */
#define PSD_FRONT_CHANNEL   1   /* 전방 PSD : PF1 / ADC1 */
#define PSD_RIGHT_CHANNEL   0   /* 우측 PSD : PF0 / ADC0 */

/* ---------------- 필터 설정 ----------------
 * 클수록 값이 부드러워지지만 반응이 느려진다.
 * 라인트레이싱 루프(약 15~20ms 주기)에서는 8 정도가 무난.
 */
#define PSD_FILTER_SIZE     4

/* 이상치(스파이크) 제거용 유효 ADC 범위.
 * 이 범위를 벗어난 샘플은 필터에 넣지 않고 버린다. */
#define PSD_ADC_MIN_VALID   30
#define PSD_ADC_MAX_VALID   1010

/* ---------------- 거리 변환식 ----------------
 * 거리(cm) = A / (ADC + B) - C
 * 실측값에 맞춰 조정해서 쓴다. (기존 UART 예제와 동일한 계수)
 */
#define PSD_DIST_COEFF_A    27222.0f
#define PSD_DIST_COEFF_B    0.0f
#define PSD_DIST_OFFSET_C   27.1f

/* ADC 변환이 안 끝날 때 빠져나오기 위한 타임아웃 */
#define PSD_ADC_TIMEOUT     10000


/* PSD 센서 1개의 상태 (이동평균 링버퍼 포함) */
typedef struct
{
    uint8_t  channel;                    /* ADC 채널 번호 */
    uint16_t buffer[PSD_FILTER_SIZE];    /* 링버퍼 */
    uint8_t  index;                      /* 다음에 덮어쓸 위치 */
    uint8_t  filled;                     /* 실제 채워진 샘플 수 (0~PSD_FILTER_SIZE) */
    uint32_t sum;                        /* 버퍼 합계 (평균 계산용) */
    uint16_t lastRaw;                    /* 마지막 원시 ADC 값 (디버깅용) */
} PSD_t;


/* 기본 제공 인스턴스 */
extern PSD_t psdFront;   /* 전방 */
extern PSD_t psdRight;   /* 우측 */


/* ---------------- API ---------------- */

/* ADC 및 PF0/PF1 핀 초기화 + 두 인스턴스 필터 리셋.
 * (main.c의 Sensor_Init()이 이미 ADC를 켰더라도 중복 호출해도 무방하다) */
void PSD_Init(void);

/* 필터 버퍼를 비운다. 미션 시작 직전에 호출해서 이전 값의 영향을 없앤다. */
void PSD_FilterReset(PSD_t *psd);

/* 한 번 읽어서 필터에 반영. 루프 안에서 주기적으로 호출. */
void PSD_Update(PSD_t *psd);

/* 전방/우측 두 센서를 한 번에 갱신 (둘 다 쓰는 미션용) */
void PSD_UpdateAll(void);

/* 필터 버퍼를 가득 채워서 평균값을 바로 쓸 수 있게 만든다 (약 PSD_FILTER_SIZE * 5ms 소요) */
void PSD_Prime(PSD_t *psd);
void PSD_PrimeAll(void);

/* 필터링(평균)된 ADC 값. 아직 샘플이 없으면 0 */
uint16_t PSD_GetADC(const PSD_t *psd);

/* 마지막으로 읽은 필터 안 거친 원시 ADC 값 */
uint16_t PSD_GetRawADC(const PSD_t *psd);

/* 필터 없이 즉석에서 1회 읽기 (단발성 확인용) */
uint16_t PSD_ReadRawOnce(uint8_t channel);

/* 필터링된 값을 거리로 변환. 반환값 = 실제 cm * 10 (예: 25.3cm -> 253) */
int16_t PSD_GetDistance10(const PSD_t *psd);

/* 물체가 가까이 있는지 판단 (ADC 기준) : 필터 ADC >= adcThreshold 이면 1
 * PSD는 가까울수록 ADC가 커지므로, 실제 튜닝은 ADC 기준이 가장 직관적이다. */
uint8_t PSD_IsNearADC(const PSD_t *psd, uint16_t adcThreshold);

/* 물체가 가까이 있는지 판단 (거리 기준) : 거리 < dist10Threshold 이면 1
 * dist10Threshold 도 cm*10 단위 (예: 20cm -> 200) */
uint8_t PSD_IsNearDistance10(const PSD_t *psd, int16_t dist10Threshold);

#endif /* PSD_H_ */
