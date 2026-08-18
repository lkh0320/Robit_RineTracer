/*
 * psd.c
 *
 * PSD 공용 모듈 구현
 */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <util/delay.h>
#include "psd.h"


/* 기본 제공 인스턴스 (채널만 지정, 나머지는 PSD_Init에서 0으로 리셋) */
PSD_t psdFront = { .channel = PSD_FRONT_CHANNEL };
PSD_t psdRight = { .channel = PSD_RIGHT_CHANNEL };


/* ------------------------------------------------------------------
 *  내부 : ADC 1회 읽기
 *
 *  라인센서와 PSD가 ADC를 번갈아 쓰기 때문에 채널을 바꾼 직후의
 *  첫 변환은 이전 채널 전하가 남아 값이 튈 수 있다.
 *  그래서 더미 변환 1회를 버리고 두 번째 값을 사용한다.
 * ------------------------------------------------------------------ */
static uint16_t PSD_AdcConvert(void)
{
    uint16_t timeout = 0;

    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC))
    {
        if (++timeout >= PSD_ADC_TIMEOUT)
        {
            ADCSRA &= ~(1 << ADSC);
            ADCSRA |=  (1 << ADEN);
            return 0xFFFF;          /* 실패 표시 */
        }
    }
    return ADC;
}

static uint16_t PSD_AdcRead(uint8_t channel)
{
    ADMUX = (ADMUX & 0xE0) | (channel & 0x1F);   /* REFS 비트는 유지 */
	_delay_us(20);
    (void)PSD_AdcConvert();   /* 더미 변환 (채널 전환 안정화) */
    return PSD_AdcConvert();
}


/* ------------------------------------------------------------------
 *  초기화
 * ------------------------------------------------------------------ */
void PSD_Init(void)
{
    /* PF0, PF1 을 입력 + 풀업 해제 (아날로그 입력) */
    DDRF  &= ~((1 << PF0) | (1 << PF1));
    PORTF &= ~((1 << PF0) | (1 << PF1));

    /* ADC 활성화 (AVCC 기준, 오른쪽 정렬, 분주비 128 -> 125kHz)
     * main.c의 Sensor_Init()과 동일 설정이라 중복 호출해도 문제없다. */
    ADMUX  = (1 << REFS0);
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);

    psdFront.channel = PSD_FRONT_CHANNEL;
    psdRight.channel = PSD_RIGHT_CHANNEL;

    PSD_FilterReset(&psdFront);
    PSD_FilterReset(&psdRight);
}


/* ------------------------------------------------------------------
 *  이동평균 필터
 * ------------------------------------------------------------------ */
void PSD_FilterReset(PSD_t *psd)
{
    for (uint8_t i = 0; i < PSD_FILTER_SIZE; i++)
    {
        psd->buffer[i] = 0;
    }
    psd->index   = 0;
    psd->filled  = 0;
    psd->sum     = 0;
    psd->lastRaw = 0;
}

void PSD_Update(PSD_t *psd)
{
    uint16_t sample = PSD_AdcRead(psd->channel);

    /* 타임아웃/이상치는 버린다 -> 이전 평균값이 그대로 유지됨 */
    if (sample == 0xFFFF)                    return;
    if (sample < PSD_ADC_MIN_VALID)          return;
    if (sample > PSD_ADC_MAX_VALID)          return;

    psd->lastRaw = sample;

    /* 링버퍼: 가장 오래된 값을 합계에서 빼고 새 값을 더한다 */
    psd->sum -= psd->buffer[psd->index];
    psd->sum += sample;
    psd->buffer[psd->index] = sample;

    psd->index = (uint8_t)((psd->index + 1) % PSD_FILTER_SIZE);

    if (psd->filled < PSD_FILTER_SIZE)
    {
        psd->filled++;
    }
}

void PSD_UpdateAll(void)
{
    PSD_Update(&psdFront);
    PSD_Update(&psdRight);
}

void PSD_Prime(PSD_t *psd)
{
    PSD_FilterReset(psd);

    for (uint8_t i = 0; i < PSD_FILTER_SIZE; i++)
    {
        PSD_Update(psd);
        _delay_ms(5);
    }
}

void PSD_PrimeAll(void)
{
    PSD_FilterReset(&psdFront);
    PSD_FilterReset(&psdRight);

    for (uint8_t i = 0; i < PSD_FILTER_SIZE; i++)
    {
        PSD_UpdateAll();
        _delay_ms(5);
    }
}


/* ------------------------------------------------------------------
 *  값 읽기
 * ------------------------------------------------------------------ */
uint16_t PSD_GetADC(const PSD_t *psd)
{
    if (psd->filled == 0)
    {
        return 0;
    }
    return (uint16_t)(psd->sum / psd->filled);
}

uint16_t PSD_GetRawADC(const PSD_t *psd)
{
    return psd->lastRaw;
}

uint16_t PSD_ReadRawOnce(uint8_t channel)
{
    uint16_t v = PSD_AdcRead(channel);
    return (v == 0xFFFF) ? 0 : v;
}

int16_t PSD_GetDistance10(const PSD_t *psd)
{
    uint16_t adc = PSD_GetADC(psd);
    float    distance_cm;

    if (adc == 0)
    {
        return 0;   /* 아직 샘플 없음 */
    }

    distance_cm = (PSD_DIST_COEFF_A / ((float)adc + PSD_DIST_COEFF_B))
                  - PSD_DIST_OFFSET_C;

    if (distance_cm < 0.0f)
    {
        distance_cm = 0.0f;
    }

    return (int16_t)(distance_cm * 10.0f + 0.5f);
}


/* ------------------------------------------------------------------
 *  근접 판정
 * ------------------------------------------------------------------ */
uint8_t PSD_IsNearADC(const PSD_t *psd, uint16_t adcThreshold)
{
    uint16_t adc = PSD_GetADC(psd);

    if (adc == 0)
    {
        return 0;   /* 필터 미완성 -> 감지 안 됨으로 처리 */
    }
    return (adc >= adcThreshold) ? 1 : 0;
}

uint8_t PSD_IsNearDistance10(const PSD_t *psd, int16_t dist10Threshold)
{
    int16_t d10 = PSD_GetDistance10(psd);

    if (d10 <= 0)
    {
        return 0;
    }
    return (d10 < dist10Threshold) ? 1 : 0;
}
