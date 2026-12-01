/*
 * messung.c  -  Messmodul zur Parameteridentifikation des Furuta-Pendels
 *
 * Befehle ueber USART1 (PA9 TX / PA10 RX, 115200 8N1), mit Enter abschliessen:
 *   c                     Live-Ausgabe (10 Hz) von Encoder und ADC, Ende mit x
 *   x                     Abbruch / Live-Ausgabe beenden, Motor bremsen
 *   z                     Encoderposition auf 0 setzen
 *   f                     Motor Freilauf (Arm von Hand drehbar)
 *   b                     Motor Kurzschlussbremse
 *   p [fs] [n]            Pendel-Ausschwingversuch, Motor gebremst
 *                         Standard: fs = 100 Hz, n = 2000 (20 s), fs >= 16 Hz
 *   t                     Selbsttest der CubeMX-Konfiguration (Takte, Timer,
 *                         ADC, GPIO) mit OK/FEHLER-Meldungen
 *   s <duty%> [ms] [fs]   Sprungantwort des Arms: nach 0,1 s Spannungssprung
 *                         mit duty% (negativ = andere Richtung), nach [ms]
 *                         Millisekunden bremsen. Standard: 400 ms, fs = 1000 Hz
 *
 * Ausgabe nach jeder Messung:
 *   # START typ=... fs=... n=... duty=... step=... stepend=...
 *   i,enc,adc
 *   0,123,2047
 *   ...
 *   # END
 */
#include "messung.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#if MESS_USB_CDC
#include "usbd_cdc_if.h"
extern USBD_HandleTypeDef hUsbDeviceFS;
#endif

typedef enum { ST_IDLE, ST_LIVE, ST_RECORD, ST_DONE } MessState;

static volatile MessState state = ST_IDLE;

/* Messpuffer (getrennte Arrays -> kein Padding) */
static int32_t  buf_enc[MESS_N];
static uint16_t buf_adc[MESS_N];

static volatile uint32_t idx, n_target, step_idx, stepend_idx;
static volatile int16_t  step_duty;          /* Promille                 */
static uint32_t fs_akt = 1000;
static char     typ_akt[8] = "";

/* Encoder: 16-Bit-Zaehler auf 32 Bit erweitern */
static volatile int32_t enc_pos  = 0;
static volatile int16_t enc_last = 0;
static volatile uint16_t adc_last = 0;
static volatile uint32_t tick_cnt = 0;       /* Zaehler fuer Selbsttest  */

/* UART-Empfang */
#if !MESS_USB_CDC
static uint8_t  rx_byte;
#endif
static char     rx_line[32];
static volatile uint8_t rx_len = 0;
static volatile uint8_t cmd_ready = 0;
static char     cmd[32];

/* ------------------------------------------------------------------------ */
__attribute__((weak)) void Messung_Anzeige(const char *z1, const char *z2)
{
    (void)z1; (void)z2;   /* hier z. B. SSD1306_WriteString(...) einbauen */
}

#if MESS_USB_CDC
/* USB CDC: CDC_Transmit_FS kopiert die Daten NICHT. Deshalb hier warten, bis
 * die Uebertragung fertig ist, bevor der Puffer wiederverwendet wird.
 * Ist kein Terminal geoeffnet, wird nach Timeout verworfen.                */
static void Senden(const char *s)
{
    uint16_t len = (uint16_t)strlen(s);
    uint32_t t0 = HAL_GetTick();
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) return;
    while (CDC_Transmit_FS((uint8_t *)s, len) == USBD_BUSY) {
        if (HAL_GetTick() - t0 > 50U) return;
    }
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    while (hcdc != NULL && hcdc->TxState != 0U) {
        if (HAL_GetTick() - t0 > 50U) return;
    }
}
#else
static void Senden(const char *s)
{
    HAL_UART_Transmit(MESS_UART, (uint8_t *)s, (uint16_t)strlen(s), 100);
}
#endif

/* ---------------------------- Motor ------------------------------------ */
void Motor_Set(int16_t promille)
{
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(PWM_TIM) + 1U;
    if (promille >= 0) {
        HAL_GPIO_WritePin(DIR1_PORT, DIR1_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(DIR2_PORT, DIR2_PIN, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(DIR1_PORT, DIR1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(DIR2_PORT, DIR2_PIN, GPIO_PIN_SET);
        promille = (int16_t)-promille;
    }
    if (promille > 1000) promille = 1000;
    __HAL_TIM_SET_COMPARE(PWM_TIM, PWM_CH, (uint32_t)promille * arr / 1000U);
}

void Motor_Brake(void)
{
    HAL_GPIO_WritePin(DIR1_PORT, DIR1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DIR2_PORT, DIR2_PIN, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(PWM_TIM, PWM_CH, __HAL_TIM_GET_AUTORELOAD(PWM_TIM) + 1U);
}

void Motor_Coast(void)
{
    HAL_GPIO_WritePin(DIR1_PORT, DIR1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DIR2_PORT, DIR2_PIN, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(PWM_TIM, PWM_CH, 0);
}

/* --------------------------- Abtastung --------------------------------- */
static void SetFs(uint32_t fs)
{
    if (fs < 16U)   fs = 16U;            /* 16-Bit-ARR: 1 MHz/16 = 62500   */
    if (fs > 2000U) fs = 2000U;          /* UART/ISR-Reserve                */
    fs_akt = fs;
    __HAL_TIM_DISABLE(SAMPLE_TIM);
    __HAL_TIM_SET_AUTORELOAD(SAMPLE_TIM, SAMPLE_TIM_CLK / fs - 1U);
    __HAL_TIM_SET_COUNTER(SAMPLE_TIM, 0);
    __HAL_TIM_ENABLE(SAMPLE_TIM);
}

void Messung_TimerTick(void)
{
    int16_t cnt = (int16_t)__HAL_TIM_GET_COUNTER(ENC_TIM);
    enc_pos += (int16_t)(cnt - enc_last);      /* Ueberlauf-sicher         */
    enc_last = cnt;
    adc_last = (uint16_t)HAL_ADC_GetValue(POT_ADC);  /* Continuous Mode     */
    tick_cnt++;

    if (state == ST_RECORD) {
        if (idx == step_idx && step_duty != 0) Motor_Set(step_duty);
        if (idx == stepend_idx && step_duty != 0) Motor_Brake();
        buf_enc[idx] = enc_pos;
        buf_adc[idx] = adc_last;
        idx++;
        if (idx >= n_target) {
            Motor_Brake();
            state = ST_DONE;
        }
    }
}

static void StartRecord(const char *typ, uint32_t fs, uint32_t n,
                        int16_t duty_pm, uint32_t step, uint32_t stepend)
{
    if (n > MESS_N) n = MESS_N;
    strncpy(typ_akt, typ, sizeof(typ_akt) - 1);
    SetFs(fs);
    __disable_irq();
    idx = 0; n_target = n;
    step_duty = duty_pm; step_idx = step; stepend_idx = stepend;
    state = ST_RECORD;
    __enable_irq();
    Messung_Anzeige("Messung laeuft", typ);
}

static void Dump(void)
{
    char z[96];
    snprintf(z, sizeof(z),
             "# START typ=%s fs=%lu n=%lu duty=%d step=%lu stepend=%lu\r\n",
             typ_akt, (unsigned long)fs_akt, (unsigned long)n_target,
             (int)step_duty, (unsigned long)step_idx, (unsigned long)stepend_idx);
    Senden(z);
    Senden("i,enc,adc\r\n");
    for (uint32_t i = 0; i < n_target; i++) {
        snprintf(z, sizeof(z), "%lu,%ld,%u\r\n",
                 (unsigned long)i, (long)buf_enc[i], (unsigned)buf_adc[i]);
        Senden(z);
    }
    Senden("# END\r\n");
    Messung_Anzeige("Fertig", typ_akt);
}

/* ---------------------------- Selbsttest -------------------------------- */
static void Pruefzeile(const char *name, uint32_t ist, const char *einheit,
                       int ok, const char *hinweis)
{
    char z[128];
    snprintf(z, sizeof(z), "%-22s %10lu %-6s %s%s\r\n", name, (unsigned long)ist,
             einheit, ok ? "OK" : "FEHLER: ", ok ? "" : hinweis);
    Senden(z);
}

static void Selbsttest(void)
{
    uint32_t f, n;
    Senden("# SELBSTTEST ------------------------------------------\r\n");

    /* Takte */
    f = HAL_RCC_GetSysClockFreq();
    Pruefzeile("SYSCLK", f, "Hz", f == 72000000UL, "HSE/PLL x9 pruefen");
    f = HAL_RCC_GetPCLK1Freq();
    Pruefzeile("PCLK1 (APB1)", f, "Hz", f == 36000000UL, "APB1 Prescaler /2");
    f = HAL_RCC_GetPCLK2Freq();
    Pruefzeile("PCLK2 (APB2)", f, "Hz", f == 72000000UL, "APB2 Prescaler /1");
    Pruefzeile("HSE aktiv", (RCC->CR & RCC_CR_HSERDY) ? 1U : 0U, "",
               (RCC->CR & RCC_CR_HSERDY) != 0U, "RCC: HSE = Crystal");

    /* Abtasttakt (TIM2): Interrupts in 1 s zaehlen */
    SetFs(1000);
    n = tick_cnt;
    uint32_t t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < 1000U) { }
    n = tick_cnt - n;
    Pruefzeile(SAMPLE_TIM_NAME " Interrupts/s", n, "1/s", n >= 995U && n <= 1005U,
               "Prescaler 71, NVIC " SAMPLE_TIM_NAME " an, Callback in main.c");
    Pruefzeile(SAMPLE_TIM_NAME " ARR-Preload aus", (SAMPLE_TIM->Instance->CR1 & TIM_CR1_ARPE) ? 0U : 1U, "",
               (SAMPLE_TIM->Instance->CR1 & TIM_CR1_ARPE) == 0U, "auto-reload preload Disable");

    /* PWM (TIM3 CH3) */
    f = 2U * HAL_RCC_GetPCLK1Freq() /
        ((PWM_TIM->Instance->PSC + 1U) * (PWM_TIM->Instance->ARR + 1U));
    Pruefzeile("PWM-Frequenz " PWM_TIM_NAME, f, "Hz", f >= 9900U && f <= 10100U,
               "Prescaler 0, Period 7199 (10 kHz)");

    /* Encoder (TIM4) */
    Pruefzeile(ENC_TIM_NAME " Period", ENC_TIM->Instance->ARR, "", ENC_TIM->Instance->ARR == 65535U,
               "Counter Period 65535");
    f = ENC_TIM->Instance->SMCR & TIM_SMCR_SMS;
    Pruefzeile(ENC_TIM_NAME " Encoder TI1+TI2", f, "", f == (TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1),
               "Encoder Mode TI1 and TI2");

    /* ADC */
    Pruefzeile("ADC Continuous", (POT_ADC->Instance->CR2 & ADC_CR2_CONT) ? 1U : 0U, "",
               (POT_ADC->Instance->CR2 & ADC_CR2_CONT) != 0U, "Continuous Conversion Enabled");
    uint16_t mn = 4095, mx = 0;
    for (int i = 0; i < 50; i++) {              /* 50 Werte ueber 50 ms   */
        uint16_t a = adc_last;
        if (a < mn) mn = a;
        if (a > mx) mx = a;
        HAL_Delay(1);
    }
    Pruefzeile("ADC Wert (Poti)", (uint32_t)(mn + mx) / 2U, "", mn > 20U && mx < 4075U,
               "Poti-Anschluss/" POT_PIN_NAME " pruefen (Wert am Anschlag)");
    Pruefzeile("ADC Rauschen (max-min)", (uint32_t)(mx - mn), "LSB", (uint32_t)(mx - mn) <= 12U,
               "Pendel ruhig? 100 nF an " POT_PIN_NAME ", Sampling Time erhoehen");

    /* PWM-Ausgang */
    Pruefzeile("PWMB (TIM3 CH4) aktiv", (PWM_TIM->Instance->CCER & TIM_CCER_CC4E) ? 1U : 0U, "",
               (PWM_TIM->Instance->CCER & TIM_CCER_CC4E) != 0U, "PB1 als TIM3_CH4, PWM gestartet?");

    /* Encoder-Stand */
    {
        char z[64];
        snprintf(z, sizeof(z), "%-22s %10ld Cnt    (Info)\r\n", "Encoder-Position", (long)enc_pos);
        Senden(z);
    }
    Senden("# Encoder/Motor: Arm von Hand drehen (Befehl f, dann c) und 's 25 200' testen\r\n");
    Senden("# Positiver Duty muss enc erhoehen (sonst Vorzeichen im Modell drehen)\r\n");
    Senden("# ENDE SELBSTTEST -------------------------------------\r\n");
}

/* ---------------------------- Befehle ---------------------------------- */
static void Befehl(char *c)
{
    char *tok = strtok(c, " ");
    if (!tok) return;
    char b = tok[0];
    long a1 = 0, a2 = 0, a3 = 0;
    char *t;
    if ((t = strtok(NULL, " "))) a1 = strtol(t, NULL, 10);
    if ((t = strtok(NULL, " "))) a2 = strtol(t, NULL, 10);
    if ((t = strtok(NULL, " "))) a3 = strtol(t, NULL, 10);

    switch (b) {
    case 'c': SetFs(1000); state = ST_LIVE; break;
    case 'x': state = ST_IDLE; Motor_Brake(); Senden("# OK abbruch\r\n"); break;
    case 'z': __disable_irq(); enc_pos = 0; __enable_irq(); Senden("# OK enc=0\r\n"); break;
    case 'f': Motor_Coast(); Senden("# OK freilauf\r\n"); break;
    case 'b': Motor_Brake(); Senden("# OK bremse\r\n"); break;
    case 't': state = ST_IDLE; Selbsttest(); break;

    case 'p': {                                     /* Pendel ausschwingen */
        uint32_t fs = a1 > 0 ? (uint32_t)a1 : 100U;
        uint32_t n  = a2 > 0 ? (uint32_t)a2 : MESS_N;
        Motor_Brake();
        StartRecord("pendel", fs, n, 0, 0, 0);
        break;
    }
    case 's': {                                     /* Sprungantwort Arm   */
        if (a1 == 0 || a1 > 100 || a1 < -100) {
            Senden("# FEHLER: s <duty% -100..100> [ms] [fs]\r\n");
            break;
        }
        uint32_t ms = a2 > 0 ? (uint32_t)a2 : 400U;
        uint32_t fs = a3 > 0 ? (uint32_t)a3 : 1000U;
        uint32_t step = fs / 10U;                   /* 0,1 s Vorlauf       */
        uint32_t stepend = step + ms * fs / 1000U;
        StartRecord("sprung", fs, MESS_N, (int16_t)(a1 * 10), step, stepend);
        break;
    }
    default:
        Senden("# FEHLER: unbekannter Befehl\r\n");
    }
}

/* -------------------------- Schnittstelle ------------------------------- */
void Messung_Init(void)
{
    Motor_Brake();
    HAL_ADCEx_Calibration_Start(POT_ADC);           /* nur STM32F1          */
    HAL_ADC_Start(POT_ADC);                         /* Continuous Mode!     */
    HAL_TIM_Encoder_Start(ENC_TIM, TIM_CHANNEL_ALL);
    enc_last = (int16_t)__HAL_TIM_GET_COUNTER(ENC_TIM);
    HAL_TIM_PWM_Start(PWM_TIM, PWM_CH);
    Motor_Brake();
    HAL_TIM_Base_Start_IT(SAMPLE_TIM);
    SetFs(1000);
#if !MESS_USB_CDC
    HAL_UART_Receive_IT(MESS_UART, &rx_byte, 1);
#endif
    Senden("# Furuta-Messmodul bereit. Befehle: c x z f b p s t\r\n");
    Messung_Anzeige("Messmodul", "bereit");
}

/* Wird pro empfangenem Zeichen aufgerufen (aus CDC_Receive_FS bzw. UART-ISR) */
void Messung_RxByte(uint8_t b)
{
    if (b == '\r' || b == '\n') {
        if (rx_len > 0 && !cmd_ready) {
            rx_line[rx_len] = 0;
            memcpy(cmd, rx_line, rx_len + 1U);
            cmd_ready = 1;
        }
        rx_len = 0;
    } else if (rx_len < sizeof(rx_line) - 1U) {
        rx_line[rx_len++] = (char)b;
    }
}

#if !MESS_USB_CDC
void Messung_UartRx(void)
{
    Messung_RxByte(rx_byte);
    HAL_UART_Receive_IT(MESS_UART, &rx_byte, 1);
}
#endif

void Messung_Loop(void)
{
    static uint32_t t_live = 0, t_led = 0;

    /* LED PA4: blinkt langsam = bereit, schnell = Messung laeuft */
    if (HAL_GetTick() - t_led >= (state == ST_RECORD ? 100U : 500U)) {
        t_led = HAL_GetTick();
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN_);
    }

    if (cmd_ready) {
        /* waehrend einer Messung nur Abbruch zulassen */
        if (state != ST_RECORD || cmd[0] == 'x') Befehl(cmd);
        cmd_ready = 0;
    }

    if (state == ST_DONE) {
        Dump();
        state = ST_IDLE;
    }

    if (state == ST_LIVE && HAL_GetTick() - t_live >= 100U) {
        char z[48], z2[24];
        t_live = HAL_GetTick();
        snprintf(z, sizeof(z), "enc=%ld adc=%u\r\n", (long)enc_pos, (unsigned)adc_last);
        Senden(z);
        snprintf(z2, sizeof(z2), "adc=%u", (unsigned)adc_last);
        Messung_Anzeige("Live", z2);
    }
}
