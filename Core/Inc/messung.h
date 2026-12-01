/*
 * messung.h  -  Messmodul zur Parameteridentifikation des Furuta-Pendels
 * Ziel: STM32F103C8T6, HAL (STM32CubeIDE)
 *
 * Die Handles und Pins unten an die eigene CubeMX-Konfiguration anpassen.
 */
#ifndef MESSUNG_H
#define MESSUNG_H

#include "main.h"
#include <stdint.h>

/* ---------- PC-Verbindung ------------------------------------------------
 * 1 = USB Virtual COM Port (USB-C-Kabel am Board, PA11/PA12, USB_DEVICE CDC)
 * 0 = USART1 (USB-UART-Adapter oder Virtual COM des ST-Link V3)            */
#define MESS_USB_CDC   0          /* Konfiguration: kein USB, nur USART1 */

/* ---------- Zuordnung der Peripherie (anpassen!) ------------------------ */
extern TIM_HandleTypeDef  htim2;   /* Abtasttakt, Update-Interrupt      */
extern TIM_HandleTypeDef  htim3;   /* PWM 10 kHz fuer TB6612 PWMB (CH4 = PB1) */
extern TIM_HandleTypeDef  htim4;   /* Encoder-Modus, PB6/PB7            */
extern ADC_HandleTypeDef  hadc1;   /* Potentiometer PA3 (IN3), Continuous */

#define ENC_TIM        (&htim4)
#define PWM_TIM        (&htim3)
#define PWM_CH         TIM_CHANNEL_4   /* PWMB = PB1 (wie altes Programm) */
#define SAMPLE_TIM     (&htim2)
#define POT_ADC        (&hadc1)

/* Namen fuer den Selbsttest */
#define ENC_TIM_NAME    "TIM4"
#define PWM_TIM_NAME    "TIM3"
#define SAMPLE_TIM_NAME "TIM2"
#define POT_PIN_NAME    "PA3"

#if !MESS_USB_CDC
extern UART_HandleTypeDef huart1;  /* Datenausgabe zum PC               */
#define MESS_UART      (&huart1)
#endif

/* TB6612FNG: der Motor haengt an Kanal B (wie im funktionierenden
 * Programm Inverses_pendel_oldBA). STBY ist fest verdrahtet, kein Pin.
 * Vorwaerts (positiver Duty) = BIN1 High, BIN2 Low.                    */
#define DIR1_PORT      BIN1_GPIO_Port   /* PB13 */
#define DIR1_PIN       BIN1_Pin
#define DIR2_PORT      BIN2_GPIO_Port   /* PB12 */
#define DIR2_PIN       BIN2_Pin

/* Status-LED PA4 (Low = an) */
#define LED_PORT       LED_GPIO_Port
#define LED_PIN_       LED_Pin

/* Umrechnung (aus dem alten Programm, control.c):
 *   Armwinkel    [deg] = enc * 360 / 1079.65
 *   Pendelwinkel [deg] = adc / 4095 * 352.5  (roh; Verschiebung um
 *                        -90 deg ergibt unten = 180 deg, siehe control.c) */

/* Takt des Abtast-Timers TIM2 nach Prescaler (72 MHz / (71+1) = 1 MHz).
 * TIM2 ist beim F103 16 Bit -> ARR max. 65535 -> fs min. 16 Hz          */
#define SAMPLE_TIM_CLK 1000000UL

/* Puffergroesse: 6 Byte pro Abtastwert -> 2000 Werte = 12 kB RAM
 * (der C8T6 hat 20 kB; mit OLED-Puffer nicht weiter erhoehen)          */
#define MESS_N         2000U

/* ---------- API ---------------------------------------------------------- */
void Messung_Init(void);            /* nach allen MX_..._Init() aufrufen   */
void Messung_Loop(void);            /* in while(1) aufrufen                */
void Messung_TimerTick(void);       /* aus HAL_TIM_PeriodElapsedCallback   */
void Messung_RxByte(uint8_t b);     /* je empfangenem Byte (USB oder UART) */
#if !MESS_USB_CDC
void Messung_UartRx(void);          /* aus HAL_UART_RxCpltCallback         */
#endif

void Motor_Set(int16_t promille);   /* -1000 ... +1000                     */
void Motor_Brake(void);             /* Kurzschlussbremse (IN1=IN2=H)       */
void Motor_Coast(void);             /* Freilauf (IN1=IN2=L)                */

/* Optional: eigene OLED-Ausgabe. Schwache Default-Implementierung ist leer;
 * einfach in main.c oder oled.c mit gleicher Signatur neu definieren.     */
void Messung_Anzeige(const char *zeile1, const char *zeile2);

#endif
