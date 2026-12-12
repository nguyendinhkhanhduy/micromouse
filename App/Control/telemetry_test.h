#ifndef TELEMETRY_TEST_H
#define TELEMETRY_TEST_H
#include "main.h"
extern volatile uint32_t telemetry_tx_errors;
extern volatile HAL_StatusTypeDef telemetry_encoder_status;
void Telemetry_Test_Init(void);
void Telemetry_Test_Task(void);
void Telemetry_SendFrame(void);
void Telemetry_SendPwmRanges(void);
void Telemetry_SendPidFrame(void);
void Telemetry_SendIdentFrame(void);
uint8_t Telemetry_NavigationNeedsConfig(void);
void Telemetry_SendNavigationFrame(void);
/* ISR-safe request only; does not transmit, plan, drive or renew a lease. */
void Telemetry_RequestNavigationRoute(void);
/* ISR-safe request for the survey saved in flash; main loop sends it with the car stopped. */
void Telemetry_RequestSurvey(void);
uint8_t Telemetry_SendSurvey(void);
#endif
