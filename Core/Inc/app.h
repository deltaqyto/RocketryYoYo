/**
 * @file app.h
 * @brief Application entry points called from main.c
 *
 * app_setup() runs once after all MX_*_Init() calls have completed.
 * app_loop() runs repeatedly inside the main while(1).
 */
#ifndef __APP_H
#define __APP_H

#ifdef __cplusplus
extern "C" {
#endif

/// One-time application init, called after peripheral init
void app_setup(void);

/// Application main loop body
void app_loop(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_H */
