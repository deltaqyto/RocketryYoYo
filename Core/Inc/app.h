/**
  ******************************************************************************
  * @file           : app.h
  * @brief          : Application entry points called from main.c
  ******************************************************************************
  * Hooks into the CubeMX-generated main():
  *   app_setup() runs once after all MX_*_Init() calls have completed.
  *   app_loop()  runs repeatedly inside the main while(1).
  ******************************************************************************
  */
#ifndef __APP_H
#define __APP_H

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  One-time application init, called after peripheral init.
  * @retval None
  */
void app_setup(void);

/**
  * @brief  Application main loop body
  * @retval None
  */
void app_loop(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_H */
