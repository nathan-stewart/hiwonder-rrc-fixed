/** * @file display_st7735.h * @author Lu Yongping (Lucas@hiwonder.com) * @brief ST7735 display-driver header * @version 0.1 * @date 2023-05-11 * * @copyright Copyright (c) 2023 * */

#ifndef __DISPLAY_ST7735_H
#define __DISPLAY_ST7735_H

#include "display.h"
#include "display_st7735_reg.h"
/**
  * @addtogroup Display
  * @{
  * @defgroup ST7735 ST7735
  * @{
 */

typedef struct ST7735Object ST7735ObjectTypeDef;
/** * @brief ST7735 object structure *
*/
struct ST7735Object{
	DisplayObjectTypeDef base; /* base display-device class */
	
	/* config */
	int x_offset; /**< @brief X display offset */
	int y_offset; /**< @brief Y display offset */
	
	/* Porting interface */
	/** * @brief SPI write interface * @param self ST7735 instance pointer * @param data pointer to write data * @param len write-data length * @retval None. */
	void (*spi_write)(ST7735ObjectTypeDef *self, uint8_t *data, size_t len);  
	/** * @brief Data/command and chip-select pin interface * @param self ST7735 instance pointer * @param new_dc data/command pin level * @param new_cs chip-select pin level * @retval None. */
	void (*set_dc_cs)(ST7735ObjectTypeDef *self, uint32_t new_dc, uint32_t new_cs);
	/** * @brief Data/command and chip-select pin interface * @param self ST7735 instance pointer * @param new_dc data/command pin level * @param new_cs chip-select pin level * @retval None. */
	void (*set_res)(ST7735ObjectTypeDef *self, uint32_t new_res);
	
	/** * @brief Backlight control interface * @param self ST7735 instance pointer * @param brightness brightness (0~100) * @retval None. */
	void (*set_backlight)(ST7735ObjectTypeDef *self, uint32_t brightness);
	/** * @brief Delay interface * @param self ST7735 instance pointer * @param ms delay duration in milliseconds * @retval None. */
	void (*sleep_ms)(ST7735ObjectTypeDef *self, uint32_t ms);
};


void st7735_object_init(ST7735ObjectTypeDef *self);

/** 
  * @}
  * @}
*/

#endif
