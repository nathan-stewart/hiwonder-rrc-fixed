/** * @file display.h * @author Lu Yongping (Lucas@hiwonder.com) * @brief Base display-device interface * @version 0.1 * @date 2023-05-11 * * @copyright Copyright (c) 2023 * */


#ifndef __DISPLAY_H__
#define __DISPLAY_H__

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>


/**
  * @defgroup Display Display
  * @{
  * @defgroup base
  * @{
 */


typedef struct DisplayObject DisplayObjectTypeDef;

/** * @brief Base class for all display devices * */
struct DisplayObject {
    uint16_t width;            /**< @brief Display width in pixels */
    uint16_t height;           /**< @brief Display height in pixels */
	
	/* Interface */
    /** * @brief Display reset interface * @param self display object pointer * @retval None. */
    void (*reset)(DisplayObjectTypeDef *self);

    /** * @brief Display pixel-draw interface * @param self display object pointer * @param x X coordinate of the pixel to draw * @param y Y coordinate of the pixel to draw * @param color color of the pixel to draw * @retval None. */
    void (*draw_pixel)(DisplayObjectTypeDef *self, int x, int y, uint32_t color);

    /** * @brief Display bitmap-draw interface * @param self display object pointer * @param x1 bitmap upper-left X coordinate * @param y1 bitmap upper-left Y coordinate * @param x2 bitmap lower-right X coordinate * @param y2 bitmap lower-right Y coordinate * @param data bitmap data to draw * @retval None. */
    void (*draw_bitmap)(DisplayObjectTypeDef *self, int x1, int y1, int x2, int y2, uint8_t *data);

    /** * @brief Turn display on * @param self display object pointer * @retval None. */
    void (*display_on)(DisplayObjectTypeDef *self);

    /** * @brief Turn display off * @param self display object pointer * @retval None. */
    void (*display_off)(DisplayObjectTypeDef *self);

    /** * @brief Backlight control interface * @param self ST7789 instance pointer * @param brightness brightness (0~100) * @retval None. */
    void (*set_backlight)(DisplayObjectTypeDef *self, uint32_t brightness);
};

/**
  * @}
  * @}
 */

#endif
