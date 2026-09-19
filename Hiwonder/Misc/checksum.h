/** * @file checksum.h * @author Lu Yongping (Lucas@hiwonder.com) * @brief Declarations for several checksum algorithms * @version 0.1 * @date 2023-05-20 * * @copyright Copyright (c) 2023 * */
 
#ifndef __CHECKSUM_H__
#define __CHECKSUM_H__

#include <stdio.h>
#include <stdint.h>

/**
*@defgroup Checksum Checksum
* @{
*/

/**
* @brief additive checksum
* @param buf Data to process
* @param len Number of bytes to process
* @return Additive checksum result; only the low 8 bits are valid
*/
uint16_t checksum_sum(const uint8_t *buf, uint16_t len);

/** * @brief XOR checksum * @details Compute the XOR of all bytes * @param buf Data to process * @param len Number of bytes to process * @return XOR checksum result; only the low 8 bits are valid */
uint16_t checksum_xor(const uint8_t *buf, uint16_t len);  

/** * @brief CRC8 checksum * @details Compute and return the CRC8 of the input data * @param buf Data to process * @param len Number of bytes to process * @return CRC8 result; only the low 8 bits are valid */
uint16_t checksum_crc8(const uint8_t *buf, uint16_t len);  /* CRC8 checksum */


/** * @brief CRC16 checksum * @details Compute and return the CRC16 of the input data * @param buf Data to process * @param len Number of bytes to process * @return CRC16 result */
uint16_t checksum_crc16(const uint8_t *buf, uint16_t len); /* CRC16 checksum */

/**
 * @} 
 */

#endif /* __CHECK_H__ */
