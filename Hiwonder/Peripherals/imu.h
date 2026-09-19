/** * @file imu.h * @author Lu Yongping (Lucas@hiwonder.com) * @brief IMU data definitions and function declarations * @version 0.1 * @date 2023-05-06 * * @copyright Copyright (c) 2023 * */
#ifndef _IMU_H_
#define _IMU_H_


#include <stdint.h>
#include <stdio.h>
/**
 * @defgroup IMU
 * @{
*/

/**
* @brief Enumeration of possible IMU axes
*
*/
typedef enum {
    IMU_AXIS_X, /**< @brief IMU X axis */
    IMU_AXIS_Y, /**< @brief IMU Y axis */
    IMU_AXIS_Z, /**< @brief IMU Z axis */
    IMU_AXIS_W, /**< @brief IMU W axis (quaternion) */
} IMU_AxisEnum;


typedef struct IMU_Object IMU_ObjectTypeDef; /**< @brief Type declaration for IMU object*/

/**
* @brief IMU object structure
*
*/
struct IMU_Object {
    /** * @brief Reset IMU */
    void (*reset)(IMU_ObjectTypeDef *self);


    /** * @brief Calibrate IMU using the current attitude as the reference */
    void (*calibrat)(IMU_ObjectTypeDef *self);

    /** * @brief Update data from the sensor */
    int (*update)(IMU_ObjectTypeDef *self);

    /** * @brief Get current attitude Euler angles, * @param [out] rpy pointer to a 3-element float array for returned values * @retval 0 success, rpyvalue valid * @retval !=0 failure, rpyvalue invalid */
    int (*get_euler)(IMU_ObjectTypeDef *self, float *rpy);


    /** * @brief Get current attitude quaternion, * @param [out] quat pointer to a 4-element float array for returned values * @retval 0 success, quatvalue valid * @retval !=0 failure, quatvalue invalid */
    int (*get_quat)(IMU_ObjectTypeDef *self, float *quat);


    /** * @brief Get acceleration in g for all axes, * @param [out] xyz pointer to a 3-element float array for returned values * @retval 0 success, xyzvalue valid * @retval !=0 failure, xyzvalue invalid */
    int (*get_accel)(IMU_ObjectTypeDef *self, float *xyz);


    /** * @brief Get angular velocity for all axes, * @param [out] xyz pointer to a 3-element float array for returned values * @retval 0 success, xyzvalue valid * @retval !=0 failure, xyzvalue invalid */
    int (*get_gyro)(IMU_ObjectTypeDef *self, float *xyz);


    /** * @brief Get acceleration in g for one axis, * @param axis axis to retrieve * @param [out] accel pointer for returned acceleration * @retval 0 success, accelvalue valid * @retval !=0 failure, accelvalue invalid */
    int (*get_accel_axis)(IMU_ObjectTypeDef *self, IMU_AxisEnum axis, float *accel);


    /** * @brief Get angular velocity for one axis, * @param axis axis to retrieve * @param [out] gyro pointer for returned angular velocity * @retval 0 success, gyrovalue valid * @retval !=0 failure, gyrovalue invalid */
    int (*get_gyro_axis)(IMU_ObjectTypeDef *self, IMU_AxisEnum axis, float *gyro);
};

/** @} */
#endif

