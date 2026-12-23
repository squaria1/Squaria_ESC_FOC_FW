/**
 * @file motion_plant_select.h
 * @brief Compile-time choice between the SimpleFOC plant and the bare-metal plant.
 *
 * Leave MOTION_PLANT_BAREMETAL undefined to keep the working SimpleFOC plant in
 * motion_plant.cpp. Define it here, or pass -DMOTION_PLANT_BAREMETAL, to build
 * motion_plant_baremetal.c instead. The sensorless loop calls the same
 * motion_plant_* functions either way.
 *
 * The env stm32g474vbt6_baremetal in platformio.ini passes the flag.
 */
#ifndef MOTION_PLANT_SELECT_H
#define MOTION_PLANT_SELECT_H

#define MOTION_PLANT_BAREMETAL 1

#endif
