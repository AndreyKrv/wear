/*
 * ds1307.h
 *
 *  Created on: Apr 7, 2024
 *      Author: Martino Giaquinto
 */

#ifndef INC_DS1307_H_
#define INC_DS1307_H_

#include "stdint.h"
#include "i2c.h"

#define DS1307_OK 		0
#define DS1307_ERR		-1
#define DS1307_IC2_ERR	-2


struct date_time_s
{
	uint8_t     seconds;
	uint8_t     minutes;
	uint8_t     hours;
	uint8_t     day;
	uint8_t     date;
	uint8_t     month;
	uint16_t    year;
};

typedef struct date_time_s date_time_t;



int8_t ds1307rtc_init(I2C_HandleTypeDef* hi2c);

int8_t ds1307rtc_get_date_time(date_time_t* datetime);

int8_t ds1307rtc_set_date_time(const date_time_t* datetime);


#endif /* INC_DS1307_H_ */
