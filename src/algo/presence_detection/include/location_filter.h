/******************************************************************************
* File Name:   location_filter.h
*
*  Company: Rutronik Elektronische Bauelemente GmbH
*
* Rutronik Elektronische Bauelemente GmbH Disclaimer: The evaluation board
* including the software is for testing purposes only and,
* because it has limited functions and limited resilience, is not suitable
* for permanent use under real conditions. If the evaluation board is
* nevertheless used under real conditions, this is done at one’s responsibility;
* any liability of Rutronik is insofar excluded
*******************************************************************************/

#include <stdint.h>

typedef struct
{
    float confidence_distance;
    int confidence_counter;
    int accepted_zero_counter;
} location_filter_configuration_t;

typedef struct
{
    location_filter_configuration_t configuration;
    int counter;
    int empty_counter;
    float x;
    float y;
} location_filter_t;

/**
 * @brief Initialize the location filter
 * Copy the configuration and init the internal counters
 */
void location_filter_init(location_filter_t* location_filter, location_filter_configuration_t* configuration);

/**
 * @brief Feed with values
 * 
 * @retval 0 Success, value is not an outlier
 * @retval -1 Value is an outlier
 */
int location_filter_feed(location_filter_t* location_filter, float x, float y);