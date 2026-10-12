/******************************************************************************
* File Name:   location_filter.c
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

#include "location_filter.h"
#include <math.h>

void location_filter_init(location_filter_t* location_filter, location_filter_configuration_t* configuration)
{
    location_filter->configuration.confidence_distance = configuration->confidence_distance;
    location_filter->configuration.confidence_counter = configuration->confidence_counter;
    location_filter->configuration.accepted_zero_counter = configuration->accepted_zero_counter;
    location_filter->counter = 0;
    location_filter->empty_counter = 0;
    location_filter->x = 0;
    location_filter->y = 0;
}

int location_filter_feed(location_filter_t* location_filter, float x, float y)
{
    // Special case - 0 / 0
    if ((x == 0) && (y == 0))
    {
        if ((location_filter->x == 0) && (location_filter->y == 0))
        {
            // Already "cleared"
            location_filter->counter = 0;
            location_filter->empty_counter = 0;
        }
        else 
        {
            location_filter->empty_counter += 1;
            if (location_filter->empty_counter > location_filter->configuration.accepted_zero_counter)
            {
                location_filter->counter = 0;
                location_filter->empty_counter = 0;
                location_filter->x = 0;
                location_filter->y = 0;
            }
        }

        // In all case -> -1
        return -1;
    }

    // Clear empty counter
    location_filter->empty_counter = 0;

    // First?
    if (location_filter->counter == 0)
    {
        location_filter->x = x;
        location_filter->y = y;
        location_filter->counter = 1;
        return -1;
    }

    // Compute distance
    float dx = (x - location_filter->x);
    float dy = (y - location_filter->y);

    float distance = sqrtf(dx*dx + dy*dy);
    if (distance < location_filter->configuration.confidence_distance)
    {
        // Follow
        location_filter->x = x;
        location_filter->y = y;

        location_filter->counter += 1;
        
        if (location_filter->counter > location_filter->configuration.confidence_counter)
        {
            // Avoid overflow
            location_filter->counter = location_filter->configuration.confidence_counter;
            return 0;
        }

        return -1;
    }
    
    // Reset
    location_filter->x = 0;
    location_filter->y = 0;
    location_filter->counter = 0;
    
    return -1;
}