/******************************************************************************
* File Name:   main.c
*
* Description: Main task enabling to handle the RAB3 Radar board and the BLE communication.
*
* Company: Rutronik Elektronische Bauelemente GmbH
*
* Rutronik Elektronische Bauelemente GmbH Disclaimer: The evaluation board
* including the software is for testing purposes only and,
* because it has limited functions and limited resilience, is not suitable
* for permanent use under real conditions. If the evaluation board is
* nevertheless used under real conditions, this is done at one’s responsibility;
* any liability of Rutronik is insofar excluded
*******************************************************************************/

#include <stdio.h>
#include <stdlib.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>


#include "bgt60tr13c/xensiv_bgt60trxx.h"
#include "bgt60tr13c/hal_gpio_bgt60tr13c.h"
#include "bgt60tr13c/bgt60tr13c_registers.h"

#include "algo/presence_detection/include/presence_detection.h"
#include "algo/presence_detection/include/location_filter.h"

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>

#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/gatt.h>

#include <math.h>
#include <string.h>

#define RDK3_SENSOR_RADAR_BIT          (1U << RDK3_SENSOR_RADAR_PRESENCE)  /* 0x200 */

#define RDK3_RADAR_TYPE_INFORMATION    3
#define RDK3_RADAR_TYPE_POSITION       4

/**
 * Service UUID (same as RDK3)
 */
#define BT_UUID_SERVICE_VAL \
	BT_UUID_128_ENCODE(0x76B6758B, 0xFEDC, 0x45F0, 0xA5A4, 0x4F49559BD71D)

#define BT_UUID_CHAR_VAL \
	BT_UUID_128_ENCODE(0x9DC72F3C, 0x9623, 0x479B, 0xB2E3, 0xCA83316A0A0F)

#define BT_UUID_SERVICE	BT_UUID_DECLARE_128(BT_UUID_SERVICE_VAL)
#define BT_UUID_CHAR	BT_UUID_DECLARE_128(BT_UUID_CHAR_VAL)

static bool notify_mysensor_enabled = false;

static ssize_t write_char(struct bt_conn *conn, const struct bt_gatt_attr *attr, const void *buf,
			 uint16_t len, uint16_t offset, uint8_t flags);

static void mylbsbc_ccc_mysensor_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
	notify_mysensor_enabled = (value == BT_GATT_CCC_NOTIFY);
}

BT_GATT_SERVICE_DEFINE(my_lbs_svc, BT_GATT_PRIMARY_SERVICE(BT_UUID_SERVICE),
				BT_GATT_CHARACTERISTIC(BT_UUID_CHAR, BT_GATT_CHRC_WRITE | BT_GATT_CHRC_NOTIFY, BT_GATT_PERM_WRITE, NULL, write_char, NULL),
				BT_GATT_CCC(mylbsbc_ccc_mysensor_cfg_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
);


static bool push_mode_enabled = false;

/**
 * @brief Callback function called when BLE client writes to the characteristic.
 */
static ssize_t write_char(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                          const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
	if (len < 1) {
		return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
	}

	uint8_t cmd = *((const uint8_t *)buf);
	
	if (cmd == 0) {
    	uint32_t sensors = (1U << 3);
		bt_gatt_notify(conn, &my_lbs_svc.attrs[2], &sensors, sizeof(sensors));
	}
	else if (cmd == 1) {
		// Activate push-mode
		push_mode_enabled = true;

		uint8_t ack = 2;  /* command + 1 */
		bt_gatt_notify(conn, &my_lbs_svc.attrs[2], &ack, sizeof(ack));

	}

	return len;
}

static const uint8_t notification_overhead = 4;

static void notify_radar_presence(uint32_t timestamp,
                                  float distance,
                                  uint8_t type,
                                  float maxmacro,
                                  float maxmicro,
                                  float thresholdmacro,
                                  float thresholdmicro)
{
	const uint8_t data_size = 25; // Timestamp: 4. Distance: 4, Type: 1, MaxMacro: 4, MaxMicro: 4, ThresholdMacro: 4, ThresholdMicro: 4
	const uint8_t notification_size = data_size + notification_overhead;
	const uint16_t sensor_id = 0x9;
	uint8_t data[notification_size];

	data[0] = (uint8_t) (sensor_id & 0xFF);
	data[1] = (uint8_t) (sensor_id >> 8);

	data[2] = data_size;

	*((uint32_t*) &data[3]) = timestamp;
	*((float*) &data[7]) = distance;

	data[11] = type;

	*((float*) &data[12]) = maxmacro;
	*((float*) &data[16]) = maxmicro;
	*((float*) &data[20]) = thresholdmacro;
	*((float*) &data[24]) = thresholdmicro;

	data[notification_size - 1] = 0x3;

    if (notify_mysensor_enabled && push_mode_enabled)
    {
        int err = bt_gatt_notify(NULL,
                                 &my_lbs_svc.attrs[2],
                                 data,
                                 notification_size);

		if (err != 0)
		{
			printk("bt_gatt_notify error: %d\n", err);
		}
    }
}

#define NUM_SAMPLES_PER_FRAME                      \
    (XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP * \
     XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME *  \
     XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS)


/* size of stack area used by each thread */
#define STACKSIZE 1024 * 32

/* scheduling priority used by each thread */
#define PRIORITY 7

K_THREAD_STACK_DEFINE(radar_stack_area, STACKSIZE);
static struct k_thread radar_task_thread;

/* ~24 KiB raw FIFO + ~32 KiB ADC samples — must not live on task stack */
static uint8_t samples_array[(NUM_SAMPLES_PER_FRAME * 12) / 8];
static uint16_t calculated_data[NUM_SAMPLES_PER_FRAME];

K_SEM_DEFINE(irq_sem, 0, 1);

static void irq_handler(void *param) {
	k_sem_give(&irq_sem);
}

/* 1000 msec = 1 sec */
#define SLEEP_TIME_MS   1000

#define SPI_OP SPI_OP_MODE_MASTER | SPI_WORD_SET(8)
const struct spi_dt_spec spi_bgt_dev = SPI_DT_SPEC_GET(DT_NODELABEL(bgt), SPI_OP);

xensiv_bgt60trxx_t bgt60trxx_sensor;

/**
 * Convert the compressed 12 bits values into 16 bits values
 */
static void bgt60tr13c_extract_adc_values(const uint8_t* raw_readout, uint16_t* out_values, size_t out_size) 
{
	if ((raw_readout == NULL) || (out_values == NULL)) 
	{
		return;
	}

	for (size_t i = 0; i < out_size; i++)
	{
		size_t byteIndex = i * 3 / 2;
		if (i % 2 == 0) 
		{
			out_values[i] = ((uint16_t)raw_readout[byteIndex] << 4) | (raw_readout[byteIndex + 1] >> 4);
		}
		else 
		{
			out_values[i] = ((uint16_t)(raw_readout[byteIndex] & 0x0F) << 8) |
			raw_readout[byteIndex + 1];
		}
	}
}

/**
 * @brief Initialize the radar sensor (do not start frame generation yet)
 */
static int32_t radar_sensor_init()
{
	// Init performs a hard reset of the sensor
	int32_t retval = xensiv_bgt60trxx_init(&bgt60trxx_sensor, (void*) &spi_bgt_dev, false);
	if (retval != 0)
	{
		printk("xensiv_bgt60trxx_init error: %d \n", retval);
		return -1;
	}

	xensiv_bgt60trxx_device_t device_type = xensiv_bgt60trxx_get_device(&bgt60trxx_sensor);
	switch(device_type)
	{
		case XENSIV_DEVICE_BGT60UTR11:
			printk("ERROR Device type is XENSIV_DEVICE_BGT60UTR11\n");
			return -2;
		case XENSIV_DEVICE_BGT60UTR13D:
			printk("ERROR Device type is XENSIV_DEVICE_BGT60UTR13D\n");
			return -2;
		case XENSIV_DEVICE_BGT60TR13C:
			printk("Device type is XENSIV_DEVICE_BGT60TR13C\n");
			break;
		case XENSIV_DEVICE_UNKNOWN:
			printk("ERROR Device type is XENSIV_DEVICE_UNKNOWN\n");
			return -2;
	}

	// Init configuration
	retval = xensiv_bgt60trxx_config(&bgt60trxx_sensor, register_list, ARRAY_SIZE(register_list));
	if (retval != 0)
	{
		printk("xensiv_bgt60trxx_config error: %d \n", retval);
		return -3;
	}

	retval = xensiv_bgt60trxx_set_fifo_limit(&bgt60trxx_sensor, NUM_SAMPLES_PER_FRAME * 2);
	if (retval != 0)
	{
		printk("xensiv_bgt60trxx_set_fifo_limit error: %d \n", retval);
		return -4;
	}

	return 0;
}

void radar_task(void *a, void *b, void *c)
{
	presence_detection_param_t params = {};
    radar_configuration_t radar_configuration = {};
	location_filter_configuration_t location_filter_configuration = {};
	location_filter_t location_filter = {};

	location_filter_configuration.confidence_counter = 3;
	location_filter_configuration.confidence_distance = 0.5;
	location_filter_configuration.accepted_zero_counter = 2;

	location_filter_init(&location_filter, &location_filter_configuration);

    radar_configuration.antenna_count = XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS;
    radar_configuration.chirps_per_frame =
        XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME;
    radar_configuration.samples_per_chirp =
        XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP;
    radar_configuration.start_freq = XENSIV_BGT60TRXX_CONF_START_FREQ_HZ;
    radar_configuration.end_freq = XENSIV_BGT60TRXX_CONF_END_FREQ_HZ;
    radar_configuration.sampling_rate = XENSIV_BGT60TRXX_CONF_SAMPLE_RATE;

    params.threshold = 2;
    params.bin_start = 0;
    params.bin_end = 0;

    presence_detection_set_malloc_free(malloc, free);
    if (presence_detection_init(radar_configuration, params) != 0) 
	{
        printk("Presence detection init failed\n");
		return;
    }

	while(1)
	{
		bool error_occured = false;
		if (k_sem_take(&irq_sem, K_MSEC(200)) == 0) 
		{
			int32_t retval = xensiv_bgt60trxx_get_fifo_data(&bgt60trxx_sensor, (uint16_t*)samples_array, NUM_SAMPLES_PER_FRAME);
			if (retval != 0)
			{
				printk("xensiv_bgt60trxx_get_fifo_data error (%d) - Re-init. \n", retval);
				error_occured = true;
			}
			else
			{
				// Convert data
				bgt60tr13c_extract_adc_values(samples_array, calculated_data, NUM_SAMPLES_PER_FRAME);
				
				// Feed algorithm
				presence_detection_out_t results;
				presence_detection_feed(calculated_data, &results);

				// Generate
				uint32_t timestamp = k_uptime_get_32();

				printk("%d - %d \r\n", timestamp, (int)(results.amplitude * 100));
				
				// Output values of the algorithm (macro / micro motion)
    			notify_radar_presence(timestamp,
					results.range,
					RDK3_RADAR_TYPE_INFORMATION,
					results.amplitude,
					0.0f,
					1.0f,
					1.0f);

				float range = NAN;
				float amplitude = 0.0f;
				float azimuth = 0.0f;
				float x = NAN;
				float y = NAN;

				if (results.amplitude < 1.f)
				{
					// Amplitude too small - let empty
					location_filter_feed(&location_filter, 0, 0);
				}
				else 
				{
					// Compute position
					float cx = results.range * cosf(results.azimuth);
					float cy = results.range * sinf(results.azimuth);

					// Put through location filter
					if (location_filter_feed(&location_filter, cx, cy) == 0)
					{
						range = results.range;
						x = cx;
						y = cy;
						amplitude = results.amplitude;
						azimuth = results.azimuth;
					}
				}

				notify_radar_presence(timestamp,
					range,
					RDK3_RADAR_TYPE_POSITION,
					amplitude,
					azimuth,
					x,
					y);
			}
		}
		else
		{
			printf("Timeout\n");
			error_occured = true;
		}

		if (error_occured)
		{
			for(;;)
			{
				int32_t retval = radar_sensor_init();
				if (retval != 0)
				{
					printk("radar_sensor_init error: %d - wait 1 second and retry\n", retval);
					k_msleep(1000);
					continue;
				}

				printk("Okay! Start frame\n");

				xensiv_bgt60trxx_start_frame(&bgt60trxx_sensor, true);
				k_sem_reset(&irq_sem);

				break;
			}
		}

	} // end while(1)
}

// BT initialization handler
static void bt_ready(int err) 
{
	printk("bt_ready: %d\n", err);
    if (err) {
        return;
    }
}

#define DEVICE_NAME             CONFIG_BT_DEVICE_NAME
#define DEVICE_NAME_LEN         (sizeof(DEVICE_NAME) - 1)

/**
 * Advertising data
 */
static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
	BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
};

/**
 * Scan response packet
 */

static unsigned char url_data[] ={0x17,'/','/','r','u','t','r','o','n','i','k','.','c','o','m'};

static const struct bt_data sd[] = {
    BT_DATA(BT_DATA_URI, url_data,sizeof(url_data)),
};

struct bt_conn *my_conn;

static void connected(struct bt_conn *conn, uint8_t err) {
    printk("BLE connected: err = %d\n", err);

	if(err){
		printk("Error, return...\n");
		return;
	}

	my_conn = bt_conn_ref(conn);
}

static void disconnected(struct bt_conn *conn, uint8_t reason) {
    printk("BLE disconnected: reason = %d\n", reason);

    if (my_conn) {
        bt_conn_unref(my_conn);
        my_conn = NULL;
    }

    push_mode_enabled = false;
}

void on_le_param_updated(struct bt_conn *conn, uint16_t interval, uint16_t latency, uint16_t timeout)
{
    double connection_interval = interval*1.25;         // in ms
    uint16_t supervision_timeout = timeout*10;          // in ms
    printk("Connection parameters updated: interval %.2f ms, latency %d intervals, timeout %d ms\n", connection_interval, latency, supervision_timeout);
}

static const struct bt_le_adv_param *adv_param = BT_LE_ADV_PARAM((BT_LE_ADV_OPT_CONN|BT_LE_ADV_OPT_USE_IDENTITY), 
                800, /*Min Advertising Interval 500ms (800*0.625ms) */
                801, /*Max Advertising Interval 500.625ms (801*0.625ms)*/
                NULL); /* Set to NULL for undirected advertising*/

static struct k_work adv_work;

static void adv_work_handler(struct k_work *work)
{
	int err = bt_le_adv_start(adv_param, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));

	if (err) {
		printk("Advertising failed to start (err %d)\n", err);
		return;
	}

	printk("Advertising successfully started\n");
}

static void advertising_start(void)
{
	k_work_submit(&adv_work);
}
static void recycled_cb(void)
{
	printk("Connection object available from previous conn. Disconnect is complete!\n");
	advertising_start();
}

static struct bt_conn_cb conn_callbacks = {
    .connected = connected,
    .disconnected = disconnected,
	.le_param_updated = on_le_param_updated,
	.recycled = recycled_cb
};

int main(void)
{
	printk("BGT60TR13C demo with BLE v1.1 – 0.1 s frame\n");

	// Check SPI (needed for BGT60TR13C communication)
	if(!spi_is_ready_dt(&spi_bgt_dev))
	{
		printk("SPI is not ready.\n");
		return 0;
	}

	// Init GPIOs
	if (!hal_gpio_bgt60tr13c_init(irq_handler))
	{
		printk("Cannot init hal gpios\n");
		return 0;
	}

	// Initialize BLE
	int ble_result = bt_enable(bt_ready);
    if (ble_result != 0)
	{
		printk("bt_enable error : %d \n", ble_result);
		return 0;
	}

	ble_result = bt_conn_cb_register(&conn_callbacks);
	if (ble_result != 0)
	{
		printk("bt_conn_cb_register error : %d \n", ble_result);
		return 0;
	}

	// Start advertising
	k_work_init(&adv_work, adv_work_handler);
	advertising_start();

	// Init BGT60TR13C sensor
	int32_t retval = xensiv_bgt60trxx_init(&bgt60trxx_sensor, (void*) &spi_bgt_dev, false);
	if (retval != 0)
	{
		printk("xensiv_bgt60trxx_init error: %d \n", retval);
		return 0;
	}

	xensiv_bgt60trxx_device_t device_type = xensiv_bgt60trxx_get_device(&bgt60trxx_sensor);
	switch(device_type)
	{
		case XENSIV_DEVICE_BGT60UTR11:
			printk("ERROR Device type is XENSIV_DEVICE_BGT60UTR11\n");
			return 0;
		case XENSIV_DEVICE_BGT60UTR13D:
			printk("ERROR Device type is XENSIV_DEVICE_BGT60UTR13D\n");
			return 0;
		case XENSIV_DEVICE_BGT60TR13C:
			printk("Device type is XENSIV_DEVICE_BGT60TR13C\n");
			break;
		case XENSIV_DEVICE_UNKNOWN:
			printk("ERROR Device type is XENSIV_DEVICE_UNKNOWN\n");
			return 0;
	}

	// Init configuration
	retval = xensiv_bgt60trxx_config(&bgt60trxx_sensor, register_list, ARRAY_SIZE(register_list));
	if (retval != 0)
	{
		printk("xensiv_bgt60trxx_config error: %d \n", retval);
		return 0;
	}

	retval = xensiv_bgt60trxx_set_fifo_limit(&bgt60trxx_sensor, NUM_SAMPLES_PER_FRAME * 2);
	if (retval != 0)
	{
		printk("xensiv_bgt60trxx_set_fifo_limit error: %d \n", retval);
		return 0;
	}

	printk("Radar sensor initialized. Wait 1sec and start frame generation.\n");
	k_msleep(1000);

	// start frame generation (100 ms)
	retval = xensiv_bgt60trxx_start_frame(&bgt60trxx_sensor, true);
	if (retval != 0)
	{
		printk("xensiv_bgt60trxx_start_frame error: %d \n", retval);
		return 0;
	}
	printk("xensiv_bgt60trxx_start_frame success\n");

	k_thread_create(&radar_task_thread, radar_stack_area, K_THREAD_STACK_SIZEOF(radar_stack_area),
			radar_task, NULL, NULL, NULL, PRIORITY, 0, K_NO_WAIT);

	return 0;
}