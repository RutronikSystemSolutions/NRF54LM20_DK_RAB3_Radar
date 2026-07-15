/******************************************************************************
* File Name:   main.c
*
* Description: Main task enabling to handle the RAB3 Radar board and the BLE communication.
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

#include <stdio.h>
#include <stdlib.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>


#include "bgt60tr13c/xensiv_bgt60trxx.h"
#include "bgt60tr13c/hal_gpio_bgt60tr13c.h"
#include "bgt60tr13c/bgt60tr13c_registers.h"

#include "algo/presence_detection/include/presence_detection.h"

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
	printk("Notify enabled: %d \n", (int)notify_mysensor_enabled);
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
	printk("CMD is: %d\n", cmd);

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

K_THREAD_STACK_DEFINE(task1_stack_area, STACKSIZE);
static struct k_thread task1_data;

/* ~24 KiB raw FIFO + ~32 KiB ADC samples — must not live on task stack */
static uint8_t samples_array[(NUM_SAMPLES_PER_FRAME * 12) / 8];
static uint16_t calculated_data[NUM_SAMPLES_PER_FRAME];

K_SEM_DEFINE(irq_sem, 0, 1);

static void irq_handler(void *param) {
	k_sem_give(&irq_sem);
}

/* 1000 msec = 1 sec */
#define SLEEP_TIME_MS   1000

/* The devicetree node identifier for the "led0" alias. */
#define LED0_NODE DT_ALIAS(led0)
#define LED1_NODE DT_ALIAS(led1)

/*
 * A build error on this line means your board is unsupported.
 * See the sample documentation for information on how to fix this.
 */
static const struct gpio_dt_spec led_presence = GPIO_DT_SPEC_GET(LED0_NODE, gpios);
static const struct gpio_dt_spec led_ble_connection = GPIO_DT_SPEC_GET(LED1_NODE, gpios);

static const struct gpio_dt_spec bgt_irq =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), bgt_irq_gpios);

#define SPI_OP SPI_OP_MODE_MASTER | SPI_WORD_SET(8)
const struct spi_dt_spec bgt_dev = SPI_DT_SPEC_GET(DT_NODELABEL(bgt), SPI_OP);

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

static uint32_t app_timestamp = 0;

/* ----------------------------------------------------------------------------
 * Distance filter settings
 * --------------------------------------------------------------------------*/
static bool distance_filter_initialized = false;
static float filtered_distance = 0.0f;
static const float distance_filter_alpha = 0.25f;
static const float distance_jump_threshold = 1.5f;
static const float weak_magnitude_threshold = 15.0f;

static void reset_distance_filter(void)
{
	distance_filter_initialized = false;
	filtered_distance = 0.0f;
}

/* ----------------------------------------------------------------------------
 * Heartbeat timing
 * --------------------------------------------------------------------------*/
static uint32_t last_heartbeat_time_ms = 0;
static const uint32_t heartbeat_interval_ms = 100; /* match 100 ms frame period */
static bool frame_had_detection = false;

/* ----------------------------------------------------------------------------
 * presence_detection listener callback
 * --------------------------------------------------------------------------*/
void presence_detection_listener(float magnitude, float distance, float angle)
{
    uint32_t timestamp = k_uptime_get_32();

    frame_had_detection    = true;
    app_timestamp          = timestamp;
    last_heartbeat_time_ms = timestamp;

    gpio_pin_toggle_dt(&led_presence);

    printk("PD listener: mag=%f distance=%f angle=%f\n",
           (double)magnitude, (double)distance, (double)angle);

    // Output values of the algorithm
    notify_radar_presence(timestamp,
                          0.0f,
                          RDK3_RADAR_TYPE_INFORMATION,
                          magnitude,
                          0.0f,
                          1.0f,
                          1.0f);

    /* Outlier suppression before EMA filter */
    if (distance_filter_initialized)
    {
        float jump = fabsf(distance - filtered_distance);
        if ((jump > distance_jump_threshold) &&
            (magnitude < weak_magnitude_threshold))
        {
            printk("Distance outlier ignored: raw=%f filtered=%f mag=%f\n",
                   (double)distance, (double)filtered_distance, (double)magnitude);
            distance = filtered_distance;
        }
    }

    /* EMA distance filter */
    if (!distance_filter_initialized)
    {
        filtered_distance = distance;
        distance_filter_initialized = true;
    }
    else
    {
        filtered_distance = (distance_filter_alpha * distance) +
                            ((1.0f - distance_filter_alpha) * filtered_distance);
    }

    /* Position aus gefilterter Distance + Angle berechnen */
    float x = filtered_distance * cosf(angle);
    float y = filtered_distance * sinf(angle);

    /* Oberes Diagramm */
    notify_radar_presence(timestamp,
                          filtered_distance,
                          RDK3_RADAR_TYPE_POSITION,
                          magnitude,
                          filtered_distance,
                          x,
                          y);
}

/* ----------------------------------------------------------------------------
 * send_no_detection_sync_frame
 *
 * Called when a radar frame had no detection.
 * • lower graph: Type 3 keeps PresenceValues time axis running
 * • upper graph: Type 4 with NaN distance advances DetectedValues without a point
 * --------------------------------------------------------------------------*/
static void send_no_detection_sync_frame(void)
{
	uint32_t now = k_uptime_get_32();

	if ((now - last_heartbeat_time_ms) < heartbeat_interval_ms) {
		return;
	}

	app_timestamp = now;
	last_heartbeat_time_ms = now;
	reset_distance_filter();

	notify_radar_presence(now,
	                      0.0f,
	                      RDK3_RADAR_TYPE_INFORMATION,
	                      0.0f,
	                      0.0f,
	                      1.0f,
	                      1.0f);

	notify_radar_presence(now,
	                      NAN,
	                      RDK3_RADAR_TYPE_POSITION,
	                      0.0f,
	                      0.0f,
	                      NAN,
	                      NAN);
}

static size_t allocated_size = 0;

void* custom_malloc(size_t size)
{
	allocated_size += size;
	printf("custom_malloc: %d\r\n", size);
	printf("custom_malloc total size: %d\r\n", allocated_size);
	return malloc(size);
}

void custom_free(void* ptr)
{
	printf("custom_free\r\n");
	free(ptr);
}

void task1(void *a, void *b, void *c)
{
	presence_detection_param_t params = {};
    radar_configuration_t radar_configuration = {};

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

    presence_detection_set_malloc_free(custom_malloc, custom_free);
    presence_detection_set_listener(presence_detection_listener);

    if (0 != presence_detection_init(radar_configuration, params)) 
	{
        printk("Presence detection init failed\n");
		return;
    }

	printk("Presence detection intialized\n");

	while(1)
	{
		if (k_sem_take(&irq_sem, K_MSEC(200)) == 0) 
		{
			int32_t retval = xensiv_bgt60trxx_get_fifo_data(&bgt60trxx_sensor, (uint16_t*)samples_array, NUM_SAMPLES_PER_FRAME);
			if (retval != 0)
			{
				reset_distance_filter();

				printk("xensiv_bgt60trxx_get_fifo_data: %d \n", retval);
				printk("GSR0 was: %d \n", xensiv_bgt60trxx_get_last_gsr0());

				uint32_t fifo_status = 0;
				retval = xensiv_bgt60trxx_get_fifo_status(&bgt60trxx_sensor, &fifo_status);

				printk("xensiv_bgt60trxx_get_fifo_status = %d (retval = %d) \n", fifo_status, retval);
				
				// Restart frame generation
				xensiv_bgt60trxx_start_frame(&bgt60trxx_sensor, false);
				k_msleep(10);
				xensiv_bgt60trxx_start_frame(&bgt60trxx_sensor, true);
			}
			else
			{
				// Convert data
				bgt60tr13c_extract_adc_values(samples_array, calculated_data, NUM_SAMPLES_PER_FRAME);

				// Feed algorithm
				presence_detection_feed(calculated_data);

				if (!frame_had_detection) {
					send_no_detection_sync_frame();
				}
				frame_had_detection = false;

				memset(samples_array, 0, sizeof(samples_array));
				memset(calculated_data, 0, sizeof(calculated_data));
			}
		}
		else
		{
			reset_distance_filter();

			int irq_state = gpio_pin_get_dt(&bgt_irq);

			if (irq_state < 0)
			{
				printk("BGT IRQ GPIO read error: %d\n", irq_state);
			}
			else
			{
				printk("BGT IRQ GPIO is %s\n", irq_state ? "HIGH" : "LOW");
			}

			printk("Cannot get data from BGT - restarting frame generation\n");

			xensiv_bgt60trxx_start_frame(&bgt60trxx_sensor, false);
			k_msleep(10);
			xensiv_bgt60trxx_start_frame(&bgt60trxx_sensor, true);

			continue;
		}
	}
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

	gpio_pin_set_dt(&led_ble_connection, 1);
}

static void disconnected(struct bt_conn *conn, uint8_t reason) {
    printk("BLE disconnected: reason = %d\n", reason);

    if (my_conn) {
        bt_conn_unref(my_conn);
        my_conn = NULL;
    }

    push_mode_enabled = false;
    reset_distance_filter();

    xensiv_bgt60trxx_start_frame(&bgt60trxx_sensor, false);

    gpio_pin_set_dt(&led_ble_connection, 0);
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
	printk("BGT60TR13C demo with BLE v1.0 – 0.1 s frame\n");

	int ret;
	// bool led_state = true;

	if (!gpio_is_ready_dt(&led_presence)) {
		return 0;
	}

	ret = gpio_pin_configure_dt(&led_presence, GPIO_OUTPUT_INACTIVE);
	if (ret < 0) {
		return 0;
	}

	if (!gpio_is_ready_dt(&led_ble_connection)) {
		return 0;
	}

	ret = gpio_pin_configure_dt(&led_ble_connection, GPIO_OUTPUT_INACTIVE);
	if (ret < 0) {
		return 0;
	}

	if(!spi_is_ready_dt(&bgt_dev))
	{
		printk("SPI is not ready.\n");
		return 0;
	}

	printk("SPI is ready - let's go\n");

	// Init GPIOs
	if (!hal_gpio_bgt60tr13c_init(irq_handler))
	{
		printk("Cannot init hal gpios\n");
		return 0;
	}

	// Perform an hardware reset
	xensiv_bgt60trxx_hard_reset(&bgt60trxx_sensor);

	// BLE stuff
	int ble_result = bt_enable(bt_ready);
    printk("bt_enable: %d \n", ble_result);

	ble_result = bt_conn_cb_register(&conn_callbacks);
	printk("bt_conn_cb_register: %d \n", ble_result);

	k_work_init(&adv_work, adv_work_handler);
	advertising_start();

	printk("Try to init\n");

	// Init BGT60TR sensor
	int32_t retval = xensiv_bgt60trxx_init(&bgt60trxx_sensor, (void*) &bgt_dev, false);
	if (retval != 0)
	{
		printk("xensiv_bgt60trxx_init error: %d \n", retval);
		return 0;
	}
	printk("xensiv_bgt60trxx_init success\n");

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

	printk("Init registers\n");
	retval = xensiv_bgt60trxx_config(&bgt60trxx_sensor, register_list, ARRAY_SIZE(register_list));
	if (retval != 0)
	{
		printk("xensiv_bgt60trxx_config error: %d \n", retval);
		return 0;
	}
	printk("xensiv_bgt60trxx_config success\n");

	retval = xensiv_bgt60trxx_set_fifo_limit(&bgt60trxx_sensor, NUM_SAMPLES_PER_FRAME * 2);
	if (retval != 0)
	{
		printk("xensiv_bgt60trxx_set_fifo_limit error: %d \n", retval);
		return 0;
	}
	printk("xensiv_bgt60trxx_set_fifo_limit success\n");

	printf("Wait before starting\n");
	k_msleep(1000);

	// start frame generation (100 ms)
	retval = xensiv_bgt60trxx_start_frame(&bgt60trxx_sensor, true);
	if (retval != 0)
	{
		printk("xensiv_bgt60trxx_start_frame error: %d \n", retval);
		return 0;
	}
	printk("xensiv_bgt60trxx_start_frame success\n");

	k_thread_create(&task1_data, task1_stack_area, K_THREAD_STACK_SIZEOF(task1_stack_area),
			task1, NULL, NULL, NULL, PRIORITY, 0, K_NO_WAIT);

	return 0;
}
