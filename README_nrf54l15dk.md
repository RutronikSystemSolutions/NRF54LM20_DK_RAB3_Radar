# NRF54L15-DK / RAB3-Radar

This project enables to demonstrate how to use a BGT60TR13C radar sensor from Infineon with a nRF54L15-DK from Nordic.

## Required hardware

- [nRF54L15-DK](https://www.rutronik24.fr/produit/nordic/nrf54l15dk/24633816.html)
- [RAB3-Radar](https://www.rutronik24.fr/produit/rutronik/rab3radar/23169671.html)

## Hardware connections

| Signal | nRF54L15-DK pin | RAB3-Radar Pin |
| ------ | --------------- | -------------- |
| bgt_cs        | P2.05 - Connector P2 Pin 8    | CS_VREF - P1.3        |
| bgt_sen_rst   | P2.06 - Connector P2 Pin 9    | SEN_RST_VREF - P5.7   |
| bgt_mod_pwr   | P2.07 - Connector P2 Pin 10   | MOD_PWR - P5.4        |
| bgt_mod_rst   | P2.08 - Connector P2 Pin 11   | MOD_RST - P5.6        |
| bgt_sen_pwr   | P2.09 - Connector P2 Pin 12   | SEN_PWR - P5.8        |
| bgt_irq       | P1.12 - Connector P1 Pin 15   | IRQ_VREF - P5.5       |
| MISO          | P2.04 - Connector P2 Pin 7    | MISO_VREF - P1.5      |
| MOSI          | P2.02 - Connector P2 Pin 5    | MOSI_VREF - P1.4      |
| SCK           | P2.01 - Connector P2 Pin 4    | SCK_VREF - P1.6       |
| 3.3V          | VDD:IO                        | VREF - P1.8           |
| GND           | GND                           | GND - P3.7            |
| 5V            | P5V0                          | 5V - P3.5             |

<img src="pictures/rab3_connections.png" style="zoom:100%;" />

<img src="pictures/nrf54l15dk_connections_1.png" style="zoom:100%;" />

<img src="pictures/nrf54l15dk_connections_2.png" style="zoom:100%;" />

## Board configuration

<img src="pictures/nrf54l15dk_board_configuration.png" style="zoom:100%;" />

Use VCOM1 to see the output printed by the firmware on terminal.