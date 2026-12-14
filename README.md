# NRF54LM20-DK / RAB3-Radar

This project enables to demonstrate how to use a BGT60TR13C radar sensor from Infineon with a nRF54LM20-DK from Nordic.

## Required hardware

- [nRF54LM20-DK](https://www.rutronik24.fr/produit/nordic/nrf54lm20dk/30901665.html)
- [RAB3-Radar](https://www.rutronik24.fr/produit/rutronik/rab3radar/23169671.html)
- RAB_nRF54 Adapter board

This example is also available for nRF54L15-DK. See this [page](README_nrf54l15dk.md)


<img src="pictures/hardware.png" style="zoom:100%;" />

<span style="color:red">
Use this orientation (USB connectors facing top) to get correct angle estimation.
</span>

## How to use this project

You need Visual Studio Code with nRF Connect plug-in installed.

- Clone the project
- Open the directory in Visual Studio Code
- Click on the nRF Connect plug-in icon in Visual Studio Code

<img src="pictures/nrf_connect.png" style="zoom:100%;" />

- Make sure you are using **SDK v3.3.0** and **Toolchain v3.3.0**.
- Enter the needed information and click on "Generate and Build"

<img src="pictures/build_configuration.png" style="zoom:100%;" />

- Click on Flash
- Open VCOM1 and you should see something in the Terminal

</br></br>

You will also need to change the configuration of the board using "nRF Connect for Desktop" (use the internal tool "Board Configurator").

Make sure the parameters marked in red are correctly set:

<img src="pictures/board_configuration.png" style="zoom:100%;" />

## Some screenshots from the iOS and Android App
<img src="pictures/radar_values.jpg" style="zoom:100%;" />
<img src="pictures/android_app.png" style="zoom:24%;" />

## Legal Disclaimer

The evaluation board including the software is for testing purposes only and, because it has limited functions and limited resilience, is not suitable for permanent use under real conditions. If the evaluation board is nevertheless used under real conditions, this is done at one’s responsibility; any liability of Rutronik is insofar excluded. 

<img src="pictures/rutronik.png" style="zoom:50%;" />