This is a project in progress!

Read the Wiki to learn more.

This is a thermostat designed for diesel heaters equipped with a 433 MHz key fob-style remote control. The thermostat controls the diesel heater by replicating the signals transmitted by the original remote control.

Throughout this documentation, the term “thermostat” refers to the programmed functionality, while the physical device is referred to as the “controller”.

The controller is based on an ESP32 DevKit C board and is equipped with an AHT30 temperature and humidity sensor, a 433 MHz transmitter and receiver, and a DS3231 real-time clock (RTC) with a backup battery. The real-time clock can be synchronized using NTP (Network Time Protocol).

The controller also features a small OLED screen for monitoring the temperature, two LED indicators, and five physical buttons for operating and adjusting the thermostat.

The primary interface for monitoring, controlling, and configuring the thermostat is a web interface accessible either through the controller’s own Wi-Fi access point or through your local Wi-Fi network.

On initial startup, the controller creates its own Wi-Fi access point. You must connect your phone or another device to this access point to configure the controller’s connection to your local network.

Briefly pressing button number 5, typically the center button, will display the network name, password, and IP address on the OLED screen.

The operating principle of the thermostat is relatively simple. Set your desired temperature and allowable temperature swing in either Celsius or Fahrenheit, and then activate the thermostat. The thermostat will automatically start and stop the heater as needed to maintain the desired temperature.

You can adjust the temperature and allowed temperature swing at any time, but adjustments made while the thermostat is active are temporary and not stored as default setting.
