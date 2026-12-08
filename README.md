# High altitude compensator for a truma diesel heater

A truma diesel heater (the previous model with the square cowl) can only work up to 1500m of altitude, 
because, due to the reduction of oxygen in the atmosphere, it cannot burn completely the fuel, leaving
residues that eventually could lead to a failure of the burner.

The solution is to reduce the amount of fuel at high altitudes, the problem is how to achieve that. 

The fuel pump is a dosimetric pump: it's actually a solenoid that every time it's triggered it pumps a fixed amount
of fuel. To control the amount of fuel the heater changes the frequency of 12v pulses sent to the pump.

The "solution" proposed by Truma (or should I say ACME of Wyle E. Coyote fame?) is to put a second pump, 
with a lower flow rate, in parallel to the standard one and to manually switch on either one or the other.

This ~~botch job~~ kit (consisting of a pump, a couple meters of plastic tubing, two plastic Y fittings, a switch and a wiring harness) costs
[more than 600€](https://www.grossostore.eu/product/altitude-set-for-combi-d/) and the installation, if made by a professional, will cost about half that.

The new model of the heater (with the round cowl), instead of the Wyle E. Coyote solution, has a barometric sensor so it
can reduce the frequency of the pulses depending on the altitude.

This is what an old [espar/eberspacher high altitude kit](https://www.yumpu.com/en/document/view/19513829/high-altitude-compensator-05-2009pdf-espar-of-michigan) did: it intercepted the 12V for the pump coming 
from the heater and sent the pulses to the pump with a different frequency depending on the altitude.

This repository tries to do the same, using a bmp280 barometric sensor to read the altitude.

**WORK IN PROGRESS**

## Board support

The dual-core ESP32 devkit is the recommended target with WiFi/MQTT: the
compensator task is pinned to `ARDUINO_RUNNING_CORE` (core 1) while the WiFi
task runs on core 0, so scans and reconnects cannot delay the burst schedule.

The single-core ESP32-C3 is a test platform. Its high-priority WiFi task can
starve the compensator during scans and connection attempts, delaying or
stretching output bursts, so the radio is off unless `WIFI_STRAP_PIN` (GPIO4 by
default) is strapped to ground. WiFi, MQTT and OTA are always compiled in and
are started or stopped whenever the strap changes, even while the board runs; a
switch is fine, a change is acted on after two equal readings about a second
apart, and with the strap open the build is the timing-clean standalone one.
Switching the radio off can pause the main loop for a few seconds while the
broker client is torn down, but the burst timing runs in its own task and is
unaffected. Its USB Serial/JTAG reports whether a host is attached, so debug
output turns on when a computer is plugged in and off when it is unplugged;
`trumacomp/set/debug` still applies while the cable stays connected.

## Serial console

The serial port accepts the same commands as the `trumacomp/set/` mqtt topics,
one per line: `compensation 12.5`, `testpulse 500`, `debug 1`, ... `help` lists
them. Lines are handled within a second. This makes the C3 usable standalone:
plug in a computer, open the monitor and type the commands there.

