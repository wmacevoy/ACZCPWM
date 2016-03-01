# ACZCPWM
Arduino class to drive an alternating current zero-cross sensing solid state relay using standard or dithered PWM

A zero-cross sensing solid state relay is useful for driving resistive and/or capacitive loads [1] [2].  There are three main styles of controlling a circuit driven by an AC power source

1. Random.  The device is switched on and off independent of the phase of the driving current.  This can lead to high in-rush currents and a noisy load.

2. Chop/Dimmer. The device is powered on a fixed time after the hot line crosses the zero, and then turned off when zero is crossed again.  This is how household dimmer switches behave.  The chop leads to high inrush currents and a noisy load.

3. Zero cross. The device is only switched on or off when the hot line voltage crosses the ground line (120 times per second on 60 Hz AC).

The device [3] is a typical low-cost ZC-SSR.  Driven by a dimmer (pot), it behaves like a chop/dimmer driver, but from a microcontroller, only the zero-cross behavior is easy to control.



[1] http://www.crydom.com/en/tech/newsletters/solid%20statements%20-%20ssrs%20switching%20types.pdf

[2] http://www.te.com/commerce/DocumentDelivery/DDEController?Action=srchrtrv&DocNm=13C3206_AppNote&DocType=CS&DocLang=EN

[3] https://www.sparkfun.com/products/13015
