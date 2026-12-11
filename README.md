main.c can be found in src

https://youtu.be/QAzuZpaKClg?si=lN5yq_2jfEYUNfiA

Using an ATmega328p(Arduino Uno), coded in register-adjacent C code, to create a laser turret capable of two-axis movement. 
The turret has three modes of control:
•	Manual, by manipulating two potentiometers and a firing button
•	Serial manual, by communicating through a serial monitor to manipulate all functions.
•	Auto mode, panning it measures range with a HC-SR04 ultrasonic distance sensor, it locks on anything closer than 50cm and then fires.
A 16x2 LCD screens displays the mode, any status updates, score, and range depending on the given moment.
