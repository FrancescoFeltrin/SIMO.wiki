## Welcome to the **S**ingle (control) **I**nput **M**ultiple **O**uput Wiki 
As in, I have only one actuator (e.g. a DC motor) and I am measuring the multiple outputs it produces (such as RPM, drawn current, temperature etc) to control it.  
Please don't steal this, it's for my PhD work. 

## What it is and what it does
It is a software that makes it easier to implement control law theory (feedback, PID, optimal control, kalman filter etc) on micro controller . Although it is tested on Arduino it, it can be easily ported to other platforms. 

## What do I need to know to use it?
It is written in *vanilla* C++, so you only need basic understanding of Object Oriented programming. The classes and variables are named to be intuitive for the control engineer, so general familiarity with concept from control theory would be very helpful. 

## How it works? (in brief)
The code is structured around 3 classes; sensors, actuators and SIMO.
* The sensor class contains all the methods needed to use a type of sensor. For example, which pin to read, how to convert the digital readout into a the actual measure in Amp, V, mm etc.
* The actuator class contains the methods to control a single input actuator. For example, the formula to convert the wanted output into PWM, how to initialize the actuator, or what constitutes a *safe stop*.
* The Simo class uses the sensors and the actuator attached to it to reach a desired state. You will have complete freedom over the implementation of the state, state equation, control law etc. What Simo provides are the common (and bit boring) details such as *read all sensors at the same time*, error propagation in the measurements, timestamps, memory handling etc.

## First implementation guide
