## Welcome to the **S**ingle (control) **I**nput **M**ultiple **O**uput Wiki 
As in, I have a Single actuator (e.g. a DC motor) and I am measuring the Multiple Outputs it produces (such as RPM, drawn current, temperature etc) in order to control it.  
Please don't steal this, it's for my PhD work. 

## What it is and what it does
It is a software that makes it easier to implement control law theory (feedback, PID, optimal control, Kalman filter etc) on micro controller. Although it is tested on Arduino it, it can be easily ported to other platforms. 

## What do I need to know to use it?
It is written in *vanilla* C++, so you only need basic understanding of Object Oriented programming. The names of variables and methods should be intuitive for the control engineer, so general familiarity with concept from control theory would be very helpful. 

## How does it work? (in brief)
The code is structured around 3 classes; Sensors, Actuators and Simo.
* The Sensor class contains the methods needed to use a specific sensor. For example, which pin to read, how to convert the digital readout into an actual measure in Amp, V, mm, what is the error in that measure etc.
* The Actuator class contains the methods to control a single input actuator. For example, the maximum and minimum signals accepted as input command, an abstract interface to command it or a *safe stop* routine.
* The SimoN class uses the sensors and the actuator attached to it to reach a desired state. You will have complete freedom and responsibility over the choice of the state, implementation of the state equation, control law etc. What SimoN provides are the common (and bit boring) details. For example routines to *read all sensors at the same time*, error propagation in the measurements, timestamps, memory handling, fault detection, basic text interface from serial terminal etc.

## First implementation guide
An example of a standard use is the fine control the rpm of a motor, while monitoring current to prevent burn out. In this code (written in Arduino style), you set everything up and then control the RPM using the serial interface. It uses a generic class *MySimo* which is derived from Simo (and therefore inherits all the good bits ).
 
```c++
#include"MySimo.h" 

int pinRpmS          =   1;
int pinCurrent       =   2;
int pinBrushless     =   3;
int targetRPM        = 500;
float controlCommand =   0;

RpmS     rpmSensor(pinRpmS,"Sensor Rpm");         //derived from Sensor
CurrentS currentSensor(pinCurrent, "Sensor Amp"); //derived from Sensor
Esc      brushlessMotor(pinBrushless);            //derived from Actuator

MySimo myEngine();                                //derived from Simo

void setup{
   myEngine = MySimo(brushless,rpmSensor);
   myEngine.addSensor(currentSensor);
   myEngine.setTargetState(targetRPM);
   Serial.begin(9600);  
}

void loop(){
   if(Serial.available()>0){ //single value Dyn Char
      targetRPM = Serial.parseInt();
      myEngine.setTargetState(targetRPM);
      Serial.print("MySimo: recieved: ");
      Serial.println(targetRPM);
   }
   myEngine.getMeasuraments(); //reads all sensors and saves them in "currentmeasure"
   myEngine.estimateTrueState(); //updates the state of the system based on previous measurements
   controlCommand = myEngine.computeControlInput(); //input to reach "targetRPM" using current state
   myEngine.applyControlInput( controlCommand ); 
}

```

Ideally, you would only need to implement the control law, state equation and observer. To do so, you need to derive only the Simo class. However, typically you will need also to implement your sensors and your actuator. 

1. Sensor: derive your class from either DigitalS or AnalogS. You need to implement some methods. 
```c++
class MySensor: public AnalogS{ //or ":public DigitalS"
public:
  MySensor(int pin,string Id);
  // readRaw() is implemented in base class
  virtual data interpret(const data &) const;
  virtual int minValue() const;
  virtual int maxValue() const;
  virtual string unit() const;
  // id()  is implemented in base class
};
```
* `readRaw()` should be the quick way to read an input, so no interpretation of what "518 bit on pin 2" might mean. For analog and digital pin is already implemented (but you can overwrite it).
* `interpret()` translates the bit value to its meaning, like 518 bit -> 55°C. You need to implement it. 
* `minValue()` and `maxValue()` refer to the min and max interpreted value that you think are reasonable ( like -20°C + 120°C). These values are used as sanity check; if the reading from a sensor is outside its max min value, Simo will think that it is broken or defective and ignore it. 
 
2. Actuator: 

```c++
class MyActuator: public Actuator{
public:
  MyActuator();
  virtual void initialize();

  virtual void command(float); //from inputMin() to inputMax()
  virtual float inputMin() const;
  virtual float inputMax() const;
  virtual string commandUnit(); // for display purposes

  virtual void safeHold(); // in case of minor failure, this methods is called
  virtual void safeStop(); // in case of sever failure
};
```
* `initialize()` is called to bring the actuator online. 
*  `command()` is used order the actuator to do something. The assumption is that the output is increasing in the range inputMin, inputMax. For ex: `engineDC.command(100)` the motor to reach 100 rpm. 

3. Simo: You need to implement the following

```c++
class MySimo: public Simo{
public:
  MySimo(Actuator &, Sensor &);
  virtual float computeControlInput(const vector<data> & targetState) const;
  virtual vector<data> integrateStateEq(const vector<data>& state,const unsigned int & Dt_ms) const;  
  virtual vector<data> observeState(const vector<data> & state) const; //returns expected measurements
  virtual vector<data> stateObserver() const; //Do whatever you need to estimate the state from measurements
  virtual void checkForFailureSigns(const vector<data> & expectedMeasure);
  virtual bool functionalTest(); //return true if all is well
};
```
* `computeControlInput()` implement the contorl law to get closed to the targetState. Current state is provided by the function `MySimo.currentState()`, defined in base class. 
* `integrateStateEq()` open loop estimation of the state after `Dt_ms` milliseconds, assuming initial state = `state`
* `observeState()` using the provided state, returns the expected measurement vector.  
* `stateObserver()` opposite `observeState()`; from measurements it estimates the state of the system (like a Kalman filter)
* `checkForFailureSigns()` compares the measurements obtain from the sensors with the ones you expect to read. If there is a BIG difference, you can implement safe guards here. 
* `functionalTest()` implements a quick check to verify everything still works well. Is called after reboots etc

## Code Philosophy
The core attributes I use to write the code are the following: must be **general**, must be **reliable**, as **understandable** as possible, as efficient possible. **In this order of priority**. 

For a given problem, I try to figure out a general framing that does not assume any particular application (eg. works only for a servo motor as actuator, assumes linear control theory etc). This is because I can not think of all the special cases, and if possible I try not to re do work. Once I have decided the general framing on how to solve the problem, I will choose the implementation that has the best chance to work in all cases. Then I try to make as simple to understand as possible and finally, with the little freedom that remains, I will try to make it computationally efficient.  