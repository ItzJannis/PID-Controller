// -------------------------------------------------------------------
// -------------------------------------------------------------------
/**
*      PID CONTROLLER DECLARATION
*     
*      Date: 23. July 2023
*       
*      Users Guide:
*         1.) this PID controller expects to be used 
*             (e.g. compute() called) 
*             inside a loop with an approximately constant time
*             A loop run without the PID controller been used or 
*             used multiple times might ruin the state of the controller
*             Use setState() to shut in on, off or pause it
*         2.) if you don't know what a transfer function is or 
*             how to use function pointers don't use 
*             setTransferFunction 
*             and use getRawOutput instead of getTransferedFunction
*/
// -------------------------------------------------------------------
// -------------------------------------------------------------------
#ifndef PID_H
#define PID_H
// -------------------------------------------------------------------
/*
*   INCLUDES / DEPENDENCIES
*/
// -------------------------------------------------------------------
#include <elapsedMillis.h>
#include "CoRoSoN_Util.h"
// -------------------------------------------------------------------
/*
*   DECLARATIONS
*/
// -------------------------------------------------------------------
/*
*   Setting enums
*/
enum PID_STATE : int { OFF = 0, PAUSE, ON }; 
// PAUSE holds integral, OFF resets integral to 0
enum PID_DIRECTION : int { DIRECT = 0, REVERSE }; 
// DIRECT = higher output -> next input will be higher, REVERSE = higher output -> next input will be lower
/*
*   PID
*/
class PID {
  public:
    /*
    *   PUBLIC FUNCTIONS
    */
    /************************************************************
    *
    *   PID
    *
    *   Contructor
    *
    ************************************************************/
    PID();
    /************************************************************
    *
    *   setSetpoint
    *
    *   sets the desired output value to setpoint
    *
    ************************************************************/
    ERRORS setSetpoint(const double& setpoint);
    /************************************************************
    *
    *   setTunings
    *
    *   sets the coefficients for P, I and D terms
    *   to the passed values
    *   kp = proportionality factor
    *   ki = intergal factor (accelerates)
    *   kp = derivative factor (decelerates)
    *
    ************************************************************/
    ERRORS setTunings(const double& kp, const double& ki, const double& kd);
    /************************************************************
    *
    *   setInterval
    *
    *   sets the time interval for the I and D term to millis
    *
    ************************************************************/
    ERRORS setInterval(const int& millis);
    /************************************************************
    *
    *   setOutputLimits
    *
    *   sets the output limits to minOut and maxOut
    *
    ************************************************************/
    ERRORS setOutputLimits(const double& minOut, const double& maxOut);
    /************************************************************
    *
    *   setState
    *
    *   sets the state to state
    *
    ************************************************************/
    ERRORS setState(const PID_STATE& state);
    /************************************************************
    *
    *   setDirection
    *
    *   sets the direction to direction
    *
    ************************************************************/
    ERRORS setDirection(const PID_DIRECTION& direction);
    /************************************************************
    *
    *   setTransferFunction
    *
    *   sets the transfer function to functionPtr
    *
    ************************************************************/
    ERRORS setTransferFunction(double(*functionPtr)(const double& d));
    /************************************************************
    *
    *   compute
    *
    *   computes the next output
    *
    ************************************************************/
    ERRORS compute(const double& input);
    /************************************************************
    *
    *   getRawOutput
    *
    *   returns the current raw output
    *
    ************************************************************/
    double getRawOutput() const;
    /************************************************************
    *
    *   getTransferedOutput
    *
    *   returns the current raw output fed through the set 
    *   transfer function
    *
    ************************************************************/
    double getTransferedOutput() const;
    /************************************************************
    *
    *   debugPrint
    *
    *   makes a debug print in the serial monitor
    *   IMPORTANT
    *     make sure the serial monitor is started properly
    *
    ************************************************************/
    void debugPrint(const String& name) const;
  /*
  *  PRIVATE IMPLEMENTATIONS
  */
  private:
    double _setpoint;                  // desired value
    double _Kp, _Ki, _Kd;              // weights for the P, I and D terms in the final PID addition  
    double _pTerm, _iTerm, _dTerm;     
    double _lastError; 
    double _minOutput, _maxOutput;
    unsigned int _interval;   // length of the interval between compute calls
                              // [computationInterval] = millis
    elapsedMillis    _dt;        // change in time since the last compute call
    PID_STATE     _state;     // regulator should be on, off or pause
    PID_DIRECTION _direction; // regulator should be in direct or reverse direction
    double           _output;
    double(*_transferFunctionPtr)(const double& d); // pointer to the function that does the conversion from the pid output to the actual regulative value
    // can be as easy as just passing the output through or just mapping it from a range in [-100;100] to [-1;1] but could also be very heavy math
};
#endif // PID_H
