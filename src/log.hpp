#ifndef LOG
#define LOG

#include "vex.h"


void logBrain(vex::brain Brain, double x, short line)
{
    Brain.Screen.clearLine(line);
    Brain.Screen.setCursor(1, line);
    Brain.Screen.print( "%lf", x);
}
#endif