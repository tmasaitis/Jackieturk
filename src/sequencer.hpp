#ifndef SEQUENCER
#define SEQUENCER


#include <cstddef>
#include <array>
#include "edge.hpp"
#include <functional>


double linIntNorm(double x, double lower, double upper) {
  if(x <= lower)
    return 0;
  else if(x >= upper)
    return 1;

  return (x - lower) / (upper - lower);
}




class Sequencer
{

  Edge triggerEdge;
  bool triggered = false;

  long time = 0;
  long startTime = 0;
  std::size_t stage = 0;

  std::size_t nStages = 0;  
  double * stageTimes = nullptr;
  std::function< void(long) > * stageFuncs = nullptr;
  




public:
  Sequencer(std::size_t stages, double * stageTimes, std::function< void(long) > * stageFuncs):
    nStages{stages},
    stageTimes{stageTimes},
    stageFuncs{stageFuncs} {}




  void trigger(bool active) {
    triggerEdge.step(active);

    if(triggerEdge.rising())
    {
      triggered = true;
      startTime = vex::timer::system();
    }
  }




  void step()
  {
    if(triggered)
    {
      time = vex::timer::system();
      long elapsed = time - startTime;

      
      if(stage < nStages - 1 && elapsed > stageTimes[stage])
        stage++;
      else if(stage == nStages -1)
        triggered = false;
      stageFuncs[stage](elapsed);


    }
  }
};


#endif