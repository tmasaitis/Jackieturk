#ifndef RECKONINGENGINE
#define RECKONINGENGINE

#include <cmath>


struct Vec2 {
    double x = 0.0;
    double y = 0.0;


    Vec2 operator+(const Vec2& other) const {
        return {x + other.x, y + other.y};
    }


    Vec2 operator-(const Vec2& other) const {
        return {x - other.x, y - other.y};
    }


    Vec2 operator*(double scalar) const {
        return {x * scalar, y * scalar};
    }


    double length() const {
        return std::hypot(x, y);
    }

    double heading() const {
      return std::atan2(x, y) / std::numbers::pi * 180; //CHECK FOR CORRECT SIGN
    }
    
};

double distance2(const Vec2 &a, const Vec2 &b) {
  return (a - b).length();
}


class ReckoningEngine {
  
public:


  Vec2 getPosition()
  {
    return Vec2(0, 0); //PLACEHOLDER
  }


  double getHeading()
  {
    return 0; //PLACEHOLDER
  }


  void update(long elapsedTime); //PLACEHOLDER
};




#endif