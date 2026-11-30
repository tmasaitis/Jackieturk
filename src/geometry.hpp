#ifndef GEOMETRY
#define GEOMETRY

#define PI 3.14159265358979323846
double toSignedAngle(double angle)
{
  angle = std::fmod(angle, 360.0);
  if (angle > 180.0)
    return angle - 360.0;
  if (angle < -180.0)
    return angle + 360.0;
  return angle;
}
double toUnsignedAngle(double angle)
{
  angle = std::fmod(angle, 360);
  if(angle >= 0)
    return angle;
  return angle + 360;
}

double toRadian(double a)
{
  return a / 180 * PI;
}

double toDegree(double a)
{
  return a * 180 / PI;
}
struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    Vec2() = default;
    Vec2(double x_val, double y_val) : x(x_val), y(y_val) {}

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
      return std::atan2(x, y) / PI * 180; //CHECK FOR CORRECT SIGN
    }
    
};




struct PhysicsState {
  double x = 0;
  double y = 0;
  double heading = 0;

  double dx = 0;
  double dy = 0;
  double locDx = 0;
  double locDy = 0;
  double dHeading = 0;

  //double d2x = 0;
  //double d2y = 0;
  //double locD2x = 0;
  //double locD2y = 0;
  //double d2Heading = 0;
};




double distance2(const Vec2 &a, const Vec2 &b) {
  return (a - b).length();
}
struct Position {
  double x;
  double y;
  double heading;
};

#endif