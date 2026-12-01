#ifndef GEOMETRY
#define GEOMETRY

#define PI 3.14159265358979323846

double square(double x) //This is sad
{
  return x * x;
}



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


struct Gaussian {
  double m = 0;
  double s2 = 0;

  Gaussian() = default;
  Gaussian(double m, double s2) : m{m}, s2{s2} {}

  Gaussian operator+(const Gaussian& other) const {
    return Gaussian{m + other.m, s2 + other.s2};
  }

  Gaussian operator-(const Gaussian& other) const {
    return Gaussian{m - other.m, s2 + other.s2};
  }

  Gaussian operator*(const Gaussian& other) const { //Approximation
    return Gaussian{m * other.m, square(m) * other.s2 + square(other.m) * s2}; 
  }

  Gaussian operator*(const double& other) const { //Approximation
    return Gaussian{m * other, s2 * square(other)}; 
  }

};


struct PhysicsState {
  Gaussian x = Gaussian{0, 1};
  Gaussian y{0, 1};
  Gaussian heading{0, 1};

  Gaussian dx{0, 1};
  Gaussian dy{0, 1};
  //Gaussian locDx{0, 1};
  //Gaussian locDy{0, 1};
  Gaussian dHeading{0, 1};

  //Gaussian d2x = 0;
  //Gaussian d2y = 0;
  //Gaussian locD2x = 0;
  //Gaussian locD2y = 0;
  //Gaussian d2Heading = 0;

  PhysicsState() = default;
  PhysicsState(Gaussian x,
    Gaussian y,
    Gaussian heading,
    Gaussian dx,
    Gaussian dy,
    Gaussian dHeading):
    x(x), y(y),
    heading(heading),
    dx(dx), dy(dy),
    dHeading(dHeading) {}

};




double distance2(const Vec2 &a, const Vec2 &b) {
  return (a - b).length();
}
struct Position {
  double x;
  double y;
  double heading;
};

struct GaussianPosition {

  Gaussian x{0, 1};
  Gaussian y{0, 1};
  Gaussian heading{0, 1};

  GaussianPosition() = default;
  GaussianPosition(Gaussian x, Gaussian y, Gaussian heading):
  x(x), y(y), heading(heading) {}
};

Gaussian normProduct(Gaussian dist1, Gaussian dist2)
{
  double mean = (dist1.m / dist1.s2 + dist2.m / dist2.s2) / (1 / dist1.s2 + 1 / dist2.s2);
  double variance = dist1.s2 * dist2.s2 / (dist1.s2 + dist2.s2);
  return Gaussian{mean, variance};
}

#endif