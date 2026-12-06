#pragma once

#include <chrono>

namespace pid_regulator
{

class PIDRegulator
{
public:
  PIDRegulator(float t, float k, float ti, float td);
  float getK() const;
  float getTi() const;
  float getTd() const;
  void setK(float newK);
  void setTi(float newTi);
  void setTd(float newTd);
  void setN(float newN);
  float getN() const;
  float pid(float y, float y_zad);
  float pid_aw(float y, float y_zad, float Tv, float max);
  void clear();

private:
  float K;
  float Ti;
  float Td;
  float T;
  // Derivative-term filter: D(s) = K*Td*s/(1 + s*Tf), Tf = Td/N.
  // N <= 0 disables the filter and restores the original behaviour.
  float N = 10.0f;
  float e_past = 0.0f;
  float u_past = 0.0f;
  float ud_past = 0.0f;
  float calcUdUp(float e);   // no longer const: updates the filter state ud_past
};

}  // namespace pid_regulator
