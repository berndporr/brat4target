#pragma once
#include <vector>
#include "robot.h"
#include "targettracker.h"

class ICO_tracker : public TargetTrackerInterface
{

  public:
    ICO_tracker (const int _numNeurons, const float _learningRate);
    void onTargetDetected (float phi) override;
    void onGyroTurn (float dphi) override;
    void onLIDARworld (const std::shared_ptr<b2World> world, const Robot &robot) override {};

  private:
    int numNeurons{};
    float learningRate{};
    std::vector<float> w{};
    std::vector<float> x{};
    std::vector<float> accInputs{};
    void setDphi (const float dphi);
    void accumulateDPhi ();
    void learningStep (const float phi);
    void setTargetAngle (const float phi);
};
