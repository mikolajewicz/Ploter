
#pragma once

#include <Arduino.h>
#include <vector>
#include <cstdint>

#include "MotorDriver.hpp"

class SynchronizedMotionExecutor
{
public:
    SynchronizedMotionExecutor(
        MotorDriver& motor1,
        MotorDriver& motor2
    );

    void start(
        std::vector<int>&& trajectory1,
        std::vector<int>&& trajectory2,
        double timeStep
    );

    void update();
    void stop();

    bool isActive() const
    {
        return active_;
    }

private:
    // Silniki
    MotorDriver& motor1_;
    MotorDriver& motor2_;

    // Trajektorie
    std::vector<int> trajectory1_;
    std::vector<int> trajectory2_;

    size_t currentInterval_ = 0;

    // Wspólny czas przedziału
    uint32_t intervalDurationUs_ = 0;
    uint32_t nextIntervalTimeUs_ = 0;

    // Osobne okresy i terminy impulsów
    uint32_t stepPeriod1Us_ = 0;
    uint32_t stepPeriod2Us_ = 0;

    uint32_t nextStepTime1Us_ = 0;
    uint32_t nextStepTime2Us_ = 0;

    // Pozostałe kroki
    uint32_t stepsRemaining1_ = 0;
    uint32_t stepsRemaining2_ = 0;

    bool active_ = false;

    void loadNextInterval();
    void generateSteps(uint32_t nowUs);
};
