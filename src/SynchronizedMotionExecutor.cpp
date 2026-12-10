
#include "SynchronizedMotionExecutor.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <utility>

namespace
{
    // Początkowy, zachowawczy limit:
    // maksymalnie 10 000 kroków/s na silnik.
    constexpr uint32_t MIN_STEP_PERIOD_US = 100;

    bool timeReached(uint32_t now, uint32_t deadline)
    {
        return static_cast<int32_t>(
            now - deadline
        ) >= 0;
    }
}

// --------------------------------------------------
// Konstruktor
// --------------------------------------------------

SynchronizedMotionExecutor::SynchronizedMotionExecutor(
    MotorDriver& motor1,
    MotorDriver& motor2
)
    : motor1_(motor1),
      motor2_(motor2)
{
}

// --------------------------------------------------
// START
// --------------------------------------------------

void SynchronizedMotionExecutor::start(
    std::vector<int>&& trajectory1,
    std::vector<int>&& trajectory2,
    double timeStep
)
{
    if (active_)
    {
        Serial.println("ERR SYNC already active");
        return;
    }

    if (
        trajectory1.empty() ||
        trajectory1.size() != trajectory2.size() ||
        !std::isfinite(timeStep)
    )
    {
        Serial.println("ERR SYNC invalid trajectory");
        return;
    }

    double durationUs = timeStep * 1000000.0;

    if (
        durationUs < 1.0 ||
        durationUs > 2147483647.0
    )
    {
        Serial.println("ERR SYNC invalid time step");
        return;
    }

    if (
        !motor1_.isEnabled() ||
        !motor2_.isEnabled()
    )
    {
        Serial.println("ERR SYNC motors disabled");
        return;
    }

    trajectory1_ = std::move(trajectory1);
    trajectory2_ = std::move(trajectory2);

    intervalDurationUs_ =
        static_cast<uint32_t>(durationUs);

    currentInterval_ = 0;
    active_ = true;

    loadNextInterval();
}

// --------------------------------------------------
// STOP
// --------------------------------------------------

void SynchronizedMotionExecutor::stop()
{
    active_ = false;

    trajectory1_.clear();
    trajectory2_.clear();

    currentInterval_ = 0;

    stepsRemaining1_ = 0;
    stepsRemaining2_ = 0;

    stepPeriod1Us_ = 0;
    stepPeriod2Us_ = 0;
}

// --------------------------------------------------
// Przygotowanie wspólnego przedziału
// --------------------------------------------------

void SynchronizedMotionExecutor::loadNextInterval()
{
    if (currentInterval_ >= trajectory1_.size())
    {
        stop();
        return;
    }

    int steps1 = trajectory1_[currentInterval_];
    int steps2 = trajectory2_[currentInterval_];

    stepsRemaining1_ =
        static_cast<uint32_t>(std::abs(steps1));

    stepsRemaining2_ =
        static_cast<uint32_t>(std::abs(steps2));

    // Ustawienie kierunków
    if (steps1 != 0)
    {
        bool direction = steps1 < 0;

        if (motor1_.getDirection() != direction)
        {
            motor1_.setDirection(direction);
        }
    }

    if (steps2 != 0)
    {
        bool direction = steps2 < 0;

        if (motor2_.getDirection() != direction)
        {
            motor2_.setDirection(direction);
        }
    }

    // W razie zbyt dużej liczby kroków
    // wydłużamy wspólny czas przedziału.
    uint64_t required1 =
        static_cast<uint64_t>(stepsRemaining1_) *
        MIN_STEP_PERIOD_US;

    uint64_t required2 =
        static_cast<uint64_t>(stepsRemaining2_) *
        MIN_STEP_PERIOD_US;

    uint64_t duration = std::max(
        static_cast<uint64_t>(intervalDurationUs_),
        std::max(required1, required2)
    );

    if (duration > 2147483647ULL)
    {
        Serial.println("ERR SYNC interval too long");
        stop();
        return;
    }

    uint32_t actualDurationUs =
        static_cast<uint32_t>(duration);

    // Wspólny początek i koniec przedziału
    uint32_t startUs = micros();

    nextIntervalTimeUs_ =
        startUs + actualDurationUs;

    // Silnik 1 - własny okres kroków
    if (stepsRemaining1_ > 0)
    {
        stepPeriod1Us_ =
            actualDurationUs / stepsRemaining1_;

        nextStepTime1Us_ =
            startUs + stepPeriod1Us_;
    }
    else
    {
        stepPeriod1Us_ = 0;
        nextStepTime1Us_ = 0;
    }

    // Silnik 2 - własny okres kroków
    if (stepsRemaining2_ > 0)
    {
        stepPeriod2Us_ =
            actualDurationUs / stepsRemaining2_;

        nextStepTime2Us_ =
            startUs + stepPeriod2Us_;
    }
    else
    {
        stepPeriod2Us_ = 0;
        nextStepTime2Us_ = 0;
    }

    currentInterval_++;
}

// --------------------------------------------------
// Generowanie kroków obu silników
// --------------------------------------------------



void SynchronizedMotionExecutor::generateSteps(
    uint32_t nowUs
)
{
    // ----------------------------------------
    // Silnik 1
    // ----------------------------------------

    if (
        stepsRemaining1_ > 0 &&
        timeReached(nowUs, nextStepTime1Us_)
    )
    {
        motor1_.step();

        stepsRemaining1_--;

        if (stepsRemaining1_ > 0)
        {
            nextStepTime1Us_ += stepPeriod1Us_;
        }
    }

    // ----------------------------------------
    // Silnik 2
    // ----------------------------------------

    if (
        stepsRemaining2_ > 0 &&
        timeReached(nowUs, nextStepTime2Us_)
    )
    {
        motor2_.step();

        stepsRemaining2_--;

        if (stepsRemaining2_ > 0)
        {
            nextStepTime2Us_ += stepPeriod2Us_;
        }
    }
}

// --------------------------------------------------
// UPDATE
// --------------------------------------------------

void SynchronizedMotionExecutor::update()
{
    if (!active_)
    {
        return;
    }

    if (
        !motor1_.isEnabled() ||
        !motor2_.isEnabled()
    )
    {
        stop();
        return;
    }

    uint32_t nowUs = micros();

    generateSteps(nowUs);

    // Oba silniki muszą ukończyć przedział
    if (
        stepsRemaining1_ > 0 ||
        stepsRemaining2_ > 0
    )
    {
        return;
    }

    // Czekamy na koniec wspólnego przedziału
    nowUs = micros();

    if (!timeReached(nowUs, nextIntervalTimeUs_))
    {
        return;
    }

    // Koniec trajektorii
    if (currentInterval_ >= trajectory1_.size())
    {
        stop();
        return;
    }

    // Rozpoczęcie kolejnego przedziału
    loadNextInterval();
}
