#pragma once

#include <stdint.h>

// Overflow-safe microsecond periodic scheduler with:
// 1. Clean first-frame initialization (no abnormally short first interval).
// 2. Anti-burst missed-deadline recovery (re-anchors phase instead of bursting).
class PeriodicScheduler {
   public:
    void start(uint32_t nowUs, uint32_t periodUs, bool fireImmediately = false) {
        periodUs_ = (periodUs > 0) ? periodUs : 1;
        started_ = true;
        missedDeadlines_ = 0;
        hasLastFire_ = false;
        lastFireUs_ = nowUs;
        nextDueUs_ = fireImmediately ? nowUs : (nowUs + periodUs_);
    }

    void reset() {
        started_ = false;
        hasLastFire_ = false;
        missedDeadlines_ = 0;
    }

    bool isStarted() const { return started_; }
    uint32_t periodUs() const { return periodUs_; }
    uint32_t missedDeadlines() const { return missedDeadlines_; }

    // Signed remaining time until next due tick (<= 0 means due now).
    int32_t remainingUs(uint32_t nowUs) const {
        if (!started_) return 0;
        return static_cast<int32_t>(nextDueUs_ - nowUs);
    }

    // Returns true if a periodic tick should execute at nowUs.
    // On firing, optionally outputs the actual interval since the previous fire
    // (0 on the very first fire when hasLastFire_ was false).
    bool poll(uint32_t nowUs, uint32_t* actualIntervalUsOut = nullptr, bool* hasIntervalOut = nullptr) {
        if (!started_) {
            return false;
        }
        if (static_cast<int32_t>(nowUs - nextDueUs_) < 0) {
            return false;
        }

        const bool isFirstFire = !hasLastFire_;
        if (!isFirstFire) {
            if (actualIntervalUsOut) *actualIntervalUsOut = nowUs - lastFireUs_;
            if (hasIntervalOut) *hasIntervalOut = true;
        } else {
            if (actualIntervalUsOut) *actualIntervalUsOut = 0;
            if (hasIntervalOut) *hasIntervalOut = false;
        }
        lastFireUs_ = nowUs;
        hasLastFire_ = true;

        // First fire always anchors phase cleanly from actual execution time so
        // frame 1 is guaranteed to be a full periodUs_ after frame 0.
        if (isFirstFire) {
            nextDueUs_ = nowUs + periodUs_;
            return true;
        }

        // Advance phase-locked deadline by one period.
        uint32_t candidate = nextDueUs_ + periodUs_;

        // Anti-burst guard: if we fell behind by >= 1 full period, do NOT burst
        // catch-up frames; count the missed deadline(s) and re-anchor cleanly.
        if (static_cast<int32_t>(nowUs - candidate) >= 0) {
            const uint32_t lateness = nowUs - nextDueUs_;
            missedDeadlines_ += (lateness / periodUs_);
            nextDueUs_ = nowUs + periodUs_;
        } else {
            nextDueUs_ = candidate;
        }

        return true;
    }

   private:
    uint32_t periodUs_ = 20000;
    uint32_t nextDueUs_ = 0;
    uint32_t lastFireUs_ = 0;
    uint32_t missedDeadlines_ = 0;
    bool started_ = false;
    bool hasLastFire_ = false;
};
