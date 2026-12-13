#ifndef PERIODIC_TIMER_H
#define PERIODIC_TIMER_H

#include <stdint.h>

// Fixed-rate timer without drift.
// Advances by whole periods, and re-syncs to "now" if the caller falls behind.
class PeriodicTimer {
public:
    explicit PeriodicTimer(uint32_t periodMs) : period_(periodMs) {}

    // Returns true once per period. Fires on the first call unless restart() was called.
    bool due(uint32_t now) {
        if ((int32_t)(now - next_) < 0) return false;
        next_ += period_;
        if ((int32_t)(now - next_) >= 0) next_ = now + period_;
        return true;
    }

    // Makes the next tick due one full period from now.
    void restart(uint32_t now) { next_ = now + period_; }

    // Makes the next due() call fire, from "now" on.
    void expire(uint32_t now) { next_ = now; }

private:
    uint32_t period_;
    uint32_t next_ = 0;
};

#endif  // PERIODIC_TIMER_H
