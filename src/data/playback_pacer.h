#ifndef PLAYBACK_PACER_H_
#define PLAYBACK_PACER_H_

#include <chrono>

namespace Feyman_lio {

class PlaybackPacer {
public:
    using Clock = std::chrono::steady_clock;

    explicit PlaybackPacer(double rate_multiplier)
        : rate_multiplier_(rate_multiplier > 0.0 ? rate_multiplier : 1.0) {}

    void start(double first_timestamp, Clock::time_point start_wall)
    {
        first_timestamp_ = first_timestamp;
        start_wall_ = start_wall;
        pause_started_ = Clock::time_point{};
        started_ = true;
        paused_ = false;
    }

    void pause(Clock::time_point now)
    {
        if (!started_ || paused_) {
            return;
        }
        pause_started_ = now;
        paused_ = true;
    }

    void resume(Clock::time_point now)
    {
        if (!started_ || !paused_) {
            return;
        }
        start_wall_ += now - pause_started_;
        pause_started_ = Clock::time_point{};
        paused_ = false;
    }

    Clock::time_point targetTime(double timestamp) const
    {
        const double elapsed_seconds = (timestamp - first_timestamp_) / rate_multiplier_;
        return start_wall_ + std::chrono::duration_cast<Clock::duration>(
                                 std::chrono::duration<double>(elapsed_seconds));
    }

private:
    double first_timestamp_ = 0.0;
    double rate_multiplier_ = 1.0;
    Clock::time_point start_wall_{};
    Clock::time_point pause_started_{};
    bool started_ = false;
    bool paused_ = false;
};

}  // namespace Feyman_lio

#endif  // PLAYBACK_PACER_H_
