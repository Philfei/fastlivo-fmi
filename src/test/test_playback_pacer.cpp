#include "data/playback_pacer.h"

#include <chrono>
#include <iostream>
#include <string>

namespace {

bool expect(bool condition, const std::string& message)
{
    if (condition) {
        return true;
    }

    std::cerr << "test_playback_pacer failed: " << message << std::endl;
    return false;
}

}  // namespace

int main()
{
    using Clock = Feyman_lio::PlaybackPacer::Clock;

    Feyman_lio::PlaybackPacer pacer(2.0);
    const auto wall0 = Clock::time_point(std::chrono::seconds(100));
    pacer.start(10.0, wall0);

    const auto initial_target = pacer.targetTime(14.0);
    const auto expected_initial = wall0 + std::chrono::seconds(2);
    if (!expect(initial_target == expected_initial, "initial target time should honor playback rate")) {
        return 1;
    }

    const auto pause_time = wall0 + std::chrono::seconds(3);
    pacer.pause(pause_time);
    const auto resume_time = pause_time + std::chrono::seconds(5);
    pacer.resume(resume_time);

    const auto resumed_target = pacer.targetTime(14.0);
    const auto expected_resumed = expected_initial + std::chrono::seconds(5);
    if (!expect(resumed_target == expected_resumed, "resume should shift target time by paused duration")) {
        return 1;
    }

    pacer.pause(resume_time + std::chrono::seconds(1));
    pacer.resume(resume_time + std::chrono::seconds(3));
    const auto shifted_twice = pacer.targetTime(18.0);
    const auto expected_twice = wall0 + std::chrono::seconds(4) + std::chrono::seconds(7);
    if (!expect(shifted_twice == expected_twice, "multiple pauses should accumulate into the schedule")) {
        return 1;
    }

    return 0;
}
