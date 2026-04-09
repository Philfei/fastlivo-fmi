#include "web/web_server.h"

#include <iostream>
#include <string>

namespace {

bool expect(bool condition, const std::string& message)
{
    if (condition) {
        return true;
    }

    std::cerr << "test_web_playback_control failed: " << message << std::endl;
    return false;
}

}  // namespace

int main()
{
    WebServer server(0, "./web");

    server.setPlaybackControlEnabled(true);
    if (!expect(server.isPlaybackControlEnabled(), "playback controls should be enabled")) {
        return 1;
    }

    server.setPlaybackPaused(true);
    if (!expect(server.isPlaybackPaused(), "pause state should be true after pausing")) {
        return 1;
    }

    if (!expect(!server.hasPlaybackStepRequest(), "step request should start empty")) {
        return 1;
    }

    if (!expect(!server.consumePlaybackStepRequest(), "consuming without a request should return false")) {
        return 1;
    }

    server.requestPlaybackStep();
    if (!expect(server.hasPlaybackStepRequest(), "step request should be visible after requesting")) {
        return 1;
    }

    if (!expect(server.consumePlaybackStepRequest(), "first consume should use the pending step request")) {
        return 1;
    }

    if (!expect(!server.hasPlaybackStepRequest(), "step request should be cleared after consume")) {
        return 1;
    }

    if (!expect(!server.consumePlaybackStepRequest(), "second consume should return false")) {
        return 1;
    }

    if (!expect(server.isPlaybackPaused(), "single-step should keep playback paused")) {
        return 1;
    }

    server.setPlaybackPaused(false);
    if (!expect(!server.isPlaybackPaused(), "pause state should be false after resume")) {
        return 1;
    }

    server.setPlaybackControlEnabled(false);
    if (!expect(!server.isPlaybackControlEnabled(), "playback controls should be disabled")) {
        return 1;
    }

    return 0;
}
