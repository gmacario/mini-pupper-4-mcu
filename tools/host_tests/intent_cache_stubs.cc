#include <mutex>

#include "agent/agent_config.h"
#include "freertos/semphr.h"

struct mpx_test_mutex {
    std::mutex mutex;
};

namespace {
bool s_intent_cache_enabled = true;
}

namespace agent_config {

bool intent_cache_enabled()
{
    return s_intent_cache_enabled;
}

void set_intent_cache_enabled_for_test(bool enabled)
{
    s_intent_cache_enabled = enabled;
}

}  // namespace agent_config

extern "C" {

SemaphoreHandle_t xSemaphoreCreateMutex(void)
{
    return new mpx_test_mutex;
}

int xSemaphoreTake(SemaphoreHandle_t semaphore, unsigned int)
{
    if (!semaphore) return 0;
    semaphore->mutex.lock();
    return pdTRUE;
}

int xSemaphoreGive(SemaphoreHandle_t semaphore)
{
    if (!semaphore) return 0;
    semaphore->mutex.unlock();
    return pdTRUE;
}

}
