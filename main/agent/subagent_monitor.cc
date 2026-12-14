#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "claw_agent_mgr.h"
#include "claw_core.h"
#include "claw_event_router.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "network/chat_ws.h"
#include "agent/subagent_session.h"

namespace {

constexpr const char *TAG = "subagent_monitor";
constexpr size_t kMaxAgents = 8;
constexpr size_t kMaxRequests = 32;

struct Agent {
    bool used = false;
    bool terminal = false;
    uint64_t touched = 0;
    std::string id;
    std::string parent;
    std::string type;
    std::string task;
};

struct Request {
    uint32_t id = 0;
    size_t agent = 0;
    uint64_t touched = 0;
};

SemaphoreHandle_t s_mutex = xSemaphoreCreateMutex();
Agent s_agents[kMaxAgents];
Request s_requests[kMaxRequests];
uint64_t s_clock = 0;

struct Lock {
    bool held = s_mutex && xSemaphoreTake(s_mutex, portMAX_DELAY) == pdTRUE;
    ~Lock() { if (held) xSemaphoreGive(s_mutex); }
    void release() {
        if (held) xSemaphoreGive(s_mutex);
        held = false;
    }
};

Agent *find_agent(const char *id)
{
    if (!id) return nullptr;
    for (Agent &agent : s_agents) {
        if (agent.used && agent.id == id) return &agent;
    }
    return nullptr;
}

Agent *alloc_agent()
{
    Agent *oldest_terminal = nullptr;
    Agent *oldest = &s_agents[0];
    for (Agent &agent : s_agents) {
        if (!agent.used) return &agent;
        if (agent.touched < oldest->touched) oldest = &agent;
        if (agent.terminal && (!oldest_terminal || agent.touched < oldest_terminal->touched)) {
            oldest_terminal = &agent;
        }
    }
    return oldest_terminal ? oldest_terminal : oldest;
}

void publish(const Agent &agent, const char *phase, const char *status,
             const char *text = nullptr, bool include_task = false)
{
    const network::SubagentEvent event = {
        agent.parent.c_str(), agent.id.c_str(), phase, status, agent.type.c_str(),
        text, include_task ? agent.task.c_str() : nullptr,
    };
    network::broadcast_subagent_event(event);
}

void remove_request(uint32_t request_id)
{
    for (Request &request : s_requests) {
        if (request.id == request_id) request.id = 0;
    }
}

void track_request(uint32_t request_id, size_t agent_index)
{
    Request *slot = &s_requests[0];
    for (Request &request : s_requests) {
        if (request.id == request_id) {
            slot = &request;
            break;
        }
        if (!request.id) {
            slot = &request;
            break;
        }
        if (request.touched < slot->touched) slot = &request;
    }
    slot->id = request_id;
    slot->agent = agent_index;
    slot->touched = ++s_clock;
}

bool prepare_request(const claw_core_request_t *request, claw_core_request_t *out)
{
    if (!request || !out || !request->session_id) return false;
    Lock lock;
    if (!lock.held) return false;
    Agent *agent = find_agent(request->session_id);
    if (!agent) {
        if (!subagent_monitor::is_subagent_request(request->session_id, request->source_chat_id,
                                                   request->source_cap)) {
            return false;
        }
        const char *parent = request->source_chat_id;
        agent = alloc_agent();
        *agent = {};
        agent->used = true;
        agent->id = request->session_id;
        /* The core uses chat:web:<id>:default_NN internally; the PWA binds to
         * source_chat_id, which is the original conversation UUID. */
        agent->parent = parent;
        agent->type = "subagent";
    }
    if (agent->task.empty() && request->user_text) agent->task = request->user_text;
    agent->terminal = false;
    agent->touched = ++s_clock;
    track_request(request->request_id, static_cast<size_t>(agent - s_agents));
    *out = *request;
    out->flags |= CLAW_CORE_REQUEST_FLAG_PUBLISH_STAGE_MESSAGE;
    return true;
}

void submission_result(const claw_core_request_t *request, esp_err_t err)
{
    if (!request || !request->session_id || err == ESP_OK) return;
    Lock lock;
    if (!lock.held) return;
    Agent *agent = find_agent(request->session_id);
    if (!agent) return;
    agent->terminal = true;
    agent->touched = ++s_clock;
    remove_request(request->request_id);
    const Agent snapshot = *agent;
    lock.release();
    publish(snapshot, "complete", "error", esp_err_to_name(err));
}

void spawned(const claw_cap_call_context_t *parent, const char *agent_id,
             const char *agent_type, const char *prompt)
{
    Lock lock;
    if (!lock.held) return;
    Agent *agent = find_agent(agent_id);
    if (!agent) {
        agent = alloc_agent();
        *agent = {};
        agent->used = true;
        agent->id = agent_id ? agent_id : "";
        agent->parent = subagent_monitor::parent_chat_for_pwa(
            parent ? parent->chat_id : nullptr, parent ? parent->session_id : nullptr);
        agent->type = agent_type && agent_type[0] ? agent_type : "subagent";
        agent->task = prompt ? prompt : "";
    } else {
        if (agent_type && agent_type[0]) agent->type = agent_type;
        if (prompt && prompt[0]) agent->task = prompt;
    }
    agent->terminal = false;
    agent->touched = ++s_clock;
    const Agent snapshot = *agent;
    lock.release();
    publish(snapshot, "spawn", "running", nullptr, true);
}

void completion(const claw_core_completion_summary_t *summary, void *)
{
    if (!summary || !summary->session_id) return;
    Lock lock;
    if (!lock.held) return;
    Agent *agent = find_agent(summary->session_id);
    if (!agent) return;
    const bool ok = summary->status == CLAW_CORE_RESPONSE_STATUS_OK;
    agent->terminal = true;
    agent->touched = ++s_clock;
    remove_request(summary->request_id);
    const Agent snapshot = *agent;
    const char *text = summary->final_text && summary->final_text[0]
        ? summary->final_text
        : summary->error_message && summary->error_message[0]
            ? summary->error_message
            : ok ? "The subagent finished without a report." : "The subagent request failed.";
    lock.release();
    publish(snapshot, "complete", ok ? "completed" : "error", text);
}

void root_notification(const claw_core_request_t *request, esp_err_t err)
{
    if (err != ESP_OK || !request || !request->source_cap ||
        std::strcmp(request->source_cap, "cap_agent_mgr") != 0 ||
        !request->user_text ||
        std::strncmp(request->user_text, "<subagent_completed ", 20) != 0) {
        return;
    }
    const char *key = std::strstr(request->user_text, "agent_id=\"");
    if (!key) return;
    key += 10;
    const char *end = std::strchr(key, '"');
    if (!end) return;
    const std::string id(key, static_cast<size_t>(end - key));

    Lock lock;
    if (!lock.held) return;
    Agent *agent = find_agent(id.c_str());
    if (!agent) return;
    agent->touched = ++s_clock;
    const Agent snapshot = *agent;
    lock.release();
    publish(snapshot, "reporting", "reporting", "Pupper is reviewing the result.");
}

bool publish_stage(const claw_event_t *event)
{
    if (!event || std::strcmp(event->event_type, "agent_stage") != 0 ||
        std::strncmp(event->event_id, "stage-", 6) != 0) {
        return false;
    }
    char *end = nullptr;
    const uint32_t request_id = std::strtoul(event->event_id + 6, &end, 10);
    if (!end || end == event->event_id + 6) return false;

    Lock lock;
    if (!lock.held) return false;
    Agent *agent = nullptr;
    for (const Request &request : s_requests) {
        if (request.id == request_id && request.agent < kMaxAgents && s_agents[request.agent].used) {
            agent = &s_agents[request.agent];
            break;
        }
    }
    if (!agent) return false;
    agent->touched = ++s_clock;
    const Agent snapshot = *agent;
    const char *text = event->text;
    static constexpr char kStepMark[] = "\xF0\x9F\xA6\x9E";
    if (text && std::strncmp(text, kStepMark, sizeof(kStepMark) - 1) == 0) {
        text += sizeof(kStepMark) - 1;
        while (*text == ' ') ++text;
    }
    lock.release();
    publish(snapshot, "step", "running", text);
    return true;
}

}  // namespace

extern "C" {

esp_err_t __real_claw_core_submit(claw_core_handle_t core,
                                  const claw_core_request_t *request,
                                  uint32_t timeout_ms);
esp_err_t __real_claw_core_add_completion_observer(claw_core_handle_t core,
                                                   claw_core_completion_observer_fn observer,
                                                   void *user_ctx);
esp_err_t __real_claw_agent_mgr_spawn_subagent(const claw_cap_call_context_t *parent_ctx,
                                               const char *prompt,
                                               const char *agent_type,
                                               bool background,
                                               char *out_agent_id,
                                               size_t out_agent_id_size);
esp_err_t __real_claw_event_router_publish(const claw_event_t *event);

esp_err_t __wrap_claw_core_submit(claw_core_handle_t core,
                                  const claw_core_request_t *request,
                                  uint32_t timeout_ms)
{
    claw_core_request_t child_request = {};
    if (prepare_request(request, &child_request)) {
        const esp_err_t err = __real_claw_core_submit(core, &child_request, timeout_ms);
        submission_result(request, err);
        return err;
    }
    const esp_err_t err = __real_claw_core_submit(core, request, timeout_ms);
    root_notification(request, err);
    return err;
}

esp_err_t __wrap_claw_core_add_completion_observer(claw_core_handle_t core,
                                                   claw_core_completion_observer_fn observer,
                                                   void *user_ctx)
{
    const esp_err_t monitor_err =
        __real_claw_core_add_completion_observer(core, completion, nullptr);
    if (monitor_err != ESP_OK) {
        ESP_LOGW(TAG, "progress observer not bound: %s", esp_err_to_name(monitor_err));
    }
    return __real_claw_core_add_completion_observer(core, observer, user_ctx);
}

esp_err_t __wrap_claw_agent_mgr_spawn_subagent(const claw_cap_call_context_t *parent_ctx,
                                               const char *prompt,
                                               const char *agent_type,
                                               bool background,
                                               char *out_agent_id,
                                               size_t out_agent_id_size)
{
    const esp_err_t err = __real_claw_agent_mgr_spawn_subagent(
        parent_ctx, prompt, agent_type, background, out_agent_id, out_agent_id_size);
    if (err == ESP_OK) spawned(parent_ctx, out_agent_id, agent_type, prompt);
    return err;
}

esp_err_t __wrap_claw_event_router_publish(const claw_event_t *event)
{
    if (publish_stage(event)) return ESP_OK;
    return __real_claw_event_router_publish(event);
}

}  // extern "C"
