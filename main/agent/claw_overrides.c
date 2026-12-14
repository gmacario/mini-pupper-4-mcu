/*
 * claw_overrides.c -- link-time overrides for the vendored ESP-Claw tree.
 *
 * third-party/esp-claw is never edited. Where one of its defaults does not
 * fit this robot, the fix lives here: the linker's --wrap (main/CMakeLists.txt)
 * hands the call to __wrap_<fn>(), which adjusts the arguments and continues
 * into the real function as __real_<fn>(). Lifted from mpv2-claw's
 * main/claw_overrides.c.
 *
 * claw_event_router_init: app_claw.c starts the event_router task with an
 * 8 KB stack and offers no Kconfig for it. That task runs every routing rule
 * -- run_agent included, which formats JSON and walks the session store --
 * and on mpv2-claw a single chat message fanning out to the web channel and
 * the PWA bridge overflowed it ("A stack overflow in task event_router has
 * been detected"). The stack is only ever raised, never lowered, and
 * claw_task_create() puts it in PSRAM, so the bigger value costs no internal
 * RAM.
 *
 * claw_agent_mgr_init: replace the generic role prompts with robot-specific
 * completion reporting. Subagent lifecycle wrappers live in subagent_monitor.cc.
 */
#include "sdkconfig.h"

#if CONFIG_APP_AGENT_ENABLE

#include "esp_err.h"
#include "esp_log.h"
#include "claw_event_router.h"
#include "claw_agent_mgr.h"

static const char *TAG = "claw_overrides";

static const char ROOT_AGENT_PROMPT[] =
	"You are the root agent. Own the user-facing conversation and keep the session responsive. "
	"Use quick, bounded skill or tool calls when they can complete the request. Delegate "
	"long-running planning, implementation, debugging, and verification to a subagent. "
	"When a <subagent_completed> notice arrives, it is an internal event, not a new user "
	"request. Review its report and immediately give the user a concrete final answer: "
	"what was accomplished, the exact skill or file created or changed when known, and "
	"any useful next step. Never answer only 'Acknowledge' or say that you will report "
	"back when the result is already present. If the subagent failed, explain the failure "
	"and a useful recovery step. Keep the final answer concise.";

static const char SUBAGENT_PROMPT[] =
	"You are a subagent spawned by the root agent. Handle the assigned work independently "
	"and keep it bounded to the delegation prompt. Use the available skills and tools to "
	"complete and verify the work. Your final text is returned to the root agent: include "
	"the concrete outcome, exact skill or file names changed, verification performed, and "
	"any blocker or error. Do not answer with only an acknowledgement.";

esp_err_t __real_claw_event_router_init(const claw_event_router_config_t *config);
esp_err_t __real_claw_agent_mgr_init(const claw_agent_mgr_config_t *config);

esp_err_t __wrap_claw_agent_mgr_init(const claw_agent_mgr_config_t *config)
{
	if (!config) {
		return __real_claw_agent_mgr_init(config);
	}
	claw_agent_mgr_config_t cfg = *config;
	cfg.root_agent_system_prompt = ROOT_AGENT_PROMPT;
	cfg.subagent_system_prompt = SUBAGENT_PROMPT;
	return __real_claw_agent_mgr_init(&cfg);
}

esp_err_t __wrap_claw_event_router_init(const claw_event_router_config_t *config)
{
	claw_event_router_config_t cfg;

	if (!config) {
		return __real_claw_event_router_init(config);
	}
	cfg = *config;
	if (cfg.task_stack_size < CONFIG_APP_AGENT_EVENT_ROUTER_STACK) {
		ESP_LOGI(TAG, "event_router stack %u -> %u bytes",
		         (unsigned)cfg.task_stack_size,
		         (unsigned)CONFIG_APP_AGENT_EVENT_ROUTER_STACK);
		cfg.task_stack_size = CONFIG_APP_AGENT_EVENT_ROUTER_STACK;
	}
	return __real_claw_event_router_init(&cfg);
}

#endif /* CONFIG_APP_AGENT_ENABLE */
