#include "agent/subagent_session.h"
#include "test_harness.h"

TEST_CASE(subagent_accepts_canonical_core_session_with_pwa_parent)
{
    CHECK(subagent_monitor::is_subagent_request(
        "chat:web:968c46b2-9f8b-452b-a412-3f932df16918:default_01:subagent_01",
        "968c46b2-9f8b-452b-a412-3f932df16918",
        "cap_agent_mgr"));
}

TEST_CASE(subagent_uses_original_pwa_chat_for_event_delivery)
{
    CHECK_EQ_STR(subagent_monitor::parent_chat_for_pwa(
        "968c46b2-9f8b-452b-a412-3f932df16918",
        "chat:web:968c46b2-9f8b-452b-a412-3f932df16918:default_01"),
        "968c46b2-9f8b-452b-a412-3f932df16918");
    CHECK_EQ_STR(subagent_monitor::parent_chat_for_pwa(nullptr, "canonical"),
        "canonical");
}

TEST_CASE(subagent_rejects_non_manager_and_non_child_requests)
{
    CHECK(!subagent_monitor::is_subagent_request(
        "chat:web:968c46b2-9f8b-452b-a412-3f932df16918:default_01",
        "968c46b2-9f8b-452b-a412-3f932df16918", "cap_agent_mgr"));
    CHECK(!subagent_monitor::is_subagent_request(
        "chat:web:968c46b2-9f8b-452b-a412-3f932df16918:default_01:subagent_01",
        "968c46b2-9f8b-452b-a412-3f932df16918", "claw_core"));
    CHECK(!subagent_monitor::is_subagent_request(
        "chat:web:968c46b2-9f8b-452b-a412-3f932df16918:default_01:subagent_01",
        "", "cap_agent_mgr"));
}
