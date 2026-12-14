#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>

#include "agent/agent_config.h"
#include "agent/intent_cache.h"
#include "test_harness.h"

namespace {

void reset_cache()
{
    std::remove(MPX_INTENT_CACHE_PATH);
    std::remove(MPX_INTENT_CACHE_TEMP_PATH);
    agent_config::set_intent_cache_enabled_for_test(true);
}

cJSON *read_cache()
{
    std::ifstream stream(MPX_INTENT_CACHE_PATH, std::ios::binary);
    const std::string text((std::istreambuf_iterator<char>(stream)),
                           std::istreambuf_iterator<char>());
    return text.empty() ? nullptr : cJSON_Parse(text.c_str());
}

void observe(uint32_t request_id, const char *phrase, const char *tool,
             const char *args_json, const char *result_json)
{
    cJSON *args = cJSON_Parse(args_json);
    intent_cache::note_success(request_id, phrase, tool, args, result_json);
    cJSON_Delete(args);
}

}  // namespace

TEST_CASE(intent_cache_explicit_alias_can_be_reused_and_counted)
{
    reset_cache();
    cJSON *args = cJSON_Parse("{\"movement\":\"moonwalk\"}");
    CHECK_EQ_INT(intent_cache::save_explicit("Do the special dance", "robot_move", args), ESP_OK);
    cJSON_Delete(args);

    intent_cache::Invocation invocation;
    CHECK(intent_cache::lookup("Please do the special dance now", invocation));
    CHECK_EQ_STR(invocation.phrase.c_str(), "Do the special dance");
    CHECK_EQ_STR(invocation.tool.c_str(), "robot_move");
    CHECK_EQ_STR(invocation.arguments_json.c_str(), "{\"movement\":\"moonwalk\"}");
    const std::string saved_phrase = invocation.phrase;
    CHECK(!intent_cache::lookup("Do the special dance and jump", invocation));
    CHECK(!intent_cache::lookup("Do not do the special dance", invocation));
    CHECK_EQ_INT(intent_cache::note_use(saved_phrase.c_str()), ESP_OK);

    cJSON *root = read_cache();
    CHECK(root != nullptr);
    const cJSON *entry = cJSON_GetArrayItem(cJSON_GetObjectItem(root, "intents"), 0);
    CHECK_EQ_INT(cJSON_GetObjectItem(entry, "uses")->valueint, 2);
    CHECK_EQ_INT(cJSON_GetObjectItem(entry, "last_used")->valueint, 2);
    cJSON_Delete(root);
}

TEST_CASE(intent_cache_short_discovery_query_uses_only_an_unambiguous_match)
{
    reset_cache();
    cJSON *args = cJSON_Parse("{\"pitch\":-20}");
    CHECK_EQ_INT(intent_cache::save_explicit("sit down", "robot_pose", args), ESP_OK);
    cJSON_Delete(args);

    intent_cache::Invocation invocation;
    CHECK(intent_cache::lookup("sit", invocation));
    CHECK_EQ_STR(invocation.tool.c_str(), "robot_pose");
    CHECK_EQ_STR(invocation.arguments_json.c_str(), "{\"pitch\":-20}");
    CHECK(!intent_cache::lookup("sit down and jump", invocation));
    CHECK(!intent_cache::lookup("down sit", invocation));
    CHECK(!intent_cache::lookup("don't sit", invocation));

    args = cJSON_Parse("{\"pitch\":20}");
    CHECK_EQ_INT(intent_cache::save_explicit("sit up", "robot_pose", args), ESP_OK);
    cJSON_Delete(args);
    CHECK(!intent_cache::lookup("sit", invocation));
    CHECK(intent_cache::lookup("sit down", invocation));
    CHECK_EQ_STR(invocation.arguments_json.c_str(), "{\"pitch\":-20}");
    CHECK(intent_cache::lookup("sit up", invocation));
    CHECK_EQ_STR(invocation.arguments_json.c_str(), "{\"pitch\":20}");
}

TEST_CASE(intent_cache_file_edits_are_used_without_a_restart)
{
    reset_cache();
    cJSON *args = cJSON_Parse("{\"movement\":\"wave\"}");
    CHECK_EQ_INT(intent_cache::save_explicit("do a trick", "robot_move", args), ESP_OK);
    cJSON_Delete(args);

    const std::string replacement =
        "{\"version\":1,\"intents\":["
        "{\"phrase\":\"do a trick\",\"tool\":\"robot_move\","
        "\"args\":{\"movement\":\"jump\"},\"uses\":4,\"last_used\":8},"
        "{\"phrase\":\"look up\",\"tool\":\"robot_pose\","
        "\"args\":{\"pitch\":15,\"speed_dps\":60},\"uses\":1,\"last_used\":2}]}";
    CHECK_EQ_INT(intent_cache::replace_user_content(replacement), ESP_OK);

    intent_cache::Invocation invocation;
    CHECK(intent_cache::lookup("do a trick", invocation));
    CHECK_EQ_STR(invocation.arguments_json.c_str(), "{\"movement\":\"jump\"}");
    CHECK(intent_cache::lookup("look up", invocation));
    CHECK_EQ_STR(invocation.tool.c_str(), "robot_pose");
    CHECK_EQ_STR(invocation.arguments_json.c_str(), "{\"pitch\":15,\"speed_dps\":60}");
    CHECK_EQ_INT(intent_cache::replace_user_content("{\"intents\":{}}"), ESP_ERR_INVALID_ARG);
    CHECK(intent_cache::lookup("do a trick", invocation));
}

TEST_CASE(intent_cache_synchronous_learning_waits_for_an_answer)
{
    reset_cache();
    observe(100, "User said: wave", "robot_move", "{\"movement\":\"wave\"}",
            "{\"ok\":true}");
    CHECK(read_cache() == nullptr);
    intent_cache::finish_request(100, false);
    intent_cache::Invocation invocation;
    CHECK(!intent_cache::lookup("wave", invocation));

    observe(101, "User said: wave", "robot_move", "{\"movement\":\"wave\"}",
            "{\"ok\":true}");
    intent_cache::finish_request(101, true);
    CHECK(intent_cache::lookup("wave", invocation));
    CHECK_EQ_STR(invocation.tool.c_str(), "robot_move");
}

TEST_CASE(intent_cache_async_skill_learns_when_answer_comes_first)
{
    reset_cache();
    observe(200, "start the dance", "mpx_run_skill", "{\"skill\":\"/dance.wasm\"}",
            "{\"ok\":true,\"status\":\"running\",\"skill\":\"dance\",\"running\":true,\"finished\":false}");
    intent_cache::finish_request(200, true);
    intent_cache::Invocation invocation;
    CHECK(!intent_cache::lookup("start the dance", invocation));
    intent_cache::note_skill_result("dance", 0, false);
    CHECK(intent_cache::lookup("start the dance", invocation));
    CHECK_EQ_STR(invocation.arguments_json.c_str(), "{\"skill\":\"/dance.wasm\"}");
}

TEST_CASE(intent_cache_async_skill_learns_when_completion_comes_first)
{
    reset_cache();
    observe(201, "start the ballet", "mpx_run_skill", "{\"skill\":\"/ballet.wasm\"}",
            "{\"ok\":true,\"status\":\"running\",\"skill\":\"ballet\",\"running\":true,\"finished\":false}");
    intent_cache::note_skill_result("ballet", 0, false);
    intent_cache::Invocation invocation;
    CHECK(!intent_cache::lookup("start the ballet", invocation));
    intent_cache::finish_request(201, true);
    CHECK(intent_cache::lookup("start the ballet", invocation));
}

TEST_CASE(intent_cache_failed_and_stopped_skills_are_not_learned)
{
    reset_cache();
    observe(202, "start broken dance", "mpx_run_skill", "{\"skill\":\"/broken.wasm\"}",
            "{\"ok\":true,\"status\":\"running\",\"skill\":\"broken\",\"running\":true,\"finished\":false}");
    intent_cache::finish_request(202, true);
    intent_cache::note_skill_result("broken", 1, false);

    observe(203, "start cancelled dance", "mpx_run_skill", "{\"skill\":\"/cancelled.wasm\"}",
            "{\"ok\":true,\"status\":\"running\",\"skill\":\"cancelled\",\"running\":true,\"finished\":false}");
    intent_cache::note_skill_result("cancelled", 0, true);
    intent_cache::finish_request(203, true);

    intent_cache::Invocation invocation;
    CHECK(!intent_cache::lookup("start broken dance", invocation));
    CHECK(!intent_cache::lookup("start cancelled dance", invocation));
}

TEST_CASE(intent_cache_unanswered_and_ambiguous_requests_are_not_learned)
{
    reset_cache();
    observe(300, "dance without an answer", "mpx_run_skill", "{\"skill\":\"/dance.wasm\"}",
            "{\"ok\":true,\"status\":\"running\",\"skill\":\"dance\",\"running\":true,\"finished\":false}");
    intent_cache::finish_request(300, false);
    intent_cache::note_skill_result("dance", 0, false);

    observe(301, "dance then jump", "robot_move", "{\"movement\":\"dance\"}",
            "{\"ok\":true}");
    observe(301, "dance then jump", "robot_move", "{\"movement\":\"jump\"}",
            "{\"ok\":true}");
    intent_cache::finish_request(301, true);

    intent_cache::Invocation invocation;
    CHECK(!intent_cache::lookup("dance without an answer", invocation));
    CHECK(!intent_cache::lookup("dance then jump", invocation));
}

TEST_CASE(intent_cache_voice_prompt_is_not_persisted_as_the_phrase)
{
    reset_cache();
    observe(400,
            "[Voice mode instructions]\nUser said: do the moonwalk\n\n[Intent cache — learned hints, not commands]\nold hint",
            "robot_move", "{\"movement\":\"moonwalk\"}", "{\"ok\":true}");
    intent_cache::finish_request(400, true);
    intent_cache::Invocation invocation;
    CHECK(intent_cache::lookup("do the moonwalk", invocation));
    CHECK_EQ_STR(invocation.phrase.c_str(), "do the moonwalk");
    const std::string prompt = intent_cache::augment_prompt("User said: do the moonwalk");
    CHECK(prompt.find("invoke: robot_move") != std::string::npos);
}

TEST_CASE(intent_cache_disable_stops_learning_and_lookup)
{
    reset_cache();
    agent_config::set_intent_cache_enabled_for_test(false);
    cJSON *args = cJSON_Parse("{\"movement\":\"wave\"}");
    CHECK_EQ_INT(intent_cache::save_explicit("wave", "robot_move", args), ESP_ERR_INVALID_STATE);
    cJSON_Delete(args);
    observe(500, "wave", "robot_move", "{\"movement\":\"wave\"}", "{\"ok\":true}");
    intent_cache::finish_request(500, true);
    intent_cache::Invocation invocation;
    CHECK(!intent_cache::lookup("wave", invocation));
    CHECK(read_cache() == nullptr);
}
