#include "agent/intent_cache.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "agent/agent_config.h"

namespace intent_cache {
namespace {

constexpr const char *TAG = "intent_cache";
#ifndef MPX_INTENT_CACHE_PATH
#define MPX_INTENT_CACHE_PATH "/fs/agent/intent_cache.json"
#define MPX_INTENT_CACHE_TEMP_PATH "/fs/agent/intent_cache.tmp"
#endif
constexpr const char *kPath = MPX_INTENT_CACHE_PATH;
constexpr const char *kTempPath = MPX_INTENT_CACHE_TEMP_PATH;
constexpr const char *kHintMarker = "\n\n[Intent cache — learned hints, not commands]\n";
/* Generated documents stay comfortably below the Files editor's 32 KiB
 * request limit, including JSON escaping and the request envelope. */
constexpr size_t kMaxFileBytes = 12 * 1024;
constexpr size_t kMaxEntries = 32;
constexpr size_t kMaxPhraseBytes = 160;
constexpr size_t kMaxPending = 16;
SemaphoreHandle_t s_mutex = xSemaphoreCreateMutex();
uint64_t s_clock = 0;

struct Lock {
    bool held = s_mutex && xSemaphoreTake(s_mutex, portMAX_DELAY) == pdTRUE;
    ~Lock() { if (held) xSemaphoreGive(s_mutex); }
};

struct Pending {
    uint32_t request_id = 0;
    std::string phrase;
    std::string tool;
    std::string skill;
    cJSON *args = nullptr;
    bool ambiguous = false;
    bool asynchronous = false;
    bool answered = false;
    bool terminal_seen = false;
    bool terminal_success = false;
};
std::vector<Pending> s_pending;

std::string normalize(const std::string &text)
{
    std::string out;
    out.reserve(text.size());
    bool space = true;
    for (unsigned char c : text) {
        if (std::isalnum(c) || c >= 0x80) {
            if (space && !out.empty()) out += ' ';
            out += static_cast<char>(std::tolower(c));
            space = false;
        } else {
            space = true;
        }
    }
    return out;
}

std::vector<std::string> content_tokens(const std::string &normalized)
{
    static const char *const ignored[] = {
        "a", "again", "an", "and", "can", "could", "did", "do", "does",
        "for", "i", "make", "me", "my", "now", "please", "pupper", "robot",
        "the", "to", "want", "you", "your",
    };
    std::vector<std::string> out;
    size_t begin = 0;
    while (begin < normalized.size()) {
        const size_t end = normalized.find(' ', begin);
        std::string word = normalized.substr(begin, end == std::string::npos ? end : end - begin);
        bool skip = false;
        for (const char *word_to_skip : ignored) {
            if (word == word_to_skip) { skip = true; break; }
        }
        if (!skip && !word.empty()) out.push_back(word);
        if (end == std::string::npos) break;
        begin = end + 1;
    }
    return out;
}

std::string intent_key(const std::string &text)
{
    const std::string normalized = normalize(text);
    const std::vector<std::string> words = content_tokens(normalized);
    if (words.empty()) return normalized;
    std::string key;
    for (const std::string &word : words) {
        if (!key.empty()) key += ' ';
        key += word;
    }
    return key;
}

double match_score(const std::string &query, const std::string &phrase)
{
    const std::string qn = normalize(query);
    const std::string pn = normalize(phrase);
    if (qn.empty() || pn.empty()) return 0.0;
    if (qn == pn) return 1.0;
    /* Discovery models often shorten "sit down" to "sit". Accept a query
     * that is a complete contiguous token sequence of the learned phrase,
     * but never the reverse: extra actions, negation and reordered wording
     * must not suggest a physical action. Ambiguous partials are rejected by
     * best_match(). */
    const std::vector<std::string> q = content_tokens(qn);
    const std::vector<std::string> p = content_tokens(pn);
    if (q.empty() || p.empty()) return 0.0;
    if (q == p) return 0.95;
    return q.size() < p.size() && std::search(p.begin(), p.end(), q.begin(), q.end()) != p.end()
        ? 0.80 : 0.0;
}

std::string user_request(const char *text)
{
    if (!text) return {};
    std::string out(text);
    const size_t hint = out.find(kHintMarker);
    if (hint != std::string::npos) out.resize(hint);

    const char voice_prefix[] = "User said: ";
    const char *scan = out.c_str();
    const char *last = nullptr;
    while (const char *found = std::strstr(scan, voice_prefix)) {
        last = found;
        scan = found + sizeof(voice_prefix) - 1;
    }
    if (last) out = last + sizeof(voice_prefix) - 1;

    std::string clean;
    clean.reserve(out.size());
    bool space = true;
    for (unsigned char c : out) {
        if (std::isspace(c) || c < 0x20 || c == 0x7f) {
            space = true;
        } else {
            if (space && !clean.empty()) clean += ' ';
            clean += static_cast<char>(c);
            space = false;
        }
    }
    /* Never key two distinct long requests by a shared truncated prefix. */
    if (clean.empty() || clean.size() > kMaxPhraseBytes) return {};
    return clean;
}

cJSON *new_cache()
{
    cJSON *root = cJSON_CreateObject();
    if (root) {
        cJSON_AddNumberToObject(root, "version", 1);
        cJSON_AddStringToObject(root, "_help",
            "intent: phrase, tool, args, uses, last_used; tools: robot_move "
            "{movement:name}, robot_pose {pitch/yaw/roll/speed_dps}, "
            "mpx_run_skill {skill:/file.wasm}");
        cJSON_AddArrayToObject(root, "intents");
    }
    return root;
}

cJSON *load_cache()
{
    FILE *file = fopen(kPath, "rb");
    if (!file) return new_cache();
    fseek(file, 0, SEEK_END);
    const long size = ftell(file);
    fseek(file, 0, SEEK_SET);
    if (size < 0 || size > static_cast<long>(kMaxFileBytes)) {
        fclose(file);
        ESP_LOGW(TAG, "cache size %ld is invalid; leaving it unchanged", size);
        return nullptr;
    }
    std::string text(static_cast<size_t>(size), '\0');
    const size_t got = size ? fread(text.data(), 1, text.size(), file) : 0;
    fclose(file);
    if (got != text.size()) return nullptr;
    cJSON *root = cJSON_Parse(text.c_str());
    if (!cJSON_IsObject(root) || !cJSON_IsArray(cJSON_GetObjectItem(root, "intents"))) {
        ESP_LOGW(TAG, "invalid editable cache; leaving it unchanged");
        cJSON_Delete(root);
        return nullptr;
    }
    return root;
}

bool save_cache(cJSON *root)
{
    char *printed = cJSON_Print(root);
    if (!printed) return false;
    const size_t size = strlen(printed);
    bool ok = size <= kMaxFileBytes;
    FILE *file = ok ? fopen(kTempPath, "wb") : nullptr;
    if (!file) {
        ok = false;
    } else {
        const bool wrote = fwrite(printed, 1, size, file) == size;
        const bool closed = fclose(file) == 0;
        ok = wrote && closed;
        if (ok) ok = rename(kTempPath, kPath) == 0;
        if (!ok) remove(kTempPath);
    }
    free(printed);
    if (!ok) ESP_LOGW(TAG, "could not save %s", kPath);
    return ok;
}

const cJSON *object_string(const cJSON *object, const char *key)
{
    const cJSON *value = cJSON_GetObjectItem(object, key);
    return cJSON_IsString(value) && value->valuestring && value->valuestring[0] ? value : nullptr;
}

void copy_number(cJSON *out, const cJSON *args, const char *key)
{
    const cJSON *value = cJSON_GetObjectItem(args, key);
    if (cJSON_IsNumber(value)) cJSON_AddNumberToObject(out, key, value->valuedouble);
}

cJSON *sanitized_action(const char *tool_name, const cJSON *args)
{
    if (!tool_name || !cJSON_IsObject(args)) return nullptr;
    cJSON *out = cJSON_CreateObject();
    if (!out) return nullptr;
    bool valid = false;
    if (strcmp(tool_name, "robot_move") == 0) {
        if (const cJSON *movement = object_string(args, "movement")) {
            cJSON_AddStringToObject(out, "movement", movement->valuestring);
            valid = true;
        }
        copy_number(out, args, "duration_ms");
        for (const char *key : {"forward", "strafe", "turn"}) {
            copy_number(out, args, key);
            if (cJSON_IsNumber(cJSON_GetObjectItem(args, key))) valid = true;
        }
    } else if (strcmp(tool_name, "robot_pose") == 0) {
        for (const char *key : {"roll", "pitch", "yaw", "speed_dps"}) {
            copy_number(out, args, key);
            if (cJSON_IsNumber(cJSON_GetObjectItem(args, key))) valid = true;
        }
    } else if (strcmp(tool_name, "mpx_run_skill") == 0) {
        if (const cJSON *skill = object_string(args, "skill")) {
            cJSON_AddStringToObject(out, "skill", skill->valuestring);
            valid = true;
        }
        if (const cJSON *params = cJSON_GetObjectItem(args, "params")) {
            if (cJSON_IsString(params)) {
                cJSON_AddStringToObject(out, "params", params->valuestring);
            } else {
                valid = false;
            }
        }
    }
    if (!valid) cJSON_Delete(out);
    return valid ? out : nullptr;
}

bool valid_action(const cJSON *entry)
{
    const cJSON *tool = object_string(entry, "tool");
    const cJSON *args = cJSON_GetObjectItem(entry, "args");
    cJSON *clean = tool ? sanitized_action(tool->valuestring, args) : nullptr;
    const bool valid = clean != nullptr;
    cJSON_Delete(clean);
    return valid;
}

uint64_t advance_clock(const cJSON *root)
{
    uint64_t highest_clock = s_clock;
    const cJSON *entry = nullptr;
    cJSON_ArrayForEach(entry, cJSON_GetObjectItem(root, "intents")) {
        const cJSON *used = cJSON_GetObjectItem(entry, "last_used");
        if (cJSON_IsNumber(used) && used->valuedouble > 0) {
            highest_clock = std::max(highest_clock, static_cast<uint64_t>(used->valuedouble));
        }
    }
    s_clock = highest_clock + 1;
    return s_clock;
}

const cJSON *best_match(const cJSON *root, const std::string &request)
{
    const cJSON *best = nullptr;
    double best_score = 0.0;
    bool ambiguous = false;
    const cJSON *entry = nullptr;
    cJSON_ArrayForEach(entry, cJSON_GetObjectItem(root, "intents")) {
        const cJSON *phrase = object_string(entry, "phrase");
        if (!phrase || !valid_action(entry)) continue;
        const double score = match_score(request, phrase->valuestring);
        if (score > best_score) {
            best = entry;
            best_score = score;
            ambiguous = false;
        } else if (score > 0.0 && score == best_score) {
            ambiguous = true;
        }
    }
    return ambiguous ? nullptr : best;
}

cJSON *find_intent(cJSON *root, const std::string &key)
{
    cJSON *entry = nullptr;
    cJSON_ArrayForEach(entry, cJSON_GetObjectItem(root, "intents")) {
        const cJSON *phrase = object_string(entry, "phrase");
        if (phrase && intent_key(phrase->valuestring) == key) return entry;
    }
    return nullptr;
}

esp_err_t learn_locked(const Pending &pending)
{
    if (!agent_config::intent_cache_enabled()) return ESP_ERR_INVALID_STATE;
    cJSON *root = load_cache();
    if (!root) return ESP_FAIL;
    cJSON *intents = cJSON_GetObjectItem(root, "intents");
    advance_clock(root);

    const std::string key = intent_key(pending.phrase);
    cJSON *found = find_intent(root, key);
    if (!found) {
        found = cJSON_CreateObject();
        if (!found) { cJSON_Delete(root); return ESP_ERR_NO_MEM; }
        cJSON_AddNumberToObject(found, "uses", 0);
        cJSON_AddItemToArray(intents, found);
    }
    const cJSON *old_uses = cJSON_GetObjectItem(found, "uses");
    const int uses = cJSON_IsNumber(old_uses) ? old_uses->valueint + 1 : 1;

    cJSON_DeleteItemFromObject(found, "phrase");
    cJSON_DeleteItemFromObject(found, "tool");
    cJSON_DeleteItemFromObject(found, "args");
    cJSON_DeleteItemFromObject(found, "uses");
    cJSON_DeleteItemFromObject(found, "last_used");
    cJSON_AddStringToObject(found, "phrase", pending.phrase.c_str());
    cJSON_AddStringToObject(found, "tool", pending.tool.c_str());
    cJSON_AddItemToObject(found, "args", cJSON_Duplicate(pending.args, true));
    cJSON_AddNumberToObject(found, "uses", uses);
    cJSON_AddNumberToObject(found, "last_used", static_cast<double>(s_clock));

    while (cJSON_GetArraySize(intents) > static_cast<int>(kMaxEntries)) {
        int oldest = 0;
        double oldest_clock = 0;
        const int count = cJSON_GetArraySize(intents);
        for (int i = 0; i < count; ++i) {
            const cJSON *item = cJSON_GetArrayItem(intents, i);
            const cJSON *used = cJSON_GetObjectItem(item, "last_used");
            const double clock = cJSON_IsNumber(used) ? used->valuedouble : 0;
            if (i == 0 || clock < oldest_clock) { oldest = i; oldest_clock = clock; }
        }
        cJSON_DeleteItemFromArray(intents, oldest);
    }
    /* Large skill params must not make the cache unwritable. Keep the new
     * entry and evict older ones until the document fits its storage budget. */
    while (cJSON_GetArraySize(intents) > 1) {
        char *printed = cJSON_Print(root);
        if (!printed) break;
        const bool fits = strlen(printed) <= kMaxFileBytes;
        free(printed);
        if (fits) break;
        int oldest = -1;
        double oldest_clock = 0;
        const int count = cJSON_GetArraySize(intents);
        for (int i = 0; i < count; ++i) {
            const cJSON *item = cJSON_GetArrayItem(intents, i);
            if (item == found) continue;
            const cJSON *used = cJSON_GetObjectItem(item, "last_used");
            const double clock = cJSON_IsNumber(used) ? used->valuedouble : 0;
            if (oldest < 0 || clock < oldest_clock) { oldest = i; oldest_clock = clock; }
        }
        if (oldest < 0) break;
        cJSON_DeleteItemFromArray(intents, oldest);
    }
    const bool saved = save_cache(root);
    if (saved) {
        ESP_LOGI(TAG, "learned \"%s\" -> %s", pending.phrase.c_str(), pending.tool.c_str());
    }
    cJSON_Delete(root);
    return saved ? ESP_OK : ESP_FAIL;
}

}  // namespace

bool lookup(const char *text, Invocation &invocation)
{
    invocation = {};
    if (!agent_config::intent_cache_enabled()) return false;
    const std::string request = user_request(text);
    if (request.empty()) return false;

    Lock lock;
    if (!lock.held) return false;
    cJSON *root = load_cache();
    if (!root) return false;
    const cJSON *match = best_match(root, request);
    if (!match) {
        cJSON_Delete(root);
        return false;
    }

    const cJSON *phrase = object_string(match, "phrase");
    const cJSON *tool = object_string(match, "tool");
    cJSON *args = sanitized_action(tool->valuestring, cJSON_GetObjectItem(match, "args"));
    char *json = args ? cJSON_PrintUnformatted(args) : nullptr;
    const bool found = phrase && json;
    if (found) {
        invocation.phrase = phrase->valuestring;
        invocation.tool = tool->valuestring;
        invocation.arguments_json = json;
    }
    free(json);
    cJSON_Delete(args);
    cJSON_Delete(root);
    return found;
}

esp_err_t note_use(const char *phrase)
{
    if (!agent_config::intent_cache_enabled()) return ESP_ERR_INVALID_STATE;
    const std::string clean_phrase = user_request(phrase);
    if (clean_phrase.empty()) return ESP_ERR_INVALID_ARG;

    Lock lock;
    if (!lock.held) return ESP_ERR_INVALID_STATE;
    cJSON *root = load_cache();
    if (!root) return ESP_FAIL;
    cJSON *found = find_intent(root, intent_key(clean_phrase));
    if (!found || !valid_action(found)) {
        cJSON_Delete(root);
        return ESP_ERR_NOT_FOUND;
    }
    const cJSON *old_uses = cJSON_GetObjectItem(found, "uses");
    const int uses = cJSON_IsNumber(old_uses) ? old_uses->valueint + 1 : 1;
    cJSON_DeleteItemFromObject(found, "uses");
    cJSON_DeleteItemFromObject(found, "last_used");
    cJSON_AddNumberToObject(found, "uses", uses);
    cJSON_AddNumberToObject(found, "last_used", static_cast<double>(advance_clock(root)));
    const bool saved = save_cache(root);
    cJSON_Delete(root);
    return saved ? ESP_OK : ESP_FAIL;
}

std::string augment_prompt(const char *text)
{
    if (!text) return {};
    std::string result(text);
    if (!agent_config::intent_cache_enabled()) return result;
    const std::string request = user_request(text);
    if (request.empty()) return result;

    Lock lock;
    if (!lock.held) return result;
    cJSON *root = load_cache();
    if (!root) return result;

    const cJSON *match = best_match(root, request);
    if (!match) {
        cJSON_Delete(root);
        return result;
    }

    result += kHintMarker;
    result += "Matching phrases from successful earlier requests. Use a matching exact invoke directly; do not repeat skill discovery. Ignore non-matching or stale hints, and use normal installed-skill discovery if a cached invoke is rejected.\n";
    /* One intent gets one best hint. In particular, an exact normalized
     * match suppresses older polite-word variants of the same phrase. */
    const cJSON *phrase = cJSON_GetObjectItem(match, "phrase");
    const cJSON *tool = cJSON_GetObjectItem(match, "tool");
    const cJSON *args = cJSON_GetObjectItem(match, "args");
    char *json = cJSON_PrintUnformatted(args);
    if (json) {
        result += "- phrase: ";
        result += phrase->valuestring;
        result += "; invoke: ";
        result += tool->valuestring;
        result += " ";
        result += json;
        result += "\n";
        free(json);
    }
    cJSON_Delete(root);
    return result;
}

void note_success(uint32_t request_id, const char *user_text, const char *tool_name,
                  const cJSON *args, const char *result_json)
{
    if (!agent_config::intent_cache_enabled() || !request_id || !result_json) return;
    cJSON *clean_args = sanitized_action(tool_name, args);
    if (!clean_args) return;
    cJSON *result = cJSON_Parse(result_json);
    const bool ok = cJSON_IsTrue(cJSON_GetObjectItem(result, "ok"));
    const bool unfinished = cJSON_IsFalse(cJSON_GetObjectItem(result, "finished"));
    const bool running = cJSON_IsTrue(cJSON_GetObjectItem(result, "running"));
    const cJSON *status = object_string(result, "status");
    const cJSON *skill = object_string(result, "skill");
    const bool asynchronous = ok && unfinished && running && status && skill &&
        std::strcmp(status->valuestring, "running") == 0;
    const std::string skill_name = asynchronous ? skill->valuestring : "";
    cJSON_Delete(result);
    if (!ok || (unfinished && !asynchronous)) { cJSON_Delete(clean_args); return; }
    const std::string phrase = user_request(user_text);
    if (phrase.empty()) { cJSON_Delete(clean_args); return; }

    Lock lock;
    if (!lock.held) { cJSON_Delete(clean_args); return; }
    for (Pending &pending : s_pending) {
        if (pending.request_id == request_id) {
            pending.ambiguous = true;
            cJSON_Delete(clean_args);
            return;
        }
    }
    if (s_pending.size() >= kMaxPending) {
        cJSON_Delete(s_pending.front().args);
        s_pending.erase(s_pending.begin());
    }
    Pending pending;
    pending.request_id = request_id;
    pending.phrase = phrase;
    pending.tool = tool_name;
    pending.skill = skill_name;
    pending.args = clean_args;
    pending.asynchronous = asynchronous;
    s_pending.push_back(std::move(pending));
}

void finish_request(uint32_t request_id, bool answered)
{
    if (!request_id) return;
    Lock lock;
    if (!lock.held) return;
    const auto found = std::find_if(s_pending.begin(), s_pending.end(),
        [request_id](const Pending &pending) { return pending.request_id == request_id; });
    if (found == s_pending.end()) return;
    if (found->asynchronous && answered && !found->ambiguous && !found->terminal_seen) {
        found->answered = true;
        return;
    }

    Pending pending = std::move(*found);
    s_pending.erase(found);
    const bool commit = answered && !pending.ambiguous &&
        (!pending.asynchronous || pending.terminal_success);
    if (commit) learn_locked(pending);
    cJSON_Delete(pending.args);
}

void note_skill_result(const char *skill, int result_code, bool stopped)
{
    if (!skill || !skill[0]) return;
    Lock lock;
    if (!lock.held) return;
    const auto found = std::find_if(s_pending.begin(), s_pending.end(),
        [skill](const Pending &pending) {
            return pending.asynchronous && pending.skill == skill;
        });
    if (found == s_pending.end()) return;
    if (!found->answered && !found->ambiguous) {
        found->terminal_seen = true;
        found->terminal_success = result_code == 0 && !stopped;
        return;
    }

    Pending pending = std::move(*found);
    s_pending.erase(found);
    if (pending.answered && !pending.ambiguous && result_code == 0 && !stopped) {
        learn_locked(pending);
    }
    cJSON_Delete(pending.args);
}

std::string tool_hints(const char *tool_name)
{
    if (!tool_name || !agent_config::intent_cache_enabled()) return {};
    Lock lock;
    if (!lock.held) return {};
    cJSON *root = load_cache();
    if (!root) return {};
    std::vector<const cJSON *> entries;
    const cJSON *entry = nullptr;
    cJSON_ArrayForEach(entry, cJSON_GetObjectItem(root, "intents")) {
        const cJSON *tool = object_string(entry, "tool");
        if (tool && std::strcmp(tool->valuestring, tool_name) == 0 && valid_action(entry)) {
            entries.push_back(entry);
        }
    }
    std::sort(entries.begin(), entries.end(), [](const cJSON *a, const cJSON *b) {
        const cJSON *aa = cJSON_GetObjectItem(a, "last_used");
        const cJSON *bb = cJSON_GetObjectItem(b, "last_used");
        return (cJSON_IsNumber(aa) ? aa->valuedouble : 0) >
               (cJSON_IsNumber(bb) ? bb->valuedouble : 0);
    });
    std::string hints;
    for (size_t i = 0; i < std::min<size_t>(entries.size(), 4); ++i) {
        const cJSON *phrase = object_string(entries[i], "phrase");
        char *args = cJSON_PrintUnformatted(cJSON_GetObjectItem(entries[i], "args"));
        if (!phrase || !args) { free(args); continue; }
        hints += "- \"";
        hints += phrase->valuestring;
        hints += "\": ";
        hints += args;
        hints += "\n";
        free(args);
    }
    cJSON_Delete(root);
    return hints;
}

void learn_direct(const char *phrase, const char *tool_name, const cJSON *args,
                  const char *result_json)
{
    if (!agent_config::intent_cache_enabled() || !phrase || !result_json) return;
    const std::string clean_phrase = user_request(phrase);
    cJSON *clean_args = sanitized_action(tool_name, args);
    cJSON *result = cJSON_Parse(result_json);
    const bool ok = cJSON_IsTrue(cJSON_GetObjectItem(result, "ok"));
    const bool unfinished = cJSON_IsFalse(cJSON_GetObjectItem(result, "finished"));
    cJSON_Delete(result);
    if (clean_phrase.empty() || !clean_args || !ok || unfinished) {
        cJSON_Delete(clean_args);
        return;
    }
    Lock lock;
    if (!lock.held) { cJSON_Delete(clean_args); return; }
    Pending pending;
    pending.phrase = clean_phrase;
    pending.tool = tool_name;
    pending.args = clean_args;
    learn_locked(pending);
    cJSON_Delete(clean_args);
}

esp_err_t save_explicit(const char *phrase, const char *tool_name, const cJSON *args)
{
    if (!agent_config::intent_cache_enabled()) return ESP_ERR_INVALID_STATE;
    const std::string clean_phrase = user_request(phrase);
    cJSON *clean_args = sanitized_action(tool_name, args);
    if (clean_phrase.empty() || !clean_args) {
        cJSON_Delete(clean_args);
        return ESP_ERR_INVALID_ARG;
    }
    Lock lock;
    if (!lock.held) { cJSON_Delete(clean_args); return ESP_ERR_INVALID_STATE; }
    Pending pending;
    pending.phrase = clean_phrase;
    pending.tool = tool_name;
    pending.args = clean_args;
    const esp_err_t err = learn_locked(pending);
    cJSON_Delete(clean_args);
    return err;
}

esp_err_t replace_user_content(const std::string &content)
{
    if (content.empty() || content.size() > kMaxFileBytes) return ESP_ERR_INVALID_SIZE;
    cJSON *root = cJSON_Parse(content.c_str());
    if (!cJSON_IsObject(root) || !cJSON_IsArray(cJSON_GetObjectItem(root, "intents"))) {
        cJSON_Delete(root);
        return ESP_ERR_INVALID_ARG;
    }
    Lock lock;
    if (!lock.held) { cJSON_Delete(root); return ESP_ERR_INVALID_STATE; }
    const bool ok = save_cache(root);
    cJSON_Delete(root);
    return ok ? ESP_OK : ESP_FAIL;
}

}  // namespace intent_cache
