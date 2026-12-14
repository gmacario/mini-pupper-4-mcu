#pragma once

#include <cstring>

namespace subagent_monitor {

inline bool is_subagent_request(const char *session_id, const char *source_chat_id,
                                const char *source_cap)
{
    return session_id && source_chat_id && source_chat_id[0] && source_cap &&
        std::strstr(session_id, ":subagent_") &&
        std::strcmp(source_cap, "cap_agent_mgr") == 0;
}

inline const char *parent_chat_for_pwa(const char *source_chat_id, const char *session_id)
{
    return source_chat_id && source_chat_id[0] ? source_chat_id : session_id ? session_id : "";
}

}  // namespace subagent_monitor
