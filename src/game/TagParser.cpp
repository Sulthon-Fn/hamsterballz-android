#include "game/TagParser.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <sstream>

#if defined(HAMSTERBALL_HAS_SDL3)
#include <SDL3/SDL_error.h>
#include <SDL3/SDL_iostream.h>
#include <SDL3/SDL_stdinc.h>
#endif

namespace hb::game {

namespace {

std::string to_upper_ascii(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        out.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
    }
    return out;
}

std::string_view trim_view(std::string_view s) {
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front())) != 0) {
        s.remove_prefix(1);
    }
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back())) != 0) {
        s.remove_suffix(1);
    }
    return s;
}

bool is_tag_name_char(char c) {
    const unsigned char u = static_cast<unsigned char>(c);
    return std::isalnum(u) != 0 || c == '_' || c == '-';
}

}  // namespace

std::string TagParser::strip_star_comments(std::string_view text) {
    std::string out;
    out.reserve(text.size());

    size_t i = 0;
    while (i < text.size()) {
        if (text[i] == '*') {
            const size_t close = text.find('*', i + 1);
            if (close != std::string_view::npos) {
                i = close + 1;
                continue;
            }
        }
        out.push_back(text[i]);
        ++i;
    }
    return out;
}

std::vector<TagNode> TagParser::parse_tags(std::string_view input) {
    std::vector<TagNode> nodes;
    size_t pos = 0;

    while (pos < input.size()) {
        const size_t lt = input.find('<', pos);
        if (lt == std::string_view::npos) {
            break;
        }

        // Skip XML comments <!-- ... -->
        if (lt + 3 < input.size() && input.substr(lt, 4) == "<!--") {
            const size_t end_comment = input.find("-->", lt + 4);
            pos = (end_comment == std::string_view::npos) ? input.size() : (end_comment + 3);
            continue;
        }

        // Skip closing tags or declarations/processing instructions at top level.
        if (lt + 1 >= input.size() || input[lt + 1] == '/' || input[lt + 1] == '!' ||
            input[lt + 1] == '?') {
            pos = lt + 1;
            continue;
        }

        const size_t gt = input.find('>', lt + 1);
        if (gt == std::string_view::npos) {
            break;
        }

        std::string_view raw_name = trim_view(input.substr(lt + 1, gt - (lt + 1)));
        size_t name_end = 0;
        while (name_end < raw_name.size() && is_tag_name_char(raw_name[name_end])) {
            ++name_end;
        }
        if (name_end == 0) {
            pos = gt + 1;
            continue;
        }

        const std::string tag_upper = to_upper_ascii(raw_name.substr(0, name_end));
        const std::string close_needle = "</" + tag_upper + ">";

        // Case-insensitive search for matching </TAG> from gt + 1.
        size_t body_start = gt + 1;
        size_t close_pos = std::string_view::npos;
        size_t search = body_start;
        while (search < input.size()) {
            const size_t cand = input.find('<', search);
            if (cand == std::string_view::npos) {
                break;
            }
            if (cand + 1 < input.size() && input[cand + 1] == '/') {
                const size_t close_gt = input.find('>', cand + 2);
                if (close_gt != std::string_view::npos) {
                    const std::string_view cand_name =
                        trim_view(input.substr(cand + 2, close_gt - (cand + 2)));
                    if (to_upper_ascii(cand_name) == tag_upper) {
                        close_pos = cand;
                        pos = close_gt + 1;
                        break;
                    }
                    search = close_gt + 1;
                    continue;
                }
            }
            search = cand + 1;
        }

        if (close_pos == std::string_view::npos) {
            pos = gt + 1;
            continue;
        }

        const std::string_view body_view = trim_view(input.substr(body_start, close_pos - body_start));
        nodes.push_back(TagNode{tag_upper, std::string(body_view)});
    }

    return nodes;
}

std::optional<std::string> TagParser::find_child_value(const std::vector<TagNode>& children,
                                                       std::string_view tag_name_upper) {
    const std::string needle = to_upper_ascii(tag_name_upper);
    for (const auto& node : children) {
        if (node.name == needle) {
            return node.body;
        }
    }
    return std::nullopt;
}

bool TagParser::load_text_file(const std::string& path,
                               std::string& out_text,
                               std::string& error_out) {
    out_text.clear();
#if defined(HAMSTERBALL_HAS_SDL3)
    size_t byte_size = 0;
    void* raw = SDL_LoadFile(path.c_str(), &byte_size);
    if (raw == nullptr) {
        error_out = std::string("SDL_LoadFile failed for '") + path + "': " + SDL_GetError();
        return false;
    }
    out_text.assign(static_cast<const char*>(raw), byte_size);
    SDL_free(raw);
    return true;
#else
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs.is_open()) {
        error_out = "Could not open text file: " + path;
        return false;
    }
    std::ostringstream oss;
    oss << ifs.rdbuf();
    out_text = oss.str();
    return true;
#endif
}

}  // namespace hb::game
