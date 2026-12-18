#include "Scenario.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <fstream>
#include <sstream>
#include <sys/stat.h>

namespace {

std::string trim(const std::string& text) {
    size_t begin = text.find_first_not_of(" \t\r\n");
    size_t end = text.find_last_not_of(" \t\r\n");
    std::string result = "";
    if (begin != std::string::npos) {
        result = text.substr(begin, end - begin + 1);
    }
    return result;
}

// Everything from an unquoted # to the end of the line is a comment.
std::string stripComment(const std::string& line) {
    bool quoted = false;
    size_t cut = line.size();
    for (size_t i = 0; i < line.size() && cut == line.size(); i++) {
        if (line[i] == '"') {
            quoted = !quoted;
        }
        else if (line[i] == '#' && !quoted) {
            cut = i;
        }
    }
    return line.substr(0, cut);
}

size_t indentOf(const std::string& line) {
    size_t spaces = 0;
    while (spaces < line.size() && line[spaces] == ' ') {
        spaces++;
    }
    return spaces;
}

std::string unquote(const std::string& value) {
    std::string result = value;
    if (result.size() >= 2 && result[0] == '"' && result[result.size() - 1] == '"') {
        result = result.substr(1, result.size() - 2);
    }
    return result;
}

std::string directoryOf(const std::string& path) {
    size_t slash = path.find_last_of('/');
    return slash == std::string::npos ? std::string(".") : path.substr(0, slash);
}

std::string lineError(const std::string& filename, size_t line_number, const std::string& what) {
    std::ostringstream text;
    text << filename << ":" << line_number << ": " << what;
    return text.str();
}

}

bool Scenario::load(const std::string& filename, std::string* error) {
    values.clear();
    read.clear();
    name = "";
    statespace = "";
    map = "";
    file = filename;

    std::ifstream input(filename.c_str());
    if (!input) {
        if (error != nullptr) *error = "cannot open " + filename;
        return false;
    }

    // One entry per open nesting level, so a key's full name is the stack joined with dots.
    std::vector<std::pair<size_t, std::string>> open_sections;
    std::string line;
    size_t line_number = 0;
    bool ok = true;

    while (ok && std::getline(input, line)) {
        line_number++;
        std::string content = stripComment(line);
        if (trim(content).empty()) {
            continue;
        }

        size_t indent = indentOf(content);
        if (indent % 2 != 0) {
            if (error != nullptr) {
                *error = lineError(filename, line_number, "indent is not a multiple of two spaces");
            }
            ok = false;
            break;
        }

        // Close any section the indent has stepped back out of.
        while (!open_sections.empty() && open_sections[open_sections.size() - 1].first >= indent) {
            open_sections.pop_back();
        }
        if (indent != open_sections.size() * 2) {
            if (error != nullptr) {
                *error = lineError(filename, line_number, "indent does not line up with any section");
            }
            ok = false;
            break;
        }

        std::string body = trim(content);
        size_t colon = body.find(':');
        if (colon == std::string::npos) {
            if (error != nullptr) {
                *error = lineError(filename, line_number, "expected 'key:' or 'key: value'");
            }
            ok = false;
            break;
        }

        std::string key = trim(body.substr(0, colon));
        std::string value = trim(body.substr(colon + 1));
        if (key.empty()) {
            if (error != nullptr) *error = lineError(filename, line_number, "empty key");
            ok = false;
            break;
        }

        std::string full = "";
        for (size_t i = 0; i < open_sections.size(); i++) {
            full += open_sections[i].second + ".";
        }
        full += key;

        if (value.empty()) {
            open_sections.push_back(std::make_pair(indent, key));
        }
        else {
            if (values.find(full) != values.end()) {
                if (error != nullptr) {
                    *error = lineError(filename, line_number, "'" + full + "' is set twice");
                }
                ok = false;
                break;
            }
            values[full] = unquote(value);
        }
    }

    if (ok) {
        // These three are what every scenario must say, whatever its state space.
        name = text("name", "");
        statespace = text("statespace", "");
        std::string map_name = text("map", "");
        if (name.empty() || statespace.empty() || map_name.empty()) {
            if (error != nullptr) {
                *error = filename + ": needs name, statespace and map at the top level";
            }
            ok = false;
        }
        else {
            // Relative to the scenario file, which is what "next to the map it uses" means.
            map = map_name[0] == '/' ? map_name : directoryOf(filename) + "/" + map_name;
        }
    }

    return ok;
}

std::vector<std::string> Scenario::discover(const std::string& root) {
    std::vector<std::string> found;
    std::vector<std::string> pending;
    pending.push_back(root);

    // Breadth first over the tree, bounded by the queue emptying.  Scenario trees are shallow and
    // small, so no depth limit is needed beyond that.
    while (!pending.empty()) {
        std::string directory = pending[pending.size() - 1];
        pending.pop_back();

        DIR* handle = opendir(directory.c_str());
        if (handle == nullptr) {
            continue;
        }
        struct dirent* entry = nullptr;
        while ((entry = readdir(handle)) != nullptr) {
            std::string entry_name = entry->d_name;
            if (entry_name == "." || entry_name == "..") {
                continue;
            }
            std::string full = directory + "/" + entry_name;
            struct stat info;
            if (stat(full.c_str(), &info) != 0) {
                continue;
            }
            if (S_ISDIR(info.st_mode)) {
                pending.push_back(full);
            }
            else if (entry_name.size() > 4
                  && entry_name.compare(entry_name.size() - 4, 4, ".yml") == 0) {
                found.push_back(full);
            }
        }
        closedir(handle);
    }

    std::sort(found.begin(), found.end());
    return found;
}

bool Scenario::has(const std::string& key) const {
    return values.find(key) != values.end();
}

double Scenario::number(const std::string& key, double fallback) const {
    read[key] = true;
    std::map<std::string, std::string>::const_iterator at = values.find(key);
    double result = fallback;
    if (at != values.end()) {
        char* end = nullptr;
        double parsed = strtod(at->second.c_str(), &end);
        if (end != at->second.c_str()) {
            result = parsed;
        }
    }
    return result;
}

std::string Scenario::text(const std::string& key, const std::string& fallback) const {
    read[key] = true;
    std::map<std::string, std::string>::const_iterator at = values.find(key);
    return at == values.end() ? fallback : at->second;
}

bool Scenario::flag(const std::string& key, bool fallback) const {
    read[key] = true;
    std::map<std::string, std::string>::const_iterator at = values.find(key);
    bool result = fallback;
    if (at != values.end()) {
        result = at->second == "true" || at->second == "yes" || at->second == "1";
    }
    return result;
}

std::vector<std::string> Scenario::unreadKeys() const {
    std::vector<std::string> unread;
    for (std::map<std::string, std::string>::const_iterator at = values.begin();
         at != values.end(); ++at) {
        if (read.find(at->first) == read.end()) {
            unread.push_back(at->first);
        }
    }
    return unread;
}
