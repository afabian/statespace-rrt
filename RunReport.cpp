#include "RunReport.h"

#include <cstdio>
#include <fstream>

namespace {

void writeRows(std::ofstream& out, const std::string& caption,
               const std::vector<ReportRow>& rows) {
    if (rows.empty()) {
        return;
    }
    out << "<h2>" << reportEscape(caption) << "</h2>\n<table>\n";
    for (size_t i = 0; i < rows.size(); i++) {
        out << "<tr><th>" << reportEscape(rows[i].label) << "</th><td>"
            << reportEscape(rows[i].value) << "</td></tr>\n";
    }
    out << "</table>\n";
}

// Enough styling that the tables are readable and the path column lines up.  Inline, because a
// report that depends on a stylesheet alongside it stops working the moment it is moved.
const char* STYLE =
    "body { font: 14px/1.5 system-ui, sans-serif; margin: 2em auto; max-width: 60em;"
    " color: #222; }\n"
    "h1 { font-size: 1.5em; margin-bottom: 0.2em; }\n"
    "h2 { font-size: 1.1em; margin-top: 1.6em; border-bottom: 1px solid #ddd;"
    " padding-bottom: 0.2em; }\n"
    "table { border-collapse: collapse; }\n"
    "th, td { text-align: left; padding: 0.15em 1.2em 0.15em 0; vertical-align: top; }\n"
    "th { font-weight: 600; color: #555; white-space: nowrap; }\n"
    "pre { background: #f6f6f6; padding: 0.8em; overflow-x: auto; font-size: 12px; }\n"
    "ol { font-family: ui-monospace, monospace; font-size: 12px; }\n";

}

std::string reportEscape(const std::string& text) {
    std::string out;
    out.reserve(text.size());
    for (size_t i = 0; i < text.size(); i++) {
        switch (text[i]) {
            case '&': out += "&amp;"; break;
            case '<': out += "&lt;"; break;
            case '>': out += "&gt;"; break;
            case '"': out += "&quot;"; break;
            case '\'': out += "&#39;"; break;
            default: out += text[i]; break;
        }
    }
    return out;
}

bool reportWrite(const std::string& filename, const std::string& title,
                 const std::vector<ReportRow>& settings,
                 const std::vector<ReportRow>& results,
                 const std::vector<std::string>& path_rows,
                 const std::string& scenario_text,
                 std::string* error) {

    std::ofstream out(filename.c_str());
    if (!out) {
        if (error != nullptr) *error = "cannot write " + filename;
        return false;
    }

    out << "<!doctype html>\n<html lang=\"en\">\n<head>\n<meta charset=\"utf-8\">\n"
        << "<title>" << reportEscape(title) << "</title>\n<style>\n" << STYLE << "</style>\n"
        << "</head>\n<body>\n<h1>" << reportEscape(title) << "</h1>\n";

    writeRows(out, "Result", results);
    writeRows(out, "Settings", settings);

    if (!path_rows.empty()) {
        out << "<h2>Final path</h2>\n<ol>\n";
        for (size_t i = 0; i < path_rows.size(); i++) {
            out << "<li>" << reportEscape(path_rows[i]) << "</li>\n";
        }
        out << "</ol>\n";
    }
    else {
        out << "<h2>Final path</h2>\n<p>The goal was not reached.</p>\n";
    }

    if (!scenario_text.empty()) {
        out << "<h2>Scenario</h2>\n<pre>" << reportEscape(scenario_text) << "</pre>\n";
    }

    out << "</body>\n</html>\n";
    out.close();

    if (!out) {
        if (error != nullptr) *error = "failed writing " + filename;
        return false;
    }
    return true;
}
