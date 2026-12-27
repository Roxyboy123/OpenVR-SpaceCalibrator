#pragma once

#include <fmt/args.h>
#include <fmt/format.h>

#include <exception>
#include <string>

namespace spacecal {
// Fills the placeholders of a translated text. A text with a placeholder that doesn't fit, such as a lone "{" or a
// "{2}" too many, is returned as it was written. Formatting it ended the app, and the window's title is one of these
template <typename... Args>
std::string formatOrAsWritten(const std::string& text, const Args&... args)
{
    try {
        return ::fmt::vformat(text, ::fmt::make_format_args(args...));
    } catch (const std::exception&) {
        return text;
    }
}
}
