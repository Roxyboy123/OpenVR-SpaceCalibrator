#pragma once

#include "configuration_data_versions.h"

#include <string>

namespace spacecal::config {

inline constexpr glz::opts k_READ_OPTIONS {
    .comments = true,
    .error_on_unknown_keys = false,
    .error_on_missing_keys = false,
    .error_on_const_read = false
};

inline constexpr glz::opts k_WRITE_OPTIONS {
    .comments = true,
    .error_on_unknown_keys = false,
    .prettify = true,
    .indentation_char = ' ',
    .indentation_width = 4,
    .error_on_missing_keys = false,
    .error_on_const_read = false,
};

// The settings as the text for their file. It's read back before it's handed out: a number that isn't one
// (not-a-number, infinity) is written as null, and null can't be read as a number. At the next start the whole file
// would count as unreadable, and every setting and the calibration would start over. On failure, `error` says why
inline bool toCheckedText(const versioned::Configuration_Latest& config, std::string& content, std::string& error)
{
    content.clear();
    const glz::error_ctx written = glz::write<glz::set_json<k_WRITE_OPTIONS>()>(config, content);
    if (written.ec != glz::error_code::none) {
        error = "couldn't be written";
        return false;
    }
    versioned::Configuration_Latest check;
    const glz::error_ctx readBack = glz::read<glz::set_json<k_READ_OPTIONS>()>(check, content, glz::context {});
    if (readBack.ec != glz::error_code::none) {
        error = "couldn't be read again, most likely because of a number that isn't finite: " + glz::format_error(readBack, content);
        return false;
    }
    return true;
}

}
