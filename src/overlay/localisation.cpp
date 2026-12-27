#include "localisation.h"
#include "configuration.h"
#include "log.h"
#include "platform.h"
#include "util.h"

#include <optional>

BEGIN_EXTERNAL_HEADERS
#include <filesystem>
#include <glaze/glaze.hpp>
END_EXTERNAL_HEADERS

namespace spacecal {

// enum -> string mapping
// clang-format off
#define LOCALE_LIST \
    X(System,                 "system") \
    X(English_UK,             "en_GB") \
    X(English_US,             "en_US") \
    X(French,                 "fr") \
    X(Italian,                "it") \
    X(German,                 "de") \
    X(Dutch,                  "nl") \
    X(Spanish_Spain,          "es_ES") \
    X(Spanish_LatinAmerica,   "es_US") \
    X(Danish,                 "da") \
    X(Swedish,                "sv") \
    X(Finnish,                "fi") \
    X(Norwegian,              "no") \
    X(Bulgarian,              "bg") \
    X(Polish,                 "pl") \
    X(Czech,                  "cs") \
    X(Greek,                  "el") \
    X(Hungarian,              "hu") \
    X(Portuguese_Portugal,    "pt_PT") \
    X(Portuguese_Brazil,      "pt_BR") \
    X(Romanian,               "ro") \
    X(Russian,                "ru") \
    X(Turkish,                "tr") \
    X(Ukrainian,              "uk") \
    X(Chinese_Simplified,     "zh_HANS") \
    X(Chinese_Traditional,    "zh_HANT") \
    X(Japanese,               "ja") \
    X(Korean,                 "ko") \
    X(Thai,                   "th") \
    X(Vietnamese,             "vi")
// clang-format on

LocalisationManager* LocalisationManager::m_instance = nullptr;

void LocalisationManager::init()
{
    if (m_instance != nullptr) {
        LOG_FATAL("Tried creating LocalisationManager more than once! Breaking singleton. Aborting...");
        return;
    }
    m_instance = this;

    m_nativeLanguageNames.clear();

    // config will be valid by this point, so we can read it
    m_selectedLocale = getLocaleFromRegionString(ConfigurationManager::getInstance()->getConfiguration()->ui_locale);
    if (m_selectedLocale == Locale::System) {
        m_selectedLocale = estimateSystemLocale();
    }

    loadLocalisationStrings(m_selectedLocale);

    // build native tongue locale name list
    LOG_INFO("Building native locale name table...");
#define X(enum_val, str_val) loadNativeNameForLocale(Locale::enum_val, str_val);
    LOCALE_LIST
#undef X
    m_nativeLanguageNames[Locale::System] = m_nativeLanguageNames[estimateSystemLocale()];
}

bool LocalisationManager::setLocale(const Locale locale)
{
    if (locale == Locale::System) {
        m_selectedLocale = estimateSystemLocale();
    } else {
        m_selectedLocale = locale;
    }
    return loadLocalisationStrings(m_selectedLocale);
}

std::string LocalisationManager::getString(const std::string& input) const
{
    if (m_localisedStrings.contains(input)) {
        return m_localisedStrings.at(input);
    }

    LOG_WARN("String \"{0}\" was not defined in a localisation file. Falling back to input key.", input.c_str());

    return input;
}

bool LocalisationManager::loadLocalisationStrings(const Locale locale)
{
    // To load locale strings we first:
    //   - Unload all existing locales
    //   - Load the en_GB locale
    //   - If the locale is not en_GB, load the desired locale, replacing all entries with the new data. This enables english fallback strings

    m_localisedStrings.clear();

    Locale targetLocale = locale;
    if (locale == Locale::System) {
        targetLocale = estimateSystemLocale();
    }

    bool result = loadLocaleFromFile(Locale::English_UK);
    if (locale != Locale::English_UK) {
        result |= loadLocaleFromFile(locale);
    }

    return result;
}

static std::optional<glz::generic::object_t> readLocaleFile(const std::string& regionCode)
{
    const std::filesystem::path path = util::getSpaceCalibratorLangsDir() / (regionCode + ".json");
    const auto content = util::readFile(path);
    if (!content) {
        LOG_WARNING("The locale file \"{0}\" doesn't exist or couldn't be read.", util::toUtf8(path));
        return std::nullopt;
    }
    glz::generic json {};
    const glz::error_ctx jsonError = glz::read_jsonc(json, *content);
    if (jsonError.ec != glz::error_code::none) {
        LOG_WARNING("Failed to parse JSON for locale file \"{0}\". {1}.", util::toUtf8(path), glz::format_error(jsonError, *content));
        return std::nullopt;
    }
    if (!json.is_object() || json.empty()) {
        LOG_WARNING("Failed to parse JSON for locale file \"{0}\". Expected a JSON object with strings.", util::toUtf8(path));
        return std::nullopt;
    }
    return std::move(json.get_object());
}

bool LocalisationManager::loadLocaleFromFile(const Locale locale)
{
    const std::string regionCode = getLocaleAsRegionString(locale);
    const auto strings = readLocaleFile(regionCode);
    if (!strings)
        return false;

    for (const auto& [key, value] : *strings) {
        if (key.empty() || !value.is_string()) {
            LOG_WARNING("Ignoring \"{0}\" in the locale file for {1}, as only strings with a key can be used.", key, regionCode);
            continue;
        }
        m_localisedStrings[key] = value.get_string();
    }
    LOG_INFO("Loaded the locale file for {0}...", regionCode);
    return true;
}

void LocalisationManager::loadNativeNameForLocale(const Locale locale, const std::string& regionCode)
{
    if (locale == Locale::System || locale == Locale::Count) {
        return;
    }

    // fallback to the loaded locale string
    const std::string expectedKey = "languages_" + regionCode;
    m_nativeLanguageNames[locale] = getString(expectedKey);

    // not every language is translated yet
    std::error_code ec;
    if (!std::filesystem::exists(util::getSpaceCalibratorLangsDir() / (regionCode + ".json"), ec))
        return;
    const auto strings = readLocaleFile(regionCode);
    if (!strings)
        return;
    const auto name = strings->find(expectedKey);
    if (name != strings->end() && name->second.is_string())
        m_nativeLanguageNames[locale] = name->second.get_string();
    else
        LOG_WARNING("Key \"{0}\" missing or invalid type in the locale file for {1}.", expectedKey, regionCode);
}

std::string LocalisationManager::getNativeTongueLocaleName(const Locale locale) const
{
    auto it = m_nativeLanguageNames.find(locale);
    if (it != m_nativeLanguageNames.end()) {
        return it->second;
    }
    if (locale == Locale::Count) {
#if _DEBUG
        return "cc_CC";
#else
        return "English (UK)";
#endif
    }
#if _DEBUG
    return "xx_XX";
#else
    return "English (UK)";
#endif
}

std::string LocalisationManager::getLocaleAsRegionString(const Locale locale) const
{
    switch (locale) {
#define X(enum_val, str_val) \
    case Locale::enum_val:   \
        return str_val;
        LOCALE_LIST
#undef X
    case Locale::Count:
#if _DEBUG
        return "cc_CC";
#else
        return "en_GB";
#endif
    }
#if _DEBUG
    return "xx_XX";
#else
    return "en_GB";
#endif
}

const Locale LocalisationManager::getLocaleFromRegionString(const std::string& szLocale) const
{
#define X(enum_val, str_val) \
    if (szLocale == str_val) \
        return Locale::enum_val;
    LOCALE_LIST
#undef X

    return Locale::System;
}
}
