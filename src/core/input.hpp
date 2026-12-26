#pragma once

#include <charconv>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>

namespace robot {

// Consume the entire field. from_chars does not depend on the system locale.
template<class T>
T parse_number(std::string_view token, const std::string& field,
               T low = std::numeric_limits<T>::lowest(),
               T high = std::numeric_limits<T>::max()) {
    auto text = token;
    if (text.starts_with('+') && !text.starts_with("+-")) text.remove_prefix(1);
    T value{};
    const auto [end, err] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (err != std::errc{} || end != text.data() + text.size() ||
        !std::isfinite(value) || value < low || value > high) {
        throw std::invalid_argument("Invalid " + field + ": " + std::string(token));
    }
    return value;
}

} // namespace robot
