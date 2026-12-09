#include <catch2/catch_test_macros.hpp>

#include <string_view>

#include <fc/version.hpp>

TEST_CASE("flight_core reports a version", "[version]") {
    const std::string_view version{fc::version()};
    CHECK_FALSE(version.empty());
    CHECK(version.find('.') != std::string_view::npos);
}
