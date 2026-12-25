#include "registry.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
using namespace corobot;

void check(bool ok, const char* msg) { if (!ok) throw std::runtime_error(msg); }

template<class Error, class Fn>
void rejects(Fn fn)
{
    try { fn(); } catch (const Error&) { return; }
    throw std::runtime_error("Expected exception");
}
}

int main()
{
    try {
        DeviceRegistry reg;
        register_builtin_controls(reg);
        check(reg.control_types() == std::vector<std::string>({"channel_mapper", "identity"}), "Controls mismatch");
        rejects<std::invalid_argument>([&] { reg.register_robot("", [](const ComponentSpec&) { return nullptr; }); });
        rejects<std::invalid_argument>([&] { (void)reg.create_robot({"missing", "id", "{}"}); });

        FeatureMap f{{"arm.pos", {ScalarType::Float64, {}, "rad"}}};
        auto id = reg.create_control({"identity", "", "{}"}, f, f);
        check(std::abs(std::get<double>(id->process({{"arm.pos", 0.5}}).at("arm.pos")) - 0.5) < 1e-12, "Identity failed");
        auto cm = reg.create_control(
            {"channel_mapper", "", R"({"mappings":[{"source":"arm.pos","target":"arm.pos","scale":2.0,"offset":0.1}]})"},
            f, f);
        check(std::abs(std::get<double>(cm->process({{"arm.pos", 0.5}}).at("arm.pos")) - 1.1) < 1e-12, "Mapper failed");
        std::cout << "PASS registry\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
