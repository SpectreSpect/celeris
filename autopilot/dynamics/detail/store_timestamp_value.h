#pragma once

#include <map>
#include <utility>

#include "../clock.h"

namespace celeris::detail {
    template<class Y>
    void store_timestamp_value(
        std::map<simulation::Timestamp, Y>& values,
        simulation::Timestamp timestamp,
        Y&& value)
    {
        auto [it, inserted] = values.try_emplace(timestamp, std::move(value));

        if (inserted) {
            return;
        }

        /*
            Готовим новый узел до удаления старого. Карты используют одинаковый
            аллокатор, перенос узла не выделяет память, а сравнение целочисленных
            отметок времени не бросает. Присваивание Y здесь не требуется.
        */
        std::map<simulation::Timestamp, Y> replacement;
        replacement.emplace(timestamp, std::move(value));
        auto node = replacement.extract(replacement.begin());

        const auto next = values.erase(it);
        values.insert(next, std::move(node));
    }
}
