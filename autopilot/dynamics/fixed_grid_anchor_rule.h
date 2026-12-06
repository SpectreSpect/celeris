#pragma once

#include <concepts>
#include <cstddef>
#include <stdexcept>
#include <type_traits>

#include "trajectory_anchor_rule_concept.h"

namespace celeris {
    /*
        Причинное правило истории на фиксированной сетке origin + k*step, k>=0.
        Конструктор требует step>0 и max_anchors>0; иначе std::invalid_argument.
        По умолчанию выбирается одна опора, сохраняя одношаговое разбиение.
        Начало и шаг не меняются при добавлении заданных значений.

        При t<=origin возвращается std::nullopt: вычислитель использует свою
        постоянную базу. При t>origin выбираются до max_anchors ближайших СТРОГО
        левых точек объединения сетки и dom(D), от новой к старой. История включает
        первую встреченную заданную точку или origin и на ней заканчивается.
        Более старые состояния не переносятся через эту границу. Заданные точки
        до origin не вытесняют origin. Само D(t) обслуживает внешний адаптер.
        Расстояния между соседними точками (включая t) не превышают step, но могут
        различаться: старт, событие или запрос между узлами дают неполный шаг.
        Совместимость с переносом учитывает и эти шаги, и короткую историю.

        Для правила допустим любой D. Выбор зависит только от конфигурации,
        времени и заданных данных левее t. Поэтому is_causal=true. Возврат
        заданной точки завершает цепочку; иначе уменьшается индекс узла сетки,
        пока не будет достигнут origin. Все цепочки конечны и направлены влево.
        Допустимость полученных состояний для переноса проверяет композиция.

        Правило не сохраняет view, не меняет источник или своё состояние.
        На запрос приходится O(k) арифметики/памяти для k возвращённых опор
        и один at_or_before для t>origin. Вся цепочка до базы заранее не строится.
        Исключения чтения D передаются наружу и не меняют последующие ответы.
        Значения Y нужны только представлению источника для возврата записи.
        Поддерживается весь Timestamp, включая min/max, без округления времени
        через double и без знакового переполнения разности t-origin.
    */
    class FixedGridAnchorRule {
    public:
        using Timestamp = simulation::Timestamp;
        using Duration = simulation::Duration;

        static constexpr bool is_causal = true;

        FixedGridAnchorRule(Timestamp origin, Duration step, std::size_t max_anchors = 1)
            :   m_origin(origin),
                m_step(step),
                m_max_anchors(max_anchors)
        {
            if (step <= Duration::zero()) {
                throw std::invalid_argument("Fixed grid step must be positive");
            }

            if (max_anchors == 0) {
                throw std::invalid_argument("Fixed grid history size must be positive");
            }
        }

        [[nodiscard]]
        Timestamp origin() const noexcept {
            return m_origin;
        }

        [[nodiscard]]
        Duration step() const noexcept {
            return m_step;
        }

        [[nodiscard]]
        std::size_t max_anchors() const noexcept {
            return m_max_anchors;
        }

        template<std::copy_constructible Y>
        [[nodiscard]]
        TrajectoryAnchorPlan operator()(
            Timestamp timestamp,
            const PrescribedValuesViewInterface<Y>& values) const
        {
            if (timestamp <= m_origin) {
                return std::nullopt;
            }

            const auto prescribed = values.at_or_before(timestamp - Duration{1});
            std::vector<Timestamp> anchors;

            while (timestamp > m_origin && anchors.size() < m_max_anchors) {
                const auto grid = grid_before(timestamp);

                if (prescribed && prescribed->first >= grid) {
                    anchors.push_back(prescribed->first);
                    break;
                }

                anchors.push_back(grid);
                timestamp = grid;
            }

            return anchors;
        }

    private:
        // Предусловие timestamp>origin обеспечивает grid>=origin и безопасное вычитание.
        Timestamp grid_before(Timestamp timestamp) const noexcept {
            using Rep = Duration::rep;
            using UnsignedRep = std::make_unsigned_t<Rep>;

            /*
                Беззнаковая разность точно представляет положительное смещение,
                даже когда оно не помещается в Rep. Остаток меньше положительного
                шага, а расстояние до предыдущего узла не превышает step.
            */
            const auto elapsed =
                static_cast<UnsignedRep>(timestamp.time_since_epoch().count()) -
                static_cast<UnsignedRep>(m_origin.time_since_epoch().count());
            const auto remainder = elapsed % static_cast<UnsignedRep>(m_step.count());
            const Rep distance = remainder == 0 ? m_step.count() : static_cast<Rep>(remainder);
            return timestamp - Duration{distance};
        }

        Timestamp m_origin;
        Duration m_step;
        std::size_t m_max_anchors;
    };
}
