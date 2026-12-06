#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <exception>
#include <iostream>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <type_traits>
#include <utility>

#include "../numerical_integration_method_concept.h"
#include "numerical_integration_method_contract_tests.h"

namespace {
    using namespace celeris;
    using namespace celeris::tests;
    using namespace std::chrono_literals;
    using Timestamp = simulation::Timestamp;
    using Duration = simulation::Duration;

    struct State {
        explicit State(double input) : value(input) {}

        State(const State&) = default;
        State(State&&) = default;
        State& operator=(const State&) = delete;
        State& operator=(State&&) = delete;

        double value;
    };

    struct Rate {
        explicit Rate(double input) : value(input) {}

        Rate(const Rate&) = delete;
        Rate(Rate&&) = delete;
        Rate& operator=(const Rate&) = delete;
        Rate& operator=(Rate&&) = delete;

        double value;
    };

    /*
        Проверочная арифметика: время измеряется в секундах, Y/K различны.
        quantum=0 сохраняет double; 0<quantum<=1 округляет результат операций.
        Образцы имеют конечные представимые промежуточные значения.
        quantum — определяющая настройка, operations и флаги сбоев — технические.
    */
    class ScalarArithmetic {
    public:
        explicit ScalarArithmetic(double quantum) {
            set_quantum(quantum);
        }

        ScalarArithmetic(const ScalarArithmetic&) = delete;
        ScalarArithmetic(ScalarArithmetic&&) = delete;
        ScalarArithmetic& operator=(const ScalarArithmetic&) = delete;
        ScalarArithmetic& operator=(ScalarArithmetic&&) = delete;

        Rate make_rate(double value) {
            ++operations;
            return Rate{round(value)};
        }

        State advance(const State& state, const Rate& rate, double seconds) {
            ++operations;

            if (fail_advance) {
                fail_advance = false;
                throw std::runtime_error("Injected advance failure");
            }

            return State{round(state.value + seconds * rate.value)};
        }

        Rate combine(const Rate& left, double a, const Rate& right, double b) {
            ++operations;
            return Rate{round(a * left.value + b * right.value)};
        }

        void set_quantum(double quantum) {
            if (quantum != 0.0 &&
                !(std::isfinite(quantum) && quantum >= 1e-6 && quantum <= 1.0)) {
                throw std::invalid_argument("Invalid quantum");
            }

            m_quantum = quantum;
        }

        double quantum() const {
            return m_quantum;
        }

        std::size_t operations = 0;
        bool fail_advance = false;

    private:
        double round(double value) const {
            return m_quantum == 0.0 ? value : std::round(value / m_quantum) * m_quantum;
        }

        double m_quantum;
    };

    struct ReadOnlyArithmetic {
        Rate make_rate(double value) const {
            return Rate{value};
        }

        State advance(const State& state, const Rate& rate, double seconds) const {
            return State{state.value + seconds * rate.value};
        }

        Rate combine(const Rate& left, double a, const Rate& right, double b) const {
            return Rate{a * left.value + b * right.value};
        }
    };

    class ArithmeticView {
    public:
        explicit ArithmeticView(ScalarArithmetic& backend) : m_backend(backend) {}

        Rate make_rate(double value) {
            return m_backend.make_rate(value);
        }

        State advance(const State& state, const Rate& rate, double seconds) {
            return m_backend.advance(state, rate, seconds);
        }

    private:
        ScalarArithmetic& m_backend;
    };

    /*
        Только тестовая правая часть y'=a*y+b*t+c. Время — секунды от эпохи.
        Область образцов/стадий: |t|,|y|<=1e6, конечные |a|,|b|,|c|<=10.
        Значения параметров задаются допустимыми конструкторами/изменениями тестов.
    */
    class LinearDerivative {
    public:
        LinearDerivative(double a, double b, double c) : m_a(a), m_b(b), m_c(c) {}

        LinearDerivative(const LinearDerivative&) = delete;
        LinearDerivative(LinearDerivative&&) = delete;
        LinearDerivative& operator=(const LinearDerivative&) = delete;
        LinearDerivative& operator=(LinearDerivative&&) = delete;

        template<class Y, class K, class Arithmetic>
        static constexpr bool compatible_arithmetic() {
            return std::same_as<Y, State> && std::same_as<K, Rate> &&
                requires(Arithmetic& arithmetic, double value) {
                    { arithmetic.make_rate(value) } -> std::same_as<Rate>;
                };
        }

        template<class Arithmetic>
            requires (compatible_arithmetic<State, Rate, Arithmetic>())
        Rate operator()(Timestamp time, const State& state, Arithmetic& arithmetic) const {
            ++calls;

            if (fail_next) {
                fail_next = false;
                throw std::runtime_error("Injected equation failure");
            }

            const double seconds = simulation::to_seconds(time.time_since_epoch());
            return arithmetic.make_rate(m_a * state.value + m_b * seconds + m_c);
        }

        void set_a(double a) {
            m_a = a;
        }

        double a() const {
            return m_a;
        }

        mutable std::size_t calls = 0;
        mutable bool fail_next = false;

    private:
        double m_a;
        double m_b;
        double m_c;
    };

    class ConstantDerivative {
    public:
        explicit ConstantDerivative(double rate) : m_rate(rate) {}

        template<class Y, class K, class Arithmetic>
        static constexpr bool compatible_arithmetic() {
            return LinearDerivative::compatible_arithmetic<Y, K, Arithmetic>();
        }

        template<class Arithmetic>
        Rate operator()(Timestamp, const State&, Arithmetic& arithmetic) const {
            return arithmetic.make_rate(m_rate);
        }

    private:
        double m_rate;
    };

    double step_seconds(Timestamp from, Timestamp to, double limit) {
        // Область тестовых моделей ограничивает абсолютные времена, исключая overflow.
        const double seconds = simulation::to_seconds(to - from);
        require(std::abs(seconds) <= limit, "Unsupported numerical step");
        return seconds;
    }

    /*
        Далее — тестовые модели схем, не производственные интеграторы.
        Эйлер: одна опора, |to-s|<=limit, абсолютные времена в пределах 1e6 секунд.
        Обратное направление тоже поддерживается; равномерная сетка не требуется.
        Все арифметические операции и результаты относятся к выбранному O.
    */
    class EulerMethod {
    public:
        explicit EulerMethod(double limit) : m_limit(limit) {}

        EulerMethod(const EulerMethod&) = delete;
        EulerMethod(EulerMethod&&) = delete;
        EulerMethod& operator=(const EulerMethod&) = delete;
        EulerMethod& operator=(EulerMethod&&) = delete;

        template<class Y, class K, class Evaluator, class Arithmetic>
        static constexpr bool compatible_components() {
            return std::same_as<Y, State> && std::same_as<K, Rate> &&
                requires(Arithmetic& arithmetic, const State& state, const Rate& rate, double h) {
                    { arithmetic.advance(state, rate, h) } -> std::same_as<State>;
                };
        }

        template<class Evaluator, class Arithmetic>
            requires (compatible_components<State, Rate, Evaluator, Arithmetic>())
        State operator()(
            std::span<TrajectoryAnchor<State>> anchors,
            Timestamp to,
            Evaluator& evaluator,
            Arithmetic& arithmetic) const
        {
            require(anchors.size() == 1, "Euler expects one anchor");
            ++calls;
            const auto& start = anchors.front();
            const double h = step_seconds(start.timestamp, to, m_limit);
            const auto rate = evaluate_state_derivative<State, Rate>(
                evaluator,
                start.timestamp,
                start.state,
                arithmetic
            );
            return arithmetic.advance(start.state, rate, h);
        }

        double limit() const {
            return m_limit;
        }

        mutable std::size_t calls = 0;

    private:
        double m_limit;
    };

    /*
        RK2 средней точки. Одна опора, тот же предел шага, чётное число наносекунд
        в интервале для точной представимости времени средней стадии.
        Для обычной арифметики на гладких задачах проверяем второй порядок.
    */
    class MidpointMethod {
    public:
        explicit MidpointMethod(double limit) : m_limit(limit) {}

        template<class Y, class K, class Evaluator, class Arithmetic>
        static constexpr bool compatible_components() {
            return EulerMethod::compatible_components<Y, K, Evaluator, Arithmetic>();
        }

        template<class Evaluator, class Arithmetic>
        State operator()(
            std::span<TrajectoryAnchor<State>> anchors,
            Timestamp to,
            Evaluator& evaluator,
            Arithmetic& arithmetic) const
        {
            require(anchors.size() == 1, "RK2 expects one anchor");
            const auto& start = anchors.front();
            const double h = step_seconds(start.timestamp, to, m_limit);
            const auto duration = to - start.timestamp;
            require(duration.count() % 2 == 0, "Unrepresentable midpoint time");
            const auto first = evaluate_state_derivative<State, Rate>(
                evaluator,
                start.timestamp,
                start.state,
                arithmetic
            );
            const auto middle = arithmetic.advance(start.state, first, h / 2.0);
            const auto second = evaluate_state_derivative<State, Rate>(
                evaluator,
                start.timestamp + duration / 2,
                middle,
                arithmetic
            );
            return arithmetic.advance(start.state, second, h);
        }

    private:
        double m_limit;
    };

    /*
        AB2 с неравномерными шагами и запуском Эйлером. Одна или две опоры,
        сначала новые, затем старые в списке: to>s0>s1, 0<h,k<=limit.
        Формула: y0+h*((1+h/(2*k))*r0-h/(2*k)*r1). На старте одна опора.
    */
    class AdamsBashforthMethod {
    public:
        explicit AdamsBashforthMethod(double limit) : m_startup(limit) {}

        template<class Y, class K, class Evaluator, class Arithmetic>
        static constexpr bool compatible_components() {
            return EulerMethod::compatible_components<Y, K, Evaluator, Arithmetic>() &&
                requires(Arithmetic& arithmetic, const Rate& left, const Rate& right, double a) {
                    { arithmetic.combine(left, a, right, a) } -> std::same_as<Rate>;
                };
        }

        template<class Evaluator, class Arithmetic>
        State operator()(
            std::span<TrajectoryAnchor<State>> anchors,
            Timestamp to,
            Evaluator& evaluator,
            Arithmetic& arithmetic) const
        {
            require(!anchors.empty() && anchors.size() <= 2, "AB2 expects one or two anchors");
            require(anchors.front().timestamp < to, "AB2 expects forward propagation");

            if (anchors.size() == 1) {
                return m_startup(anchors, to, evaluator, arithmetic);
            }

            const auto& latest = anchors[0];
            const auto& previous = anchors[1];
            require(previous.timestamp < latest.timestamp, "AB2 expects newest-first history");
            const double h = step_seconds(latest.timestamp, to, m_startup.limit());
            const double k = step_seconds(previous.timestamp, latest.timestamp, m_startup.limit());
            const auto first = evaluate_state_derivative<State, Rate>(
                evaluator,
                latest.timestamp,
                latest.state,
                arithmetic
            );
            const auto second = evaluate_state_derivative<State, Rate>(
                evaluator,
                previous.timestamp,
                previous.state,
                arithmetic
            );
            const double ratio = h / (2.0 * k);
            const auto rate = arithmetic.combine(first, 1.0 + ratio, second, -ratio);
            return arithmetic.advance(latest.state, rate, h);
        }

    private:
        EulerMethod m_startup;
    };

    struct MissingPredicate {
        template<class Evaluator, class Arithmetic>
        State operator()(std::span<TrajectoryAnchor<State>>, Timestamp, Evaluator&, Arithmetic&);
    };

    struct RuntimePredicate : MissingPredicate {
        template<class Y, class K, class Evaluator, class Arithmetic>
        static bool compatible_components() {
            return true;
        }
    };

    struct NonstaticPredicate : MissingPredicate {
        template<class Y, class K, class Evaluator, class Arithmetic>
        constexpr bool compatible_components() const {
            return true;
        }
    };

    struct IntegerPredicate : MissingPredicate {
        template<class Y, class K, class Evaluator, class Arithmetic>
        static constexpr int compatible_components() {
            return 1;
        }
    };

    struct ReferencePredicate : MissingPredicate {
        static constexpr bool accepted = true;

        template<class Y, class K, class Evaluator, class Arithmetic>
        static constexpr const bool& compatible_components() {
            return accepted;
        }
    };

    struct DecliningPredicate : MissingPredicate {
        template<class Y, class K, class Evaluator, class Arithmetic>
        static constexpr bool compatible_components() {
            return false;
        }
    };

    struct ImmediatePredicate : MissingPredicate {
        template<class Y, class K, class Evaluator, class Arithmetic>
        static consteval bool compatible_components() {
            return true;
        }
    };

    struct WrongArityPredicate : MissingPredicate {
        template<class Evaluator, class Arithmetic>
        static constexpr bool compatible_components() {
            return true;
        }
    };

    struct ReferenceResult : ImmediatePredicate {
        template<class Evaluator, class Arithmetic>
        State& operator()(std::span<TrajectoryAnchor<State>>, Timestamp, Evaluator&, Arithmetic&);
    };

    struct OwningHistory : ImmediatePredicate {
        template<class Evaluator, class Arithmetic>
        State operator()(std::vector<TrajectoryAnchor<State>>, Timestamp, Evaluator&, Arithmetic&);
    };

    struct DerivativeOnlyArithmetic {
        Rate make_rate(double);
    };

    struct DecliningDerivative : LinearDerivative {
        template<class Y, class K, class Arithmetic>
        static constexpr bool compatible_arithmetic() {
            return false;
        }
    };

    struct PoisonPredicate : MissingPredicate {
        template<class Y, class K, class Evaluator, class Arithmetic>
        static constexpr bool compatible_components() {
            static_assert(sizeof(Evaluator) == 0, "R must be checked before the method hook");
            return true;
        }
    };

    template<class Method, class Evaluator, class Arithmetic>
    concept checked_call_available = requires(
        Method& method,
        std::span<TrajectoryAnchor<State>> anchors,
        Evaluator& evaluator,
        Arithmetic& arithmetic)
    {
        { integrate_state<State, Rate>(method, anchors, Timestamp{}, evaluator, arithmetic) }
            -> std::same_as<State>;
    };

    template<class Method>
    constexpr bool accepts_model = numerical_integration_method<
        Method,
        State,
        Rate,
        LinearDerivative,
        ScalarArithmetic>;

    static_assert(accepts_model<EulerMethod>);
    static_assert(accepts_model<MidpointMethod>);
    static_assert(accepts_model<AdamsBashforthMethod>);
    static_assert(accepts_model<ImmediatePredicate>);
    static_assert(!accepts_model<MissingPredicate>);
    static_assert(!accepts_model<RuntimePredicate>);
    static_assert(!accepts_model<NonstaticPredicate>);
    static_assert(!accepts_model<IntegerPredicate>);
    static_assert(!accepts_model<ReferencePredicate>);
    static_assert(!accepts_model<DecliningPredicate>);
    static_assert(!accepts_model<WrongArityPredicate>);
    static_assert(!accepts_model<ReferenceResult>);
    static_assert(!accepts_model<OwningHistory>);
    static_assert(!numerical_integration_method<
        PoisonPredicate,
        State,
        Rate,
        DecliningDerivative,
        ScalarArithmetic>);
    static_assert(integration_method_components_compatible<
        ImmediatePredicate,
        State,
        Rate,
        DecliningDerivative,
        ScalarArithmetic>);
    static_assert(!numerical_integration_method<
        ImmediatePredicate,
        State,
        Rate,
        DecliningDerivative,
        ScalarArithmetic>);
    static_assert(!numerical_integration_method<
        EulerMethod,
        State,
        Rate,
        LinearDerivative,
        DerivativeOnlyArithmetic>);
    static_assert(!numerical_integration_method<EulerMethod, State&, Rate, LinearDerivative, void>);
    static_assert(!numerical_integration_method<EulerMethod, State, void, LinearDerivative, void>);
    static_assert(!checked_call_available<DecliningPredicate, LinearDerivative, ScalarArithmetic>);
    static_assert(!checked_call_available<
        ImmediatePredicate,
        DecliningDerivative,
        ScalarArithmetic>);
    static_assert(!checked_call_available<MissingPredicate, LinearDerivative, ScalarArithmetic>);
    static_assert(!std::move_constructible<EulerMethod>);
    static_assert(!std::default_initializable<EulerMethod>);
    static_assert(!std::move_constructible<LinearDerivative>);
    static_assert(!std::move_constructible<ScalarArithmetic>);
    static_assert(!std::move_constructible<Rate>);
    static_assert(!std::is_copy_assignable_v<State>);

    bool equivalent(const State& left, const State& right) {
        return std::abs(left.value - right.value) <=
            1e-12 * std::max({1.0, std::abs(left.value), std::abs(right.value)});
    }

    LinearDerivative make_equation() {
        return LinearDerivative{1.0, 0.5, 0.25};
    }

    ScalarArithmetic make_arithmetic() {
        return ScalarArithmetic{0.0};
    }

    const std::array<NumericalIntegrationSample<State>, 6> single_samples{{
        {{{Timestamp{}, State{1.0}}}, Timestamp{1s}},
        {{{Timestamp{}, State{2.0}}}, Timestamp{1s}},
        {{{Timestamp{500ms}, State{1.0}}}, Timestamp{1s}},
        {{{Timestamp{}, State{1.0}}}, Timestamp{500ms}},
        {{{Timestamp{1s}, State{1.0}}}, Timestamp{2s}},
        {{{Timestamp{-500ms}, State{0.25}}}, Timestamp{500ms}}
    }};

    const std::array<NumericalIntegrationSample<State>, 5> history_samples{{
        {{{Timestamp{}, State{1.0}}}, Timestamp{500ms}},
        {
            {{Timestamp{1s}, State{2.0}}, {Timestamp{}, State{1.0}}},
            Timestamp{2s}
        },
        {
            {{Timestamp{1s}, State{2.0}}, {Timestamp{}, State{3.0}}},
            Timestamp{2s}
        },
        {
            {{Timestamp{1s}, State{2.0}}, {Timestamp{500ms}, State{1.0}}},
            Timestamp{1250ms}
        },
        {{{Timestamp{1s}, State{2.0}}}, Timestamp{2s}}
    }};

    template<class Method>
    void check_single_contract() {
        test_numerical_integration_method_contract<State, Rate>(
            [] { return Method{2.0}; },
            make_equation,
            make_arithmetic,
            single_samples,
            equivalent
        );
    }

    void check_multistep_contract() {
        test_numerical_integration_method_contract<State, Rate>(
            [] { return AdamsBashforthMethod{2.0}; },
            make_equation,
            make_arithmetic,
            history_samples,
            equivalent
        );
    }

    template<class Method>
    State evaluate_sample(
        Method& method,
        LinearDerivative& evaluator,
        ScalarArithmetic& arithmetic,
        const NumericalIntegrationSample<State>& sample)
    {
        auto anchors = sample.anchors;
        return integrate_state<State, Rate>(
            method,
            std::span<TrajectoryAnchor<State>>(anchors),
            sample.to,
            evaluator,
            arithmetic
        );
    }

    void check_known_schemes() {
        LinearDerivative exponential(1.0, 0.0, 0.0);
        ScalarArithmetic arithmetic(0.0);
        EulerMethod euler(2.0);
        MidpointMethod midpoint(2.0);
        AdamsBashforthMethod ab2(2.0);
        require(
            evaluate_sample(euler, exponential, arithmetic, single_samples[0]).value == 2.0,
            "Euler did not execute its stated formula"
        );
        require(
            evaluate_sample(midpoint, exponential, arithmetic, single_samples[0]).value == 2.5,
            "RK2 did not evaluate its intermediate trial state"
        );
        const std::array expected{1.5, 4.5, 3.5, 2.5625, 4.0};

        for (std::size_t i = 0; i < expected.size(); ++i) {
            const auto actual = evaluate_sample(ab2, exponential, arithmetic, history_samples[i]);
            require(
                actual.value == expected[i],
                "AB2 ignored history, unequal steps or startup"
            );
        }

        LinearDerivative time_dependent(0.0, 2.0, 0.0);
        require(
            evaluate_sample(midpoint, time_dependent, arithmetic, single_samples[0]).value == 2.0,
            "RK2 evaluated the derivative at an incorrect stage time"
        );
    }

    template<class Method>
    double exponential_error(int steps) {
        Method method(1.0);
        LinearDerivative evaluator(1.0, 0.0, 0.0);
        ScalarArithmetic arithmetic(0.0);
        const Duration step = Duration{1s} / steps;
        double value = 1.0;

        for (int i = 0; i < steps; ++i) {
            const Timestamp from{step * i};
            std::array<TrajectoryAnchor<State>, 1> anchors{{{from, State{value}}}};
            const auto result = integrate_state<State, Rate>(
                method,
                anchors,
                from + step,
                evaluator,
                arithmetic
            );
            value = result.value;
        }

        return std::abs(value - std::exp(1.0));
    }

    void check_declared_accuracy() {
        const double euler_ratio = exponential_error<EulerMethod>(8) /
            exponential_error<EulerMethod>(16);
        const double midpoint_ratio = exponential_error<MidpointMethod>(8) /
            exponential_error<MidpointMethod>(16);
        require(euler_ratio > 1.7 && euler_ratio < 2.1, "Euler lost first-order convergence");
        require(midpoint_ratio > 3.4 && midpoint_ratio < 4.2, "RK2 lost second-order convergence");
    }

    void check_dependency_switching() {
        test_numerical_integration_dependencies_contract<State, Rate>(
            [] { return EulerMethod{2.0}; },
            make_equation,
            make_arithmetic,
            [] { return ConstantDerivative{3.0}; },
            make_arithmetic,
            single_samples,
            equivalent
        );
        test_numerical_integration_dependencies_contract<State, Rate>(
            [] { return MidpointMethod{2.0}; },
            make_equation,
            make_arithmetic,
            make_equation,
            [] { return ScalarArithmetic{0.5}; },
            single_samples,
            equivalent
        );
        test_numerical_integration_dependencies_contract<State, Rate>(
            [] { return AdamsBashforthMethod{2.0}; },
            make_equation,
            make_arithmetic,
            [] { return ConstantDerivative{-1.0}; },
            [] { return ReadOnlyArithmetic{}; },
            history_samples,
            equivalent
        );
    }

    void check_configuration_changes() {
        EulerMethod method(2.0);
        auto evaluator = make_equation();
        auto arithmetic = make_arithmetic();
        const auto& sample = single_samples[2];
        const double initial = evaluate_sample(method, evaluator, arithmetic, sample).value;
        evaluator.set_a(2.0);
        const double changed = evaluate_sample(method, evaluator, arithmetic, sample).value;
        require(initial == 1.75 && changed == 2.25, "Method kept results of old equation settings");
        arithmetic.set_quantum(1.0);
        require(
            evaluate_sample(method, evaluator, arithmetic, sample).value == 3.0,
            "Method ignored an in-place arithmetic change"
        );
        evaluator.set_a(1.0);
        arithmetic.set_quantum(0.0);
        require(
            evaluate_sample(method, evaluator, arithmetic, sample).value == initial,
            "Restoring dependency settings did not restore the numerical result"
        );
    }

    void check_views_and_const_objects() {
        const MidpointMethod method(2.0);
        const LinearDerivative evaluator(1.0, 0.0, 0.0);
        ScalarArithmetic backend(0.0);
        ArithmeticView view(backend);
        auto anchors = single_samples[0].anchors;
        const auto result = integrate_state<State, Rate>(
            method,
            anchors,
            single_samples[0].to,
            evaluator,
            view
        );
        require(result.value == 2.5, "Focused capability view changed RK2");
        require(backend.operations == 4 && evaluator.calls == 2, "Dependencies were not shared");

        const EulerMethod euler(2.0);
        const ReadOnlyArithmetic arithmetic;
        const auto next = integrate_state<State, Rate>(
            euler,
            anchors,
            single_samples[0].to,
            evaluator,
            arithmetic
        );
        require(next.value == 2.0, "Const-compatible dependencies were rejected or changed");
        static_assert(numerical_integration_method<
            const EulerMethod,
            State,
            Rate,
            const LinearDerivative,
            const ReadOnlyArithmetic>);
    }

    class ConsumingEuler : public EulerMethod {
    public:
        ConsumingEuler() : EulerMethod(2.0) {}

        template<class Evaluator, class Arithmetic>
        State operator()(
            std::span<TrajectoryAnchor<State>> anchors,
            Timestamp to,
            Evaluator& evaluator,
            Arithmetic& arithmetic) const
        {
            auto result = EulerMethod::operator()(anchors, to, evaluator, arithmetic);
            anchors.front().state.value = -1000.0;
            anchors.front().timestamp = Timestamp::min();
            return result;
        }
    };

    void check_consumable_working_sets() {
        test_numerical_integration_method_contract<State, Rate>(
            [] { return ConsumingEuler{}; },
            make_equation,
            make_arithmetic,
            single_samples,
            equivalent
        );
        require(single_samples[0].anchors[0].state.value == 1.0, "Fixture changed sample values");
    }

    /*
        Метод с собственной заданной базой: пустая история, постоянная R,
        y(to)=2+to_seconds(to)*R(0,2). Поддерживает |to|<=1 секунды.
        Это проверяет отсутствие обязательного числа/направления опор в базе.
    */
    struct OriginMethod {
        template<class Y, class K, class Evaluator, class Arithmetic>
        static constexpr bool compatible_components() {
            return EulerMethod::compatible_components<Y, K, Evaluator, Arithmetic>() &&
                std::same_as<std::remove_cv_t<Evaluator>, ConstantDerivative>;
        }

        template<class Arithmetic>
        State operator()(
            std::span<TrajectoryAnchor<State>> anchors,
            Timestamp to,
            ConstantDerivative& evaluator,
            Arithmetic& arithmetic) const
        {
            require(anchors.empty(), "Origin method expects empty history");
            const State initial(2.0);
            const auto rate = evaluate_state_derivative<State, Rate>(
                evaluator,
                Timestamp{},
                initial,
                arithmetic
            );
            return arithmetic.advance(initial, rate, step_seconds(Timestamp{}, to, 1.0));
        }
    };

    void check_model_specific_domains() {
        const std::array<NumericalIntegrationSample<State>, 2> empty_history{{
            {{}, Timestamp{1s}},
            {{}, Timestamp{-500ms}}
        }};
        test_numerical_integration_method_contract<State, Rate>(
            [] { return OriginMethod{}; },
            [] { return ConstantDerivative{3.0}; },
            make_arithmetic,
            empty_history,
            equivalent
        );
        static_assert(numerical_integration_method<
            OriginMethod,
            State,
            Rate,
            ConstantDerivative,
            ScalarArithmetic>);
        static_assert(!accepts_model<OriginMethod>);

        EulerMethod euler(2.0);
        LinearDerivative evaluator(1.0, 0.0, 0.0);
        auto arithmetic = make_arithmetic();
        const NumericalIntegrationSample<State> backward{
            {{Timestamp{1s}, State{2.0}}},
            Timestamp{500ms}
        };
        require(
            evaluate_sample(euler, evaluator, arithmetic, backward).value == 1.0,
            "Contract imposed forward direction on a bidirectional method"
        );
        AdamsBashforthMethod ab2(2.0);
        auto unsupported = history_samples[1].anchors;
        std::swap(unsupported[0].timestamp, unsupported[1].timestamp);
        expect_exception<ContractViolation>(
            [&] {
                (void)integrate_state<State, Rate>(
                    ab2,
                    unsupported,
                    Timestamp{2s},
                    evaluator,
                    arithmetic
                );
            },
            "AB2 did not enforce its declared history ordering"
        );
    }

    struct DualArithmetic {
        Rate derivative(const State& state) const {
            return Rate{state.value};
        }

        double derivative(double state) const {
            return state;
        }

        State advance(const State& state, const Rate& rate, double h) const {
            return State{state.value + h * rate.value};
        }

        double advance(double state, double rate, double h) const {
            return state + h * rate;
        }
    };

    struct DualDerivative {
        template<class Y, class K, class Arithmetic>
        static constexpr bool compatible_arithmetic() {
            return requires(Arithmetic& arithmetic, const Y& state) {
                { arithmetic.derivative(state) } -> std::same_as<K>;
            };
        }

        template<class Y, class Arithmetic>
        auto operator()(Timestamp, const Y& state, Arithmetic& arithmetic) const {
            return arithmetic.derivative(state);
        }
    };

    struct GenericEuler {
        template<class Y, class K, class Evaluator, class Arithmetic>
        static constexpr bool compatible_components() {
            return requires(Arithmetic& arithmetic, const Y& state, const K& rate, double h) {
                { arithmetic.advance(state, rate, h) } -> std::same_as<Y>;
            };
        }

        // auto-тело намеренно без requires: предикат обязан отсечь его до инстанцирования.
        template<class Y, class Evaluator, class Arithmetic>
        auto operator()(
            std::span<TrajectoryAnchor<Y>> anchors,
            Timestamp to,
            Evaluator& evaluator,
            Arithmetic& arithmetic) const
        {
            require(anchors.size() == 1, "Generic Euler expects one anchor");
            const auto& first = anchors.front();
            const auto rate = evaluator(first.timestamp, first.state, arithmetic);
            return arithmetic.advance(first.state, rate, step_seconds(first.timestamp, to, 2.0));
        }
    };

    struct UnsupportedState {};

    static_assert(numerical_integration_method<
        GenericEuler,
        State,
        Rate,
        DualDerivative,
        DualArithmetic>);
    static_assert(numerical_integration_method<
        GenericEuler,
        double,
        double,
        DualDerivative,
        DualArithmetic>);
    static_assert(!numerical_integration_method<
        GenericEuler,
        State,
        double,
        DualDerivative,
        DualArithmetic>);
    static_assert(!numerical_integration_method<
        GenericEuler,
        double,
        Rate,
        DualDerivative,
        DualArithmetic>);
    static_assert(!numerical_integration_method<
        GenericEuler,
        UnsupportedState,
        Rate,
        DualDerivative,
        DualArithmetic>);
    static_assert(!numerical_integration_method<
        GenericEuler,
        State,
        Rate,
        LinearDerivative,
        DerivativeOnlyArithmetic>);

    void check_type_dependent_compatibility() {
        test_numerical_integration_method_contract<State, Rate>(
            [] { return GenericEuler{}; },
            [] { return DualDerivative{}; },
            [] { return DualArithmetic{}; },
            single_samples,
            equivalent
        );
        const std::array<NumericalIntegrationSample<double>, 2> scalar_samples{{
            {{{Timestamp{}, 1.0}}, Timestamp{1s}},
            {{{Timestamp{}, 3.0}}, Timestamp{500ms}}
        }};
        test_numerical_integration_method_contract<double, double>(
            [] { return GenericEuler{}; },
            [] { return DualDerivative{}; },
            [] { return DualArithmetic{}; },
            scalar_samples
        );
    }

    struct PinnedState {
        explicit PinnedState(double input) : value(input) {}

        PinnedState(const PinnedState&) = delete;
        PinnedState(PinnedState&&) = delete;
        PinnedState& operator=(const PinnedState&) = delete;
        PinnedState& operator=(PinnedState&&) = delete;

        double value;
    };

    struct NoArithmetic {};

    struct PinnedDerivative {
        template<class Y, class K, class Arithmetic>
        static constexpr bool compatible_arithmetic() {
            return std::same_as<Y, PinnedState> && std::same_as<K, Rate>;
        }

        Rate operator()(Timestamp, const PinnedState& state, NoArithmetic&) const {
            return Rate{state.value};
        }
    };

    struct PinnedMethod {
        template<class Y, class K, class Evaluator, class Arithmetic>
        static constexpr bool compatible_components() {
            return std::same_as<Y, PinnedState> && std::same_as<K, Rate> &&
                std::same_as<Evaluator, PinnedDerivative> &&
                std::same_as<Arithmetic, NoArithmetic>;
        }

        PinnedState operator()(
            std::span<TrajectoryAnchor<PinnedState>> anchors,
            Timestamp to,
            PinnedDerivative& evaluator,
            NoArithmetic& arithmetic) const
        {
            require(anchors.size() == 1, "Pinned method expects one anchor");
            const auto& first = anchors.front();
            const auto rate = evaluate_state_derivative<PinnedState, Rate>(
                evaluator,
                first.timestamp,
                first.state,
                arithmetic
            );
            const double h = step_seconds(first.timestamp, to, 2.0);
            return PinnedState{first.state.value + h * rate.value};
        }
    };

    void check_minimal_value_requirements() {
        std::array<TrajectoryAnchor<PinnedState>, 1> anchors{{{Timestamp{}, PinnedState{2.0}}}};
        PinnedMethod method;
        PinnedDerivative evaluator;
        NoArithmetic arithmetic;
        const auto result = integrate_state<PinnedState, Rate>(
            method,
            anchors,
            Timestamp{500ms},
            evaluator,
            arithmetic
        );
        require(result.value == 3.0, "Contract required copying or moving Y/K");
        static_assert(!std::move_constructible<PinnedState>);
        static_assert(!std::default_initializable<PinnedState>);
    }

    void check_failure_recovery() {
        EulerMethod method(2.0);
        auto evaluator = make_equation();
        auto arithmetic = make_arithmetic();
        const auto& sample = single_samples[0];
        const auto expected = evaluate_sample(method, evaluator, arithmetic, sample);
        evaluator.fail_next = true;
        expect_exception<std::runtime_error>(
            [&] { (void)evaluate_sample(method, evaluator, arithmetic, sample); },
            "Equation exception did not reach the caller"
        );
        arithmetic.fail_advance = true;
        expect_exception<std::runtime_error>(
            [&] { (void)evaluate_sample(method, evaluator, arithmetic, sample); },
            "Arithmetic exception did not reach the caller"
        );
        require(
            evaluator.a() == 1.0 && arithmetic.quantum() == 0.0 && method.limit() == 2.0,
            "A failure changed defining configurations"
        );
        require(
            equivalent(evaluate_sample(method, evaluator, arithmetic, sample), expected),
            "Method did not recover after a dependency exception"
        );
    }

    class FailingMethod : public ConsumingEuler {
    public:
        template<class Evaluator, class Arithmetic>
        State operator()(
            std::span<TrajectoryAnchor<State>> anchors,
            Timestamp to,
            Evaluator& evaluator,
            Arithmetic& arithmetic)
        {
            auto result = ConsumingEuler::operator()(anchors, to, evaluator, arithmetic);

            if (fail_next) {
                fail_next = false;
                throw std::runtime_error("Injected method failure after consuming history");
            }

            return result;
        }

        bool fail_next = false;
    };

    void check_method_failure_recovery() {
        FailingMethod method;
        auto evaluator = make_equation();
        auto arithmetic = make_arithmetic();
        const auto& sample = single_samples[0];
        const auto expected = evaluate_sample(method, evaluator, arithmetic, sample);
        method.fail_next = true;
        expect_exception<std::runtime_error>(
            [&] { (void)evaluate_sample(method, evaluator, arithmetic, sample); },
            "Method exception did not reach the caller"
        );
        require(
            equivalent(evaluate_sample(method, evaluator, arithmetic, sample), expected),
            "Method did not recover after consuming history and throwing"
        );
        require(sample.anchors.front().state.value == 1.0, "Failed call changed stored samples");
    }

    class CounterMethod : public EulerMethod {
    public:
        CounterMethod() : EulerMethod(2.0) {}

        template<class Evaluator, class Arithmetic>
        State operator()(
            std::span<TrajectoryAnchor<State>> anchors,
            Timestamp to,
            Evaluator& evaluator,
            Arithmetic& arithmetic)
        {
            const auto result = EulerMethod::operator()(anchors, to, evaluator, arithmetic);
            return State{result.value + static_cast<double>(m_count++)};
        }

    private:
        std::size_t m_count = 0;
    };

    class CacheIgnoresAnchors : public EulerMethod {
    public:
        CacheIgnoresAnchors() : EulerMethod(2.0) {}

        template<class Evaluator, class Arithmetic>
        State operator()(
            std::span<TrajectoryAnchor<State>> anchors,
            Timestamp to,
            Evaluator& evaluator,
            Arithmetic& arithmetic)
        {
            if (!m_to || *m_to != to) {
                m_value = EulerMethod::operator()(anchors, to, evaluator, arithmetic).value;
                m_to = to;
            }

            return State{m_value};
        }

    private:
        std::optional<Timestamp> m_to;
        double m_value = 0.0;
    };

    class CacheIgnoresOlderAnchors : public AdamsBashforthMethod {
    public:
        CacheIgnoresOlderAnchors() : AdamsBashforthMethod(2.0) {}

        template<class Evaluator, class Arithmetic>
        State operator()(
            std::span<TrajectoryAnchor<State>> anchors,
            Timestamp to,
            Evaluator& evaluator,
            Arithmetic& arithmetic)
        {
            const auto& first = anchors.front();

            if (!m_to || *m_to != to || m_size != anchors.size() ||
                m_from != first.timestamp || m_state != first.state.value) {
                const auto result = AdamsBashforthMethod::operator()(
                    anchors,
                    to,
                    evaluator,
                    arithmetic
                );
                m_value = result.value;
                m_to = to;
                m_from = first.timestamp;
                m_state = first.state.value;
                m_size = anchors.size();
            }

            return State{m_value};
        }

    private:
        std::optional<Timestamp> m_to;
        Timestamp m_from;
        double m_state = 0.0;
        double m_value = 0.0;
        std::size_t m_size = 0;
    };

    class CacheIgnoresDependencies : public EulerMethod {
    public:
        CacheIgnoresDependencies() : EulerMethod(2.0) {}

        template<class Evaluator, class Arithmetic>
        State operator()(
            std::span<TrajectoryAnchor<State>> anchors,
            Timestamp to,
            Evaluator& evaluator,
            Arithmetic& arithmetic)
        {
            const auto& first = anchors.front();

            if (!m_to || *m_to != to || m_from != first.timestamp || m_state != first.state.value) {
                m_value = EulerMethod::operator()(anchors, to, evaluator, arithmetic).value;
                m_to = to;
                m_from = first.timestamp;
                m_state = first.state.value;
            }

            return State{m_value};
        }

    private:
        std::optional<Timestamp> m_to;
        Timestamp m_from;
        double m_state = 0.0;
        double m_value = 0.0;
    };

    class MutatesEquation : public EulerMethod {
    public:
        MutatesEquation() : EulerMethod(2.0) {}

        State operator()(
            std::span<TrajectoryAnchor<State>> anchors,
            Timestamp to,
            LinearDerivative& evaluator,
            ScalarArithmetic& arithmetic) const
        {
            auto result = EulerMethod::operator()(anchors, to, evaluator, arithmetic);
            evaluator.set_a(evaluator.a() + 1.0);
            return result;
        }
    };

    class MutatesArithmetic : public EulerMethod {
    public:
        MutatesArithmetic() : EulerMethod(2.0) {}

        State operator()(
            std::span<TrajectoryAnchor<State>> anchors,
            Timestamp to,
            LinearDerivative& evaluator,
            ScalarArithmetic& arithmetic) const
        {
            auto result = EulerMethod::operator()(anchors, to, evaluator, arithmetic);
            arithmetic.set_quantum(0.5);
            return result;
        }
    };

    template<class Method>
    void reject_history_violation() {
        expect_exception<ContractViolation>(
            [] {
                test_numerical_integration_method_contract<State, Rate>(
                    [] { return Method{}; },
                    make_equation,
                    make_arithmetic,
                    single_samples,
                    equivalent
                );
            },
            "Contract suite accepted a method violating history independence"
        );
    }

    void reject_partial_history_cache() {
        expect_exception<ContractViolation>(
            [] {
                test_numerical_integration_method_contract<State, Rate>(
                    [] { return CacheIgnoresOlderAnchors{}; },
                    make_equation,
                    make_arithmetic,
                    history_samples,
                    equivalent
                );
            },
            "Contract suite accepted a method ignoring older anchors in its cache key"
        );
    }

    void reject_stale_dependencies() {
        // При фиксированных зависимостях этот кэш корректно различает все образцы.
        test_numerical_integration_method_contract<State, Rate>(
            [] { return CacheIgnoresDependencies{}; },
            make_equation,
            make_arithmetic,
            single_samples,
            equivalent
        );
        expect_exception<ContractViolation>(
            [] {
                test_numerical_integration_dependencies_contract<State, Rate>(
                    [] { return CacheIgnoresDependencies{}; },
                    make_equation,
                    make_arithmetic,
                    [] { return ConstantDerivative{3.0}; },
                    make_arithmetic,
                    single_samples,
                    equivalent
                );
            },
            "Contract suite accepted cached results from another equation"
        );
        expect_exception<ContractViolation>(
            [] {
                test_numerical_integration_dependencies_contract<State, Rate>(
                    [] { return CacheIgnoresDependencies{}; },
                    make_equation,
                    make_arithmetic,
                    make_equation,
                    [] { return ScalarArithmetic{0.5}; },
                    single_samples,
                    equivalent
                );
            },
            "Contract suite accepted cached results from another arithmetic"
        );
    }

    struct SharedState {
        explicit SharedState(double input) : value(std::make_shared<double>(input)) {}

        explicit SharedState(std::shared_ptr<double> input) : value(std::move(input)) {}

        SharedState(const SharedState& other) : value(std::make_shared<double>(*other.value)) {}

        SharedState(SharedState&&) = default;
        SharedState& operator=(const SharedState&) = delete;
        SharedState& operator=(SharedState&&) = delete;

        std::shared_ptr<double> value;
    };

    struct SharedDerivative {
        template<class Y, class K, class Arithmetic>
        static constexpr bool compatible_arithmetic() {
            return std::same_as<Y, SharedState> && std::same_as<K, Rate>;
        }

        Rate operator()(Timestamp, const SharedState&, NoArithmetic&) const {
            return Rate{1.0};
        }
    };

    class AliasingMethod {
    public:
        template<class Y, class K, class Evaluator, class Arithmetic>
        static constexpr bool compatible_components() {
            return std::same_as<Y, SharedState> && std::same_as<K, Rate> &&
                std::same_as<Evaluator, SharedDerivative> &&
                std::same_as<Arithmetic, NoArithmetic>;
        }

        SharedState operator()(
            std::span<TrajectoryAnchor<SharedState>> anchors,
            Timestamp to,
            SharedDerivative& evaluator,
            NoArithmetic& arithmetic)
        {
            require(anchors.size() == 1, "Aliasing test expects one anchor");
            const auto& first = anchors.front();
            const auto rate = evaluate_state_derivative<SharedState, Rate>(
                evaluator,
                first.timestamp,
                first.state,
                arithmetic
            );
            *m_value = *first.state.value + step_seconds(first.timestamp, to, 2.0) * rate.value;
            return SharedState{m_value};
        }

    private:
        std::shared_ptr<double> m_value = std::make_shared<double>(0.0);
    };

    void reject_result_aliasing() {
        const std::array<NumericalIntegrationSample<SharedState>, 2> samples{{
            {{{Timestamp{}, SharedState{1.0}}}, Timestamp{1s}},
            {{{Timestamp{}, SharedState{3.0}}}, Timestamp{1s}}
        }};
        expect_exception<ContractViolation>(
            [&] {
                test_numerical_integration_method_contract<SharedState, Rate>(
                    [] { return AliasingMethod{}; },
                    [] { return SharedDerivative{}; },
                    [] { return NoArithmetic{}; },
                    samples,
                    [](const SharedState& left, const SharedState& right) {
                        return *left.value == *right.value;
                    }
                );
            },
            "Contract suite accepted overwritten previously returned states"
        );
    }

    void reject_empty_fixture() {
        expect_exception<std::invalid_argument>(
            [] {
                test_numerical_integration_method_contract<State, Rate>(
                    [] { return EulerMethod{2.0}; },
                    make_equation,
                    make_arithmetic,
                    {},
                    equivalent
                );
            },
            "Contract suite accepted an empty sample set"
        );
        expect_exception<std::invalid_argument>(
            [] {
                test_numerical_integration_dependencies_contract<State, Rate>(
                    [] { return EulerMethod{2.0}; },
                    make_equation,
                    make_arithmetic,
                    make_equation,
                    make_arithmetic,
                    {},
                    equivalent
                );
            },
            "Dependency suite accepted an empty sample set"
        );
    }
}

int main() {
    const std::array tests{
        std::pair{"Euler method contract", &check_single_contract<EulerMethod>},
        std::pair{"Runge-Kutta midpoint contract", &check_single_contract<MidpointMethod>},
        std::pair{"multistep method contract", &check_multistep_contract},
        std::pair{"known schemes, trial states and stage times", &check_known_schemes},
        std::pair{"declared first and second order accuracy", &check_declared_accuracy},
        std::pair{"switch dependency types and configurations", &check_dependency_switching},
        std::pair{"change dependency settings in place", &check_configuration_changes},
        std::pair{"focused views and const objects", &check_views_and_const_objects},
        std::pair{"consumable working anchor sets", &check_consumable_working_sets},
        std::pair{"model-specific empty and backward history", &check_model_specific_domains},
        std::pair{
            "compatibility depends on state and rate types",
            &check_type_dependent_compatibility
        },
        std::pair{"immovable state and derivative", &check_minimal_value_requirements},
        std::pair{"dependency exception recovery", &check_failure_recovery},
        std::pair{"method exception after consuming history", &check_method_failure_recovery},
        std::pair{"rejects call-count-dependent results", &reject_history_violation<CounterMethod>},
        std::pair{"rejects cache ignoring anchors", &reject_history_violation<CacheIgnoresAnchors>},
        std::pair{"rejects cache ignoring older anchors", &reject_partial_history_cache},
        std::pair{"rejects cache ignoring dependency changes", &reject_stale_dependencies},
        std::pair{"rejects equation mutation", &reject_history_violation<MutatesEquation>},
        std::pair{"rejects arithmetic mutation", &reject_history_violation<MutatesArithmetic>},
        std::pair{"rejects overwritten returned states", &reject_result_aliasing},
        std::pair{"rejects empty fixtures", &reject_empty_fixture}
    };
    int failures = 0;

    for (const auto& [name, test] : tests) {
        try {
            test();
            std::cout << "PASS: " << name << '\n';
        } catch (const std::exception& error) {
            ++failures;
            std::cerr << "FAIL: " << name << ": " << error.what() << '\n';
        } catch (...) {
            ++failures;
            std::cerr << "FAIL: " << name << ": unknown exception\n";
        }
    }

    return failures == 0 ? 0 : 1;
}
