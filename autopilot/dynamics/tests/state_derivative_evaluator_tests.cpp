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
#include <stdexcept>
#include <utility>

#include "../state_derivative_evaluator_concept.h"
#include "state_derivative_evaluator_contract_tests.h"

namespace {
    using namespace celeris;
    using namespace celeris::tests;
    using namespace std::chrono_literals;
    using Timestamp = simulation::Timestamp;

    struct State {
        explicit State(double input) : value(input) {}

        State(const State&) = default;
        State(State&&) = default;
        State& operator=(const State&) = delete;
        State& operator=(State&&) = delete;

        mutable double value;
    };

    struct Rate {
        explicit Rate(double input) : value(input) {}

        Rate(const Rate&) = delete;
        Rate(Rate&&) = default;
        Rate& operator=(const Rate&) = delete;
        Rate& operator=(Rate&&) = delete;

        double value;
    };

    /*
        Представление скалярной арифметики с явно заданным округлением после
        каждой операции. quantum=0 — обычный double; иначе 1e-6<=quantum<=1.
        В образцах все промежуточные значения конечны и деление представимо.
        Квант — логическая конфигурация; число операций — технический счётчик.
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

        double add(double left, double right) {
            ++operations;
            return round(left + right);
        }

        double multiply(double left, double right) {
            ++operations;
            return round(left * right);
        }

        void set_quantum(double quantum) {
            if (quantum != 0.0 &&
                !(std::isfinite(quantum) && quantum >= 1e-6 && quantum <= 1.0)) {
                throw std::invalid_argument("Invalid arithmetic quantum");
            }

            m_quantum = quantum;
        }

        [[nodiscard]]
        double quantum() const noexcept {
            return m_quantum;
        }

        std::size_t operations = 0;

    private:
        double round(double value) const {
            return m_quantum == 0.0 ? value : std::round(value / m_quantum) * m_quantum;
        }

        double m_quantum;
    };

    class ArithmeticView {
    public:
        explicit ArithmeticView(ScalarArithmetic& backend) : m_backend(backend) {}

        double add(double left, double right) {
            return m_backend.add(left, right);
        }

        double multiply(double left, double right) {
            return m_backend.multiply(left, right);
        }

    private:
        ScalarArithmetic& m_backend;
    };

    struct ReadOnlyArithmetic {
        double add(double left, double right) const {
            return left + right;
        }

        double multiply(double left, double right) const {
            return left * right;
        }
    };

    /*
        Тестовая правая часть y'=a*y+b*t+c, t в секундах относительно эпохи.
        |y|<=1e6, весь Timestamp; допустимые конечные |a|,|b|,|c|<=10.
        Вычисление выполняется в заявленной скалярной арифметике с её округлением.
        Y/K различны.
        Уравнения знают только add/multiply и не зависят от устройства backend-а.
    */
    class AffineDerivative {
    public:
        AffineDerivative(double a, double b, double c) : m_a(a), m_b(b), m_c(c) {}

        AffineDerivative(const AffineDerivative&) = delete;
        AffineDerivative(AffineDerivative&&) = delete;
        AffineDerivative& operator=(const AffineDerivative&) = delete;
        AffineDerivative& operator=(AffineDerivative&&) = delete;

        template<class Y, class K, class Arithmetic>
        [[nodiscard]]
        static constexpr bool compatible_arithmetic() {
            return std::same_as<Y, State> && std::same_as<K, Rate> &&
                requires(Arithmetic& arithmetic, double left, double right) {
                    { arithmetic.add(left, right) } -> std::same_as<double>;
                    { arithmetic.multiply(left, right) } -> std::same_as<double>;
                };
        }

        template<class Arithmetic>
            requires (compatible_arithmetic<State, Rate, Arithmetic>())
        Rate operator()(Timestamp time, const State& state, Arithmetic& arithmetic) const {
            const double seconds = simulation::to_seconds(time.time_since_epoch());
            const double from_state = arithmetic.multiply(m_a, state.value);
            const double from_time = arithmetic.multiply(m_b, seconds);
            return Rate{arithmetic.add(arithmetic.add(from_state, from_time), m_c)};
        }

    private:
        double m_a;
        double m_b;
        double m_c;
    };

    struct MissingOperations {};

    struct AddOnly {
        double add(double, double);
    };

    struct WrongOperationResult {
        double add(double, double);

        float multiply(double, double);
    };

    struct MissingPredicate {
        template<class Arithmetic>
        Rate operator()(Timestamp, const State&, Arithmetic&) const;
    };

    struct RuntimePredicate : MissingPredicate {
        template<class Y, class K, class Arithmetic>
        static bool compatible_arithmetic() {
            return true;
        }
    };

    struct NonstaticPredicate : MissingPredicate {
        template<class Y, class K, class Arithmetic>
        constexpr bool compatible_arithmetic() const {
            return true;
        }
    };

    struct IntegerPredicate : MissingPredicate {
        template<class Y, class K, class Arithmetic>
        static constexpr int compatible_arithmetic() {
            return 1;
        }
    };

    struct DecliningPredicate : MissingPredicate {
        template<class Y, class K, class Arithmetic>
        static constexpr bool compatible_arithmetic() {
            return false;
        }
    };

    struct ReferencePredicate : MissingPredicate {
        static constexpr bool accepted = true;

        template<class Y, class K, class Arithmetic>
        static constexpr const bool& compatible_arithmetic() {
            return accepted;
        }
    };

    struct ImmediatePredicate : MissingPredicate {
        template<class Y, class K, class Arithmetic>
        static consteval bool compatible_arithmetic() {
            return true;
        }
    };

    struct ReferenceResult : ImmediatePredicate {
        template<class Arithmetic>
        Rate& operator()(Timestamp, const State&, Arithmetic&) const;
    };

    struct MutableInput : ImmediatePredicate {
        template<class Arithmetic>
        Rate operator()(Timestamp, State&, Arithmetic&) const;
    };

    struct LegacyPredicate : MissingPredicate {
        template<class Arithmetic>
        static constexpr bool compatible_arithmetic() {
            return true;
        }
    };

    template<class Evaluator, class Arithmetic>
    concept checked_call_available = requires(
        Evaluator& evaluator,
        const State& state,
        Arithmetic& arithmetic)
    {
        { evaluate_state_derivative<State, Rate>(evaluator, Timestamp{}, state, arithmetic) }
            -> std::same_as<Rate>;
    };

    static_assert(state_derivative_evaluator<AffineDerivative, State, Rate, ScalarArithmetic>);
    static_assert(state_derivative_evaluator<const AffineDerivative, State, Rate, ArithmeticView>);
    static_assert(state_derivative_evaluator<
        AffineDerivative,
        State,
        Rate,
        const ReadOnlyArithmetic>);
    static_assert(!state_derivative_evaluator<
        AffineDerivative,
        State,
        Rate,
        const ScalarArithmetic>);
    static_assert(!derivative_arithmetic_compatible<
        AffineDerivative,
        State,
        Rate,
        MissingOperations>);
    static_assert(!derivative_arithmetic_compatible<AffineDerivative, State, Rate, AddOnly>);
    static_assert(!derivative_arithmetic_compatible<
        AffineDerivative,
        State,
        Rate,
        WrongOperationResult>);
    static_assert(!derivative_arithmetic_compatible<
        MissingPredicate,
        State,
        Rate,
        ScalarArithmetic>);
    static_assert(!derivative_arithmetic_compatible<
        RuntimePredicate,
        State,
        Rate,
        ScalarArithmetic>);
    static_assert(!derivative_arithmetic_compatible<
        NonstaticPredicate,
        State,
        Rate,
        ScalarArithmetic>);
    static_assert(!derivative_arithmetic_compatible<
        IntegerPredicate,
        State,
        Rate,
        ScalarArithmetic>);
    static_assert(!derivative_arithmetic_compatible<
        ReferencePredicate,
        State,
        Rate,
        ScalarArithmetic>);
    static_assert(!derivative_arithmetic_compatible<
        DecliningPredicate,
        State,
        Rate,
        ScalarArithmetic>);
    static_assert(derivative_arithmetic_compatible<
        ImmediatePredicate,
        State,
        Rate,
        ScalarArithmetic>);
    static_assert(!derivative_arithmetic_compatible<
        LegacyPredicate,
        State,
        Rate,
        ScalarArithmetic>);
    static_assert(!derivative_arithmetic_compatible<
        AffineDerivative,
        State,
        double,
        ScalarArithmetic>);
    static_assert(!derivative_arithmetic_compatible<
        AffineDerivative,
        double,
        Rate,
        ScalarArithmetic>);
    static_assert(!state_derivative_evaluator<ReferenceResult, State, Rate, ScalarArithmetic>);
    static_assert(!state_derivative_evaluator<MutableInput, State, Rate, ScalarArithmetic>);
    static_assert(!state_derivative_evaluator<AffineDerivative, State&, Rate, ScalarArithmetic>);
    static_assert(!state_derivative_evaluator<AffineDerivative, State, void, ScalarArithmetic>);
    static_assert(!checked_call_available<AffineDerivative, AddOnly>);
    static_assert(!checked_call_available<MissingPredicate, ScalarArithmetic>);
    static_assert(!checked_call_available<DecliningPredicate, ScalarArithmetic>);
    static_assert(!checked_call_available<LegacyPredicate, ScalarArithmetic>);
    static_assert(!std::default_initializable<AffineDerivative>);
    static_assert(!std::move_constructible<AffineDerivative>);
    static_assert(!std::default_initializable<ScalarArithmetic>);
    static_assert(!std::move_constructible<ScalarArithmetic>);
    static_assert(!std::is_copy_assignable_v<State>);
    static_assert(!std::copy_constructible<Rate>);

    const std::array<StateDerivativeSample<State>, 8> samples{{
        {Timestamp{500ms}, State{0.25}},
        {Timestamp{}, State{0.0}},
        {Timestamp{}, State{2.0}},
        {Timestamp{-1s}, State{2.0}},
        {Timestamp{1s}, State{-2.0}},
        {Timestamp{250ms}, State{4.0}},
        {Timestamp::min(), State{1.0}},
        {Timestamp::max(), State{1.0}}
    }};

    bool equivalent(const Rate& left, const Rate& right) {
        return std::abs(left.value - right.value) <=
            1e-12 * std::max({1.0, std::abs(left.value), std::abs(right.value)});
    }

    bool same_state(const State& left, const State& right) {
        return left.value == right.value;
    }

    AffineDerivative make_equation() {
        return AffineDerivative{1.5, 0.5, 0.25};
    }

    void check_declared_compatibility() {
        require(
            AffineDerivative::compatible_arithmetic<State, Rate, ScalarArithmetic>() &&
                AffineDerivative::compatible_arithmetic<State, Rate, ArithmeticView>(),
            "Equation rejected a supported capability representation"
        );
        require(
            !AffineDerivative::compatible_arithmetic<State, Rate, AddOnly>() &&
                !AffineDerivative::compatible_arithmetic<State, Rate, MissingOperations>(),
            "Equation accepted missing operations"
        );
    }

    void check_known_derivatives() {
        auto evaluator = make_equation();
        ScalarArithmetic arithmetic(0.0);
        const std::array expected{0.875, 0.25, 3.25, 2.75, -2.25, 6.375};

        for (std::size_t i = 0; i < expected.size(); ++i) {
            const auto actual = evaluate_state_derivative<State, Rate>(
                evaluator,
                samples[i].timestamp,
                samples[i].state,
                arithmetic
            );
            require(actual.value == expected[i], "Derivative does not match the stated equation");
        }
    }

    void check_equation_contract() {
        for (double quantum : {0.0, 0.5}) {
            test_state_derivative_evaluator_contract<State, Rate>(
                make_equation,
                [quantum] { return ScalarArithmetic{quantum}; },
                samples,
                equivalent,
                same_state
            );
        }
    }

    struct ScalingArithmetic {
        Rate scale(const State& state, double coefficient) const {
            return Rate{coefficient * state.value};
        }

        double scale(double state, double coefficient) const {
            return coefficient * state;
        }
    };

    class ScalingDerivative {
    public:
        explicit ScalingDerivative(double coefficient) : m_coefficient(coefficient) {}

        template<class Y, class K, class Arithmetic>
        static constexpr bool compatible_arithmetic() {
            return requires(Arithmetic& arithmetic, const Y& state, double coefficient) {
                { arithmetic.scale(state, coefficient) } -> std::same_as<K>;
            };
        }

        /*
            Намеренно оставляем тело с auto без собственного requires: для
            неподходящих типов концепт должен отвергнуть предикат до попытки
            вывести результат и инстанцировать это тело.
        */
        template<class Input, class Arithmetic>
        auto operator()(Timestamp, const Input& state, Arithmetic& arithmetic) const {
            return arithmetic.scale(state, m_coefficient);
        }

    private:
        double m_coefficient;
    };

    struct UnsupportedState {};

    static_assert(derivative_arithmetic_compatible<
        ScalingDerivative,
        State,
        Rate,
        ScalingArithmetic>);
    static_assert(derivative_arithmetic_compatible<
        ScalingDerivative,
        double,
        double,
        ScalingArithmetic>);
    static_assert(!derivative_arithmetic_compatible<
        ScalingDerivative,
        State,
        double,
        ScalingArithmetic>);
    static_assert(!derivative_arithmetic_compatible<
        ScalingDerivative,
        double,
        Rate,
        ScalingArithmetic>);
    static_assert(!state_derivative_evaluator<
        ScalingDerivative,
        UnsupportedState,
        Rate,
        ScalingArithmetic>);
    static_assert(!state_derivative_evaluator<ScalingDerivative, State, Rate, MissingOperations>);
    static_assert(!state_derivative_evaluator<ScalingDerivative, State, double, ScalingArithmetic>);
    static_assert(!checked_call_available<ScalingDerivative, MissingOperations>);

    void check_type_dependent_compatibility() {
        // Область модели y'=2*y: конечные состояния образцов; время не используется.
        auto make_evaluator = [] { return ScalingDerivative{2.0}; };
        auto make_arithmetic = [] { return ScalingArithmetic{}; };
        test_state_derivative_evaluator_contract<State, Rate>(
            make_evaluator,
            make_arithmetic,
            samples,
            equivalent,
            same_state
        );
        const std::array<StateDerivativeSample<double>, 4> scalar_samples{{
            {Timestamp{}, 0.25},
            {Timestamp{}, 2.0},
            {Timestamp::min(), -4.0},
            {Timestamp::max(), 0.25}
        }};
        test_state_derivative_evaluator_contract<double, double>(
            make_evaluator,
            make_arithmetic,
            scalar_samples
        );

        const auto evaluator = make_evaluator();
        const auto arithmetic = make_arithmetic();
        const State state{3.0};
        const double scalar = 3.0;
        const auto rate = evaluate_state_derivative<State, Rate>(
            evaluator,
            Timestamp{},
            state,
            arithmetic
        );
        const auto scalar_rate = evaluate_state_derivative<double, double>(
            evaluator,
            Timestamp{},
            scalar,
            arithmetic
        );
        require(rate.value == 6.0 && scalar_rate == 6.0, "Wrong typed scaling derivative");
    }

    void check_arithmetic_switching() {
        test_state_derivative_arithmetic_contract<State, Rate>(
            make_equation,
            [] { return ScalarArithmetic{0.0}; },
            [] { return ScalarArithmetic{0.5}; },
            samples,
            equivalent,
            same_state
        );
        auto evaluator = make_equation();
        ScalarArithmetic ordinary(0.0);
        ScalarArithmetic rounded(0.5);
        const State zero{0.0};
        const auto exact = evaluate_state_derivative<State, Rate>(
            evaluator,
            Timestamp{},
            zero,
            ordinary
        );
        const auto quantized = evaluate_state_derivative<State, Rate>(
            evaluator,
            Timestamp{},
            zero,
            rounded
        );
        require(
            exact.value == 0.25 && quantized.value == 0.5,
            "Arithmetic switching samples do not distinguish configurations"
        );
    }

    void check_capability_view() {
        ScalarArithmetic backend(0.5);
        test_state_derivative_arithmetic_contract<State, Rate>(
            make_equation,
            [] { return ScalarArithmetic{0.0}; },
            [&] { return ArithmeticView{backend}; },
            samples,
            equivalent,
            same_state
        );
        require(backend.operations > 0, "Capability view did not delegate operations");
        require(backend.quantum() == 0.5, "Evaluation changed the arithmetic configuration");
    }

    class CachedSquareRoot {
    public:
        template<class Y, class K, class Arithmetic>
        static constexpr bool compatible_arithmetic() {
            return std::same_as<Y, State> && std::same_as<K, Rate>;
        }

        template<class Arithmetic>
        Rate operator()(Timestamp, const State& state, Arithmetic&) {
            // Область этой модели: конечные y>=0; время и арифметика не используются.
            if (!m_state || *m_state != state.value) {
                m_state = state.value;
                m_derivative = std::sqrt(state.value);
            }

            return Rate{m_derivative};
        }

    private:
        std::optional<double> m_state;
        double m_derivative = 0.0;
    };

    void check_cached_arithmetic_free_equation() {
        const std::array<StateDerivativeSample<State>, 4> inputs{{
            {Timestamp{}, State{0.0}},
            {Timestamp{}, State{4.0}},
            {Timestamp::max(), State{9.0}},
            {Timestamp::min(), State{1.0}}
        }};
        test_state_derivative_evaluator_contract<State, Rate>(
            [] { return CachedSquareRoot{}; },
            [] { return MissingOperations{}; },
            inputs,
            equivalent,
            same_state
        );
        CachedSquareRoot evaluator;
        MissingOperations arithmetic;
        const auto actual = evaluate_state_derivative<State, Rate>(
            evaluator,
            Timestamp{},
            inputs[1].state,
            arithmetic
        );
        require(actual.value == 2.0, "Wrong square-root derivative");
    }

    struct MoveOnlyState {
        explicit MoveOnlyState(double input) : value(input) {}

        MoveOnlyState(const MoveOnlyState&) = delete;
        MoveOnlyState(MoveOnlyState&&) = default;

        double value;
    };

    struct ImmutableRate {
        explicit ImmutableRate(double input) : value(input) {}

        ImmutableRate(const ImmutableRate&) = delete;
        ImmutableRate(ImmutableRate&&) = delete;
        ImmutableRate& operator=(const ImmutableRate&) = delete;
        ImmutableRate& operator=(ImmutableRate&&) = delete;

        double value;
    };

    struct IdentityDerivative {
        template<class Y, class K, class Arithmetic>
        static constexpr bool compatible_arithmetic() {
            return std::same_as<K, ImmutableRate> && requires(const Y& state) {
                ImmutableRate{state.value};
            };
        }

        template<class Input, class Arithmetic>
            requires (compatible_arithmetic<Input, ImmutableRate, Arithmetic>())
        ImmutableRate operator()(Timestamp&, const Input& state, Arithmetic&) const {
            return ImmutableRate{state.value};
        }
    };

    struct UnsupportedMember {
        MissingOperations value;
    };

    static_assert(derivative_arithmetic_compatible<
        IdentityDerivative,
        MoveOnlyState,
        ImmutableRate,
        MissingOperations>);
    static_assert(!derivative_arithmetic_compatible<
        IdentityDerivative,
        State,
        Rate,
        MissingOperations>);
    static_assert(!derivative_arithmetic_compatible<
        IdentityDerivative,
        int,
        ImmutableRate,
        MissingOperations>);
    static_assert(!state_derivative_evaluator<
        IdentityDerivative,
        UnsupportedMember,
        ImmutableRate,
        MissingOperations>);
    static_assert(!state_derivative_evaluator<
        IdentityDerivative,
        int,
        ImmutableRate,
        MissingOperations>);

    void check_minimal_value_requirements() {
        const IdentityDerivative evaluator;
        const MissingOperations arithmetic;
        const MoveOnlyState state{12.0};
        const auto actual = evaluate_state_derivative<MoveOnlyState, ImmutableRate>(
            evaluator,
            Timestamp{},
            state,
            arithmetic
        );
        require(
            actual.value == 12.0 && state.value == 12.0,
            "Contract imposed extra value operations"
        );
        test_state_derivative_evaluator_contract<State, ImmutableRate>(
            [] { return IdentityDerivative{}; },
            [] { return MissingOperations{}; },
            samples,
            [](const ImmutableRate& left, const ImmutableRate& right) {
                return left.value == right.value;
            },
            same_state
        );
    }

    void check_const_objects() {
        const auto evaluator = make_equation();
        const ReadOnlyArithmetic arithmetic;
        const State state{2.0};
        const auto actual = evaluate_state_derivative<State, Rate>(
            evaluator,
            Timestamp{},
            state,
            arithmetic
        );
        require(actual.value == 3.25, "Const-compatible equation or arithmetic was rejected");
    }

    class InjectedFailure : public std::runtime_error {
    public:
        InjectedFailure() : std::runtime_error("Injected derivative failure") {}
    };

    class FailingEquation : public AffineDerivative {
    public:
        FailingEquation() : AffineDerivative(1.5, 0.5, 0.25) {}

        template<class Arithmetic>
            requires (compatible_arithmetic<State, Rate, Arithmetic>())
        Rate operator()(Timestamp time, const State& state, Arithmetic& arithmetic) {
            if (std::exchange(m_fail, false)) {
                throw InjectedFailure();
            }

            return AffineDerivative::operator()(time, state, arithmetic);
        }

    private:
        bool m_fail = true;
    };

    class FailingArithmetic {
    public:
        double add(double left, double right) {
            if (std::exchange(m_fail, false)) {
                throw InjectedFailure();
            }

            return left + right;
        }

        double multiply(double left, double right) {
            return left * right;
        }

    private:
        bool m_fail = true;
    };

    void check_failure_recovery() {
        const State state{2.0};
        ScalarArithmetic arithmetic(0.0);
        FailingEquation failing;
        expect_exception<InjectedFailure>(
            [&] {
                (void)evaluate_state_derivative<State, Rate>(
                    failing,
                    Timestamp{},
                    state,
                    arithmetic
                );
            },
            "Derivative entry point swallowed an equation exception"
        );
        require(
            evaluate_state_derivative<State, Rate>(failing, Timestamp{}, state, arithmetic).value ==
                3.25,
            "Equation failed to recover after an exception"
        );

        auto evaluator = make_equation();
        FailingArithmetic throwing;
        expect_exception<InjectedFailure>(
            [&] {
                (void)evaluate_state_derivative<State, Rate>(
                    evaluator,
                    Timestamp{},
                    state,
                    throwing
                );
            },
            "Derivative entry point swallowed an arithmetic exception"
        );
        require(
            evaluate_state_derivative<State, Rate>(evaluator, Timestamp{}, state, throwing).value ==
                3.25 && state.value == 2.0,
            "Arithmetic failure changed subsequent evaluation or the input"
        );
    }

    class HistoryDependent : public AffineDerivative {
    public:
        HistoryDependent() : AffineDerivative(1.5, 0.5, 0.25) {}

        template<class Arithmetic>
        Rate operator()(Timestamp time, const State& state, Arithmetic& arithmetic) {
            const auto actual = AffineDerivative::operator()(time, state, arithmetic);
            return Rate{actual.value + m_calls++};
        }

    private:
        int m_calls = 0;
    };

    void reject_history_dependence() {
        expect_exception<ContractViolation>(
            [] {
                test_state_derivative_evaluator_contract<State, Rate>(
                    [] { return HistoryDependent{}; },
                    [] { return ScalarArithmetic{0.0}; },
                    samples,
                    equivalent,
                    same_state
                );
            },
            "Contract suite accepted call-count-dependent derivatives"
        );
    }

    class TimeOnlyCache : public AffineDerivative {
    public:
        TimeOnlyCache() : AffineDerivative(1.5, 0.5, 0.25) {}

        template<class Arithmetic>
        Rate operator()(Timestamp time, const State& state, Arithmetic& arithmetic) {
            if (!m_time || *m_time != time) {
                m_time = time;
                m_value = AffineDerivative::operator()(time, state, arithmetic).value;
            }

            return Rate{m_value};
        }

    private:
        std::optional<Timestamp> m_time;
        double m_value = 0.0;
    };

    void reject_state_ignoring_cache() {
        expect_exception<ContractViolation>(
            [] {
                test_state_derivative_evaluator_contract<State, Rate>(
                    [] { return TimeOnlyCache{}; },
                    [] { return ScalarArithmetic{0.0}; },
                    samples,
                    equivalent,
                    same_state
                );
            },
            "Contract suite accepted a cache keyed only by time"
        );
    }

    struct MutatesInput : IdentityDerivative {
        template<class Arithmetic>
        ImmutableRate operator()(Timestamp, const State& state, Arithmetic&) const {
            state.value += 1.0;
            return ImmutableRate{state.value};
        }
    };

    void reject_input_mutation() {
        expect_exception<ContractViolation>(
            [] {
                test_state_derivative_evaluator_contract<State, ImmutableRate>(
                    [] { return MutatesInput{}; },
                    [] { return MissingOperations{}; },
                    samples,
                    [](const ImmutableRate& left, const ImmutableRate& right) {
                        return left.value == right.value;
                    },
                    same_state
                );
            },
            "Contract suite accepted mutation through a const state reference"
        );
    }

    struct AliasedRate {
        std::shared_ptr<double> value;
    };

    class SharedResult : public IdentityDerivative {
    public:
        template<class Y, class K, class Arithmetic>
        static constexpr bool compatible_arithmetic() {
            return std::same_as<Y, State> && std::same_as<K, AliasedRate>;
        }

        template<class Arithmetic>
        AliasedRate operator()(Timestamp, const State& state, Arithmetic&) {
            *m_scratch = state.value;
            return AliasedRate{m_scratch};
        }

    private:
        std::shared_ptr<double> m_scratch = std::make_shared<double>(0.0);
    };

    void reject_result_aliasing() {
        expect_exception<ContractViolation>(
            [] {
                test_state_derivative_evaluator_contract<State, AliasedRate>(
                    [] { return SharedResult{}; },
                    [] { return MissingOperations{}; },
                    samples,
                    [](const AliasedRate& left, const AliasedRate& right) {
                        return *left.value == *right.value;
                    },
                    same_state
                );
            },
            "Contract suite accepted a result overwritten by later calls"
        );
    }

    class IgnoresArithmeticChange : public AffineDerivative {
    public:
        IgnoresArithmeticChange() : AffineDerivative(1.5, 0.5, 0.25) {}

        template<class Arithmetic>
        Rate operator()(Timestamp time, const State& state, Arithmetic& arithmetic) {
            if (!m_time || *m_time != time || m_state != state.value) {
                m_time = time;
                m_state = state.value;
                m_value = AffineDerivative::operator()(time, state, arithmetic).value;
            }

            return Rate{m_value};
        }

    private:
        std::optional<Timestamp> m_time;
        double m_state = 0.0;
        double m_value = 0.0;
    };

    void reject_arithmetic_ignoring_cache() {
        expect_exception<ContractViolation>(
            [] {
                test_state_derivative_arithmetic_contract<State, Rate>(
                    [] { return IgnoresArithmeticChange{}; },
                    [] { return ScalarArithmetic{0.0}; },
                    [] { return ScalarArithmetic{0.5}; },
                    samples,
                    equivalent,
                    same_state
                );
            },
            "Contract suite accepted cached derivatives from another arithmetic configuration"
        );
    }

    class MutatesArithmetic : public AffineDerivative {
    public:
        MutatesArithmetic() : AffineDerivative(1.5, 0.5, 0.25) {}

        template<class Arithmetic>
        Rate operator()(Timestamp time, const State& state, Arithmetic& arithmetic) {
            const auto actual = AffineDerivative::operator()(time, state, arithmetic);
            arithmetic.set_quantum(0.5);
            return Rate{actual.value};
        }
    };

    void reject_arithmetic_mutation() {
        expect_exception<ContractViolation>(
            [] {
                test_state_derivative_evaluator_contract<State, Rate>(
                    [] { return MutatesArithmetic{}; },
                    [] { return ScalarArithmetic{0.0}; },
                    samples,
                    equivalent,
                    same_state
                );
            },
            "Contract suite accepted changes to the arithmetic's logical configuration"
        );
    }

    void reject_empty_fixture() {
        expect_exception<std::invalid_argument>(
            [] {
                test_state_derivative_evaluator_contract<State, Rate>(
                    make_equation,
                    [] { return ScalarArithmetic{0.0}; },
                    {},
                    equivalent,
                    same_state
                );
            },
            "Contract suite accepted an empty scenario"
        );
    }
}

int main() {
    const std::array tests{
        std::pair{"explicit static arithmetic compatibility", &check_declared_compatibility},
        std::pair{"known time-dependent derivatives", &check_known_derivatives},
        std::pair{"derivative contract with distinct state and rate", &check_equation_contract},
        std::pair{
            "compatibility depends on state and derivative types",
            &check_type_dependent_compatibility
        },
        std::pair{"switch arithmetic configurations on one evaluator", &check_arithmetic_switching},
        std::pair{"focused arithmetic view", &check_capability_view},
        std::pair{
            "cached equation without arithmetic requirements",
            &check_cached_arithmetic_free_equation
        },
        std::pair{
            "minimal state and derivative value operations",
            &check_minimal_value_requirements
        },
        std::pair{"const-compatible objects", &check_const_objects},
        std::pair{"equation and arithmetic exception recovery", &check_failure_recovery},
        std::pair{"rejects call-count-dependent derivatives", &reject_history_dependence},
        std::pair{"rejects derivative cache ignoring state", &reject_state_ignoring_cache},
        std::pair{"rejects input state mutation", &reject_input_mutation},
        std::pair{"rejects overwritten returned derivatives", &reject_result_aliasing},
        std::pair{"rejects cache ignoring arithmetic", &reject_arithmetic_ignoring_cache},
        std::pair{"rejects arithmetic configuration mutation", &reject_arithmetic_mutation},
        std::pair{"rejects empty fixture", &reject_empty_fixture}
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
