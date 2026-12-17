#pragma once

#include <concepts>
#include <type_traits>
#include <utility>

#include "clock.h"

namespace celeris {
    /*
        The equation reads an instant (seconds on the simulation clock) and a state.
        The arithmetic receives that equation's actual derivative type. advance(y,k,h)
        represents y + h*k, preserving all discrete state. The same operations must
        work on intermediate stages, including weighted partial sums for RK4.
        Neither operation retains its arguments or depends on previous calls.
    */
    template<class Equation, class Y>
    concept state_derivative_evaluator = requires(const Equation& rhs, const Y& y) {
        requires std::is_object_v<decltype(rhs(double{}, y))>;
    };

    template<class Equation, class Y>
    using Derivative = decltype(
        std::declval<const Equation&>()(double{}, std::declval<const Y&>())
    );

    template<class Arithmetic, class Y, class K>
    concept state_advance = requires(const Arithmetic& op, const Y& y, const K& k) {
        { op.advance(y, k, double{}) } -> std::same_as<Y>;
    };

    struct Euler {
        template<class Y, state_derivative_evaluator<Y> Equation, class Arithmetic>
            requires state_advance<Arithmetic, Y, Derivative<Equation, Y>>
        [[nodiscard]]
        Y operator()(
            const Y& y,
            double t,
            double h,
            const Equation& rhs,
            const Arithmetic& op) const
        {
            const auto rate = rhs(double(t), y);
            return op.advance(y, rate, double(h));
        }
    };

    struct RungeKutta4 {
        template<class Y, state_derivative_evaluator<Y> Equation, class Arithmetic>
            requires state_advance<Arithmetic, Y, Derivative<Equation, Y>>
        [[nodiscard]]
        Y operator()(
            const Y& y,
            double t,
            double h,
            const Equation& rhs,
            const Arithmetic& op) const
        {
            const auto k1 = rhs(double(t), y);
            const auto y2 = op.advance(y, k1, h / 2);
            const auto k2 = rhs(t + h / 2, y2);
            const auto y3 = op.advance(y, k2, h / 2);
            const auto k3 = rhs(t + h / 2, y3);
            const auto y4 = op.advance(y, k3, double(h));
            const auto k4 = rhs(t + h, y4);

            const auto first = op.advance(y, k1, h / 6);
            const auto second = op.advance(first, k2, h / 3);
            const auto third = op.advance(second, k3, h / 3);
            return op.advance(third, k4, h / 6);
        }
    };

    template<class Method, class Y, class Equation, class Arithmetic>
    concept numerical_integration_method =
        state_derivative_evaluator<Equation, Y> &&
        requires(
            const Method& method,
            const Y& y,
            const Equation& rhs,
            const Arithmetic& op)
        {
            { method(y, double{}, double{}, rhs, op) } -> std::same_as<Y>;
        };

    /*
        One positive interval -> one method call. Method constrains its own arithmetic
        via the actual equation. The equation must be defined on every stage reached
        by this configuration. Nonautonomous equations must tolerate double precision
        in absolute time. Compute the duration from integer ticks before conversion.
    */
    template<class Equation, class Arithmetic, class Method = RungeKutta4>
    class OdeFlow {
    public:
        OdeFlow(Equation equation, Arithmetic arithmetic, Method method = {})
            :   m_equation(std::move(equation)),
                m_arithmetic(std::move(arithmetic)),
                m_method(std::move(method))
        {}

        // Direct use in a hybrid system requires a declared state domain.
        // Equations used only inside another flow can delegate that role to it.
        template<class Y>
            requires requires(const Equation& rhs, const Y& y) {
                { rhs.validate(y) } -> std::same_as<void>;
            }
        void validate(const Y& state) const {
            m_equation.validate(state);
        }

        template<class Y>
            requires numerical_integration_method<Method, Y, Equation, Arithmetic>
        [[nodiscard]]
        Y operator()(const Y& state, simulation::Timestamp from, simulation::Timestamp to) const {
            return m_method(
                state,
                simulation::to_seconds(from.time_since_epoch()),
                simulation::elapsed_seconds(from, to),
                m_equation,
                m_arithmetic
            );
        }

    private:
        Equation m_equation;
        Arithmetic m_arithmetic;
        Method m_method;
    };
}
