#ifndef STATE_MATH_OPTIONAL_H
#define STATE_MATH_OPTIONAL_H

#include <type_traits>

// Optional parts of the StateMath contract.  A plug-in that provides one of these gets the
// faster path; one that does not keeps working unchanged, because the fallback is the behaviour
// the engine had before the hook existed.  That is what lets the 2D plug-ins opt in without
// touching the racer or floater plug-ins.

namespace state_math_detail {

    // std::void_t is C++17; this is the C++14 two-step equivalent.
    template <class...> struct voider { using type = void; };
    template <class... Ts> using void_t = typename voider<Ts...>::type;

    template <class StateMath, class State, class = void>
    struct has_edge_cost_lower_bound : std::false_type {};

    template <class StateMath, class State>
    struct has_edge_cost_lower_bound<StateMath, State, void_t<decltype(
        std::declval<StateMath&>().edgeCostLowerBound(
            std::declval<State*>(), std::declval<State*>()))>> : std::true_type {};

    template <class StateMath, class State>
    float lower_bound(StateMath* state_math, State* a, State* b, std::true_type) {
        return state_math->edgeCostLowerBound(a, b);
    }

    // No hook: 0 is always admissible, so every candidate is evaluated exactly as before.
    template <class StateMath, class State>
    float lower_bound(StateMath*, State*, State*, std::false_type) {
        return 0.0f;
    }
}

// A value that is guaranteed not to exceed edgeCost(a, b).  Rewiring uses it to discard a
// candidate parent without paying for the full edge walk: if the node's own cost plus this bound
// already fails to beat the target's cost, the true edge cost cannot beat it either.
//
// A plug-in opting in must return a genuine lower bound.  Returning anything larger than the real
// edge cost silently discards valid improvements rather than producing an obvious failure.
template <class StateMath, class State>
float edgeCostLowerBound(StateMath* state_math, State* a, State* b) {
    return state_math_detail::lower_bound(
        state_math, a, b,
        state_math_detail::has_edge_cost_lower_bound<StateMath, State>{});
}

#endif
