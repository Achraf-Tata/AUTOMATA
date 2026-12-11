#include "product_automaton.hpp"

namespace automaton {

using namespace std;

// DFA transition table lookup for fast integer indices
int dfa_transition(int q, int sym) noexcept {
    static constexpr int TABLE[5][5] = {
        { 1, 2, 3, 1, 5 },
        { 2, 2, 5, 4, 5 },
        { 3, 5, 3, 4, 5 },
        { 4, 4, 4, 4, 4 },
        { 5, 5, 5, 5, 5 }
    };
    if (q < 1 || q > 5 || sym < 1 || sym > 5) {
        return q;
    }
    return TABLE[q - 1][sym - 1];
}

// initialize value function: all states set to infinity, goal states (q4) set to 0
vector<float> init_value_function() {
    vector<float> V(NTOTAL, INF);
    int q4_base = (4 - 1) * NCELLS;
    for (int s = 0; s < NCELLS; ++s) {
        V[q4_base + s] = 0.0f;
    }
    return V;
}

// initialize controller table with zeros (uncontrolled)
vector<uint8_t> init_controller() {
    return vector<uint8_t>(NTOTAL, 0u);
}

} // namespace automaton
