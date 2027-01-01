#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace SimulatorSandbox {

template<class T>
struct CircuitBranch {
    std::size_t from, to;
    T resistance, emf;
};

template<class T>
struct CircuitSolution {
    std::vector<T> potentials;
    std::vector<T> flows;
    std::vector<std::size_t> components;  // the zero-reference node of each node's component
    std::vector<bool> bridges;            // branches on no closed path
};

// Branch flow from -> to is (potential[from] - potential[to] + emf) / resistance.
// An open branch is omitted. Referencing a floating component does not add a shunt to it.
template<class T>
CircuitSolution<T> solveCircuitNetwork(std::size_t nodeCount, const std::vector<CircuitBranch<T>>& branches,
                                       std::optional<std::size_t> preferredReference = std::nullopt) {
    using Real = long double;
    CircuitSolution<T> result;
    result.potentials.resize(nodeCount);
    result.flows.resize(branches.size());
    result.components.resize(nodeCount);
    if (preferredReference && *preferredReference >= nodeCount) {
        throw std::invalid_argument("Circuit reference must be an existing node");
    }

    std::vector<std::vector<std::size_t>> edges(nodeCount);
    for (std::size_t i = 0; i < branches.size(); ++i) {
        const auto& b = branches[i];
        if (b.from >= nodeCount || b.to >= nodeCount || !std::isfinite(b.resistance) ||
            !(b.resistance > T(0)) || !std::isfinite(b.emf)) {
            throw std::invalid_argument("Invalid circuit branch");
        }
        edges[b.from].push_back(i);
        if (b.to != b.from) {
            edges[b.to].push_back(i);
        }
    }

    // Let spanning-tree branches set an initial potential. This makes the drive of a tree exactly
    // zero; only the residual EMFs around loops need to be solved.
    const std::size_t none = branches.size();
    std::vector<std::size_t> visit(nodeCount, 0), low(nodeCount);
    std::vector<std::size_t> order, parentEdge(nodeCount, none);
    std::vector<Real> base(nodeCount), drive(branches.size());
    std::vector<bool> tree(branches.size()), bridge(branches.size());
    std::size_t timestamp = 0;
    const auto walk = [&](auto&& self, std::size_t at, std::size_t root, std::size_t parent) -> void {
        visit[at] = low[at] = ++timestamp;
        result.components[at] = root;
        order.push_back(at);
        parentEdge[at] = parent;
        for (const auto i : edges[at]) {
            if (i == parent) {
                continue;
            }
            const auto& b = branches[i];
            const auto other = b.from == at ? b.to : b.from;
            if (!visit[other]) {
                tree[i] = true;
                base[other] = base[at] + (b.from == at ? Real(b.emf) : -Real(b.emf));
                self(self, other, root, i);
                low[at] = std::min(low[at], low[other]);
                bridge[i] = low[other] > visit[at];
            } else {
                low[at] = std::min(low[at], visit[other]);
            }
        }
    };
    if (preferredReference) {
        walk(walk, *preferredReference, *preferredReference, none);
    }
    for (std::size_t i = 0; i < nodeCount; ++i) {
        if (!visit[i]) {
            walk(walk, i, i, none);
        }
    }

    // Bridges must carry exactly zero by KCL. Solve the blocks on either side separately
    // so that a very low or high bridge resistance cannot affect the numerical solution.
    std::vector<std::size_t> block(nodeCount, nodeCount), reduced(nodeCount);
    std::vector<std::size_t> pending;
    std::size_t size = 0;
    for (const auto root : order) {
        if (block[root] != nodeCount) {
            continue;
        }
        block[root] = root;
        pending.push_back(root);
        while (!pending.empty()) {
            const auto at = pending.back();
            pending.pop_back();
            for (const auto i : edges[at]) {
                if (!bridge[i]) {
                    const auto& b = branches[i];
                    const auto other = b.from == at ? b.to : b.from;
                    if (block[other] == nodeCount) {
                        block[other] = root;
                        reduced[other] = size++;
                        pending.push_back(other);
                    }
                }
            }
        }
    }

    std::vector<Real> matrix(size * size), correction(size);
    for (std::size_t i = 0; i < branches.size(); ++i) {
        const auto& b = branches[i];
        if (!tree[i]) {
            drive[i] = base[b.from] - base[b.to] + Real(b.emf);
        }
        if (b.from == b.to || bridge[i]) {
            continue;
        }
        const Real g = Real(1) / Real(b.resistance);
        const bool fromFree = block[b.from] != b.from;
        const bool toFree = block[b.to] != b.to;
        const auto p = reduced[b.from], q = reduced[b.to];
        if (fromFree) {
            matrix[p * size + p] += g;
            correction[p] -= drive[i] * g;
        }
        if (toFree) {
            matrix[q * size + q] += g;
            correction[q] += drive[i] * g;
        }
        if (fromFree && toFree) {
            matrix[p * size + q] -= g;
            matrix[q * size + p] -= g;
        }
    }
    for (std::size_t col = 0; col < size; ++col) {
        std::size_t pivot = col;
        for (std::size_t row = col + 1; row < size; ++row) {
            if (std::abs(matrix[row * size + col]) > std::abs(matrix[pivot * size + col])) {
                pivot = row;
            }
        }
        if (pivot != col) {
            for (std::size_t k = col; k < size; ++k) {
                std::swap(matrix[col * size + k], matrix[pivot * size + k]);
            }
            std::swap(correction[col], correction[pivot]);
        }
        const Real diagonal = matrix[col * size + col];
        if (diagonal == Real(0) || !std::isfinite(diagonal)) {
            throw std::runtime_error("Circuit resistance range cannot be resolved");
        }
        for (std::size_t row = col + 1; row < size; ++row) {
            const Real factor = matrix[row * size + col] / diagonal;
            if (factor == Real(0)) {
                continue;
            }
            for (std::size_t k = col + 1; k < size; ++k) {
                matrix[row * size + k] -= factor * matrix[col * size + k];
            }
            correction[row] -= factor * correction[col];
        }
    }
    for (std::size_t col = size; col-- > 0;) {
        for (std::size_t k = col + 1; k < size; ++k) {
            correction[col] -= matrix[col * size + k] * correction[k];
        }
        correction[col] /= matrix[col * size + col];
    }
    const auto delta = [&](std::size_t at) {
        return block[at] == at ? Real(0) : correction[reduced[at]];
    };
    std::vector<Real> offsets(nodeCount);
    for (const auto at : order) {
        const auto edge = parentEdge[at];
        if (edge != none && bridge[edge]) {
            const auto& b = branches[edge];
            const auto parent = b.from == at ? b.to : b.from;
            offsets[block[at]] = offsets[block[parent]] + delta(parent) - delta(at);
        }
        result.potentials[at] = T(base[at] + (offsets[block[at]] + delta(at)));
    }
    for (std::size_t i = 0; i < branches.size(); ++i) {
        if (!bridge[i]) {
            const auto& b = branches[i];
            result.flows[i] = T((drive[i] + (delta(b.from) - delta(b.to))) / Real(b.resistance));
        }
    }
    result.bridges = std::move(bridge);
    return result;
}

} // namespace SimulatorSandbox
