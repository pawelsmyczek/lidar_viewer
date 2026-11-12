#ifndef LIDAR_VIEWER_POSEGRAPH_H
#define LIDAR_VIEWER_POSEGRAPH_H

#include "lidar_viewer/geometry/types/Transform3D.h"
#include "lidar_viewer/linalg/Static2DMatrix.h"
#include "lidar_viewer/linalg/Vector.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace lidar_viewer::slam
{

/// The rotation vector (axis times angle, radians) of a rotation matrix; accurate for small rotations.
inline linalg::Vector3D<double> logRotation(const linalg::Static2DMatrix<double, 3, 3>& r)
{
    constexpr double Pi = 3.14159265358979323846;
    const double cosine = std::clamp((r(0, 0) + r(1, 1) + r(2, 2) - 1.0) / 2.0, -1.0, 1.0);
    const double angle = std::acos(cosine);
    // r - rT = 2 sin(angle) [axis]x, whose entries are the differences of the elements across the diagonal
    const double x = r(1, 2) - r(2, 1);
    const double y = r(2, 0) - r(0, 2);
    const double z = r(0, 1) - r(1, 0);
    const double sine = std::sin(angle);
    if (angle < 1e-7)
    {
        return linalg::Vector3D<double>{std::array<double, 3>{x / 2.0, y / 2.0, z / 2.0}};   // the angle is its own sine here
    }
    if (angle < Pi - 1e-3)
    {
        const double scale = angle / (2.0 * sine);
        return linalg::Vector3D<double>{std::array<double, 3>{x * scale, y * scale, z * scale}};
    }
    // near half a turn the sine is too small to read the axis from: take it from the symmetric part, (r + I) / 2 = a aT
    std::array<double, 3> axis{};
    const std::array<double, 3> diagonal{(r(0, 0) + 1.0) / 2.0, (r(1, 1) + 1.0) / 2.0, (r(2, 2) + 1.0) / 2.0};
    const size_t largest = static_cast<size_t>(std::max_element(diagonal.begin(), diagonal.end()) - diagonal.begin());
    axis[largest] = std::sqrt(std::max(diagonal[largest], 0.0));
    for (size_t k = 0; k < 3; ++k)
    {
        if (k != largest)
        {
            axis[k] = (r(largest, k) + r(k, largest)) / (4.0 * axis[largest]);
        }
    }
    const double sign = (largest == 0 ? x : largest == 1 ? y : z) < 0.0 ? -1.0 : 1.0;   // the side the small sine points to
    return linalg::Vector3D<double>{std::array<double, 3>{sign * axis[0] * angle, sign * axis[1] * angle, sign * axis[2] * angle}};
}

/// A measurement of the pose of one node relative to another.
struct PoseGraphEdge
{
    size_t from;    ///< index of the node the measurement is made from
    size_t to;      ///< index of the node whose pose is measured
    /// the pose of `to` in the frame of `from`: `pose(from).inverse() * pose(to)` when the measurement is exact
    geometry::types::Transform3D<double> measurement;
    /// the standard deviation of the measured translation, metres: the smaller it is, the more the edge counts
    double translationSigma{0.01};
    /// the standard deviation of the measured rotation, radians
    double rotationSigma{0.01};
};

/// What optimise() did.
struct PoseGraphResult
{
    double initialCost{0.0};     ///< sum of the squared weighted errors of the edges before
    double finalCost{0.0};       ///< ... and after
    size_t iterations{0};        ///< steps taken
    bool converged{false};       ///< the last step was small, or the cost stopped decreasing
};

/// A pose graph: poses of a sensor at several moments (nodes) and measurements of the pose of one node relative to another
/// (edges): the motions between consecutive moments and the loops. optimise() finds the poses which disagree least with
/// the measurements (least squares, weighted by the standard deviation of each edge), so a loop pulls the chain back into
/// a ring. The first node is held fixed. Levenberg-Marquardt with numerical Jacobians and a dense solver: for a few
/// hundred nodes, not thousands.
class PoseGraph
{
public:
    using Pose = geometry::types::Transform3D<double>;

    /// @return the index of the new node
    size_t addNode(const Pose& pose)
    {
        nodes.push_back(pose);
        return nodes.size() - 1;
    }

    /// @throws std::out_of_range when an edge refers to a node which does not exist, std::invalid_argument for a
    ///         zero or negative standard deviation or an edge from a node to itself
    void addEdge(const PoseGraphEdge& edge)
    {
        if (edge.from >= nodes.size() || edge.to >= nodes.size())
        {
            throw std::out_of_range{"An edge refers to a node which is not in the graph"};
        }
        if (edge.from == edge.to || !(edge.translationSigma > 0.0) || !(edge.rotationSigma > 0.0))
        {
            throw std::invalid_argument{"An edge needs two different nodes and positive standard deviations"};
        }
        edges.push_back(edge);
    }

    [[nodiscard]] const std::vector<Pose>& poses() const noexcept { return nodes; }
    [[nodiscard]] const std::vector<PoseGraphEdge>& allEdges() const noexcept { return edges; }
    [[nodiscard]] size_t nodeCount() const noexcept { return nodes.size(); }
    [[nodiscard]] size_t edgeCount() const noexcept { return edges.size(); }

    /// the error of one edge for the current poses: the rotation vector (3) and the translation (3), each divided by
    /// the standard deviation of the edge
    [[nodiscard]] std::array<double, 6> error(const PoseGraphEdge& edge) const
    {
        return errorOf(edge, nodes[edge.from], nodes[edge.to]);
    }

    /// the sum of the squared errors of all the edges for the current poses
    [[nodiscard]] double cost() const
    {
        double sum = 0.0;
        for (const auto& edge : edges)
        {
            for (const double e : error(edge)) { sum += e * e; }
        }
        return sum;
    }

    /// Moves the poses of all the nodes but the first to fit the edges as well as possible.
    /// @param maxIterations the most steps to take
    /// @param tolerance ends the optimisation when the largest change of a parameter in a step is below this, or the cost stops decreasing
    PoseGraphResult optimise(const size_t maxIterations = 50, const double tolerance = 1e-7)
    {
        PoseGraphResult result;
        result.initialCost = cost();
        result.finalCost = result.initialCost;
        if (nodes.size() < 2 || edges.empty())
        {
            result.converged = true;
            return result;
        }
        const size_t unknowns = 6 * (nodes.size() - 1);   // the first node is held fixed
        double damping = 1e-4;
        double current = result.initialCost;

        for (size_t iteration = 0; iteration < maxIterations; ++iteration)
        {
            std::vector<double> hessian(unknowns * unknowns, 0.0);
            std::vector<double> gradient(unknowns, 0.0);
            linearise(hessian, gradient);

            bool improved = false;
            std::vector<double> step;
            for (int attempt = 0; attempt < 12 && !improved; ++attempt)
            {
                std::vector<double> damped = hessian;
                for (size_t k = 0; k < unknowns; ++k)
                {
                    damped[k * unknowns + k] += damping * std::max(hessian[k * unknowns + k], 1e-9);
                }
                std::vector<double> rhs(unknowns);
                for (size_t k = 0; k < unknowns; ++k) { rhs[k] = -gradient[k]; }
                if (!solveCholesky(damped, rhs, unknowns))
                {
                    damping *= 10.0;
                    continue;
                }
                const auto saved = nodes;
                apply(rhs);
                const double candidate = cost();
                if (candidate < current)
                {
                    current = candidate;
                    step = rhs;
                    improved = true;
                    damping = std::max(damping / 3.0, 1e-12);
                }
                else
                {
                    nodes = saved;
                    damping *= 5.0;
                }
            }
            if (!improved)
            {
                result.converged = true;   // no step lowers the cost any more
                break;
            }
            ++result.iterations;
            result.finalCost = current;
            const double largest = std::abs(*std::max_element(step.begin(), step.end(),
                                                              [](const double a, const double b) { return std::abs(a) < std::abs(b); }));
            if (largest < tolerance)
            {
                result.converged = true;
                break;
            }
        }
        result.finalCost = current;
        return result;
    }

private:
    /// the weighted error of an edge for the poses of its two nodes
    [[nodiscard]] static std::array<double, 6> errorOf(const PoseGraphEdge& edge, const Pose& from, const Pose& to)
    {
        // what the poses say about the pose of `to` in the frame of `from`
        const auto relativeRotation = from.rotation().transpose() * to.rotation();
        const auto rotationError = logRotation(edge.measurement.rotation().transpose() * relativeRotation);
        const auto relativeTranslation = from.rotation().transpose() * (to.translation() - from.translation());
        const auto translationError = relativeTranslation - edge.measurement.translation();
        std::array<double, 6> e{};
        for (size_t k = 0; k < 3; ++k)
        {
            e[k] = rotationError[k] / edge.rotationSigma;
            e[3 + k] = translationError[k] / edge.translationSigma;
        }
        return e;
    }

    /// the pose moved by a small change: the rotation turned by `delta[0..2]` (in its own frame), the translation moved by `delta[3..5]` (ditto)
    [[nodiscard]] static Pose moved(const Pose& pose, const double* delta)
    {
        const linalg::Vector3D<double> turn{std::array<double, 3>{delta[0], delta[1], delta[2]}};
        const linalg::Vector3D<double> shift{std::array<double, 3>{delta[3], delta[4], delta[5]}};
        const auto rotation = pose.rotation() * Pose::fromAxisAngle(turn, linalg::norm(turn)).rotation();
        return Pose{rotation, pose.translation() + pose.rotate(shift)};
    }

    /// moves the nodes by the step (the first node is not in it)
    void apply(const std::vector<double>& step)
    {
        for (size_t node = 1; node < nodes.size(); ++node)
        {
            nodes[node] = moved(nodes[node], &step[6 * (node - 1)]);
        }
    }

    /// the normal equations (J^T J and J^T e, summed over the edges) at the current poses
    void linearise(std::vector<double>& hessian, std::vector<double>& gradient) const
    {
        const size_t unknowns = 6 * (nodes.size() - 1);
        constexpr double h = 1e-6;   // the size of the difference for the Jacobians
        for (const auto& edge : edges)
        {
            const auto e = error(edge);
            // the Jacobians with respect to the two nodes, by central differences; a column is a parameter
            std::array<std::array<double, 6>, 6> jacobian[2];   // [0]: of `from`, [1]: of `to`; jacobian[n][row][column]
            const size_t ends[2] = {edge.from, edge.to};
            for (int n = 0; n < 2; ++n)
            {
                for (size_t column = 0; column < 6; ++column)
                {
                    double delta[6] = {0, 0, 0, 0, 0, 0};
                    delta[column] = h;
                    const Pose plus = moved(nodes[ends[n]], delta);
                    delta[column] = -h;
                    const Pose minus = moved(nodes[ends[n]], delta);
                    const auto ep = n == 0 ? errorOf(edge, plus, nodes[edge.to]) : errorOf(edge, nodes[edge.from], plus);
                    const auto em = n == 0 ? errorOf(edge, minus, nodes[edge.to]) : errorOf(edge, nodes[edge.from], minus);
                    for (size_t row = 0; row < 6; ++row) { jacobian[n][row][column] = (ep[row] - em[row]) / (2.0 * h); }
                }
            }
            for (int a = 0; a < 2; ++a)
            {
                if (ends[a] == 0) { continue; }   // the first node does not move
                const size_t offsetA = 6 * (ends[a] - 1);
                for (size_t i = 0; i < 6; ++i)
                {
                    double g = 0.0;
                    for (size_t row = 0; row < 6; ++row) { g += jacobian[a][row][i] * e[row]; }
                    gradient[offsetA + i] += g;
                    for (int b = 0; b < 2; ++b)
                    {
                        if (ends[b] == 0) { continue; }
                        const size_t offsetB = 6 * (ends[b] - 1);
                        for (size_t j = 0; j < 6; ++j)
                        {
                            double sum = 0.0;
                            for (size_t row = 0; row < 6; ++row) { sum += jacobian[a][row][i] * jacobian[b][row][j]; }
                            hessian[(offsetA + i) * unknowns + offsetB + j] += sum;
                        }
                    }
                }
            }
        }
    }

    /// Solves `a x = b` for a symmetric positive definite matrix by Cholesky factorisation, replacing `a` by the factor and `b` by the solution.
    /// @return false when the matrix is not positive definite
    static bool solveCholesky(std::vector<double>& a, std::vector<double>& b, const size_t n)
    {
        for (size_t j = 0; j < n; ++j)   // a = L L^T, L kept in the lower triangle
        {
            double diagonal = a[j * n + j];
            for (size_t k = 0; k < j; ++k) { diagonal -= a[j * n + k] * a[j * n + k]; }
            if (!(diagonal > 1e-300))
            {
                return false;
            }
            const double root = std::sqrt(diagonal);
            a[j * n + j] = root;
            for (size_t i = j + 1; i < n; ++i)
            {
                double sum = a[i * n + j];
                for (size_t k = 0; k < j; ++k) { sum -= a[i * n + k] * a[j * n + k]; }
                a[i * n + j] = sum / root;
            }
        }
        for (size_t i = 0; i < n; ++i)   // L y = b
        {
            double sum = b[i];
            for (size_t k = 0; k < i; ++k) { sum -= a[i * n + k] * b[k]; }
            b[i] = sum / a[i * n + i];
        }
        for (size_t ii = n; ii-- > 0;)   // L^T x = y
        {
            double sum = b[ii];
            for (size_t k = ii + 1; k < n; ++k) { sum -= a[k * n + ii] * b[k]; }
            b[ii] = sum / a[ii * n + ii];
        }
        return true;
    }

    std::vector<Pose> nodes;
    std::vector<PoseGraphEdge> edges;
};

} // namespace lidar_viewer::slam

#endif //LIDAR_VIEWER_POSEGRAPH_H
