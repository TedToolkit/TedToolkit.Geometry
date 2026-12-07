// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts interior knot checks in nurbs/b_spline_curve/p3.rs::assert_valid_with.

namespace TedToolkit.Geometry;

/// <summary>Represents a continuity finding at an interior spline knot.</summary>
public enum BSplineKnotIssueKind
{
    /// <summary>The interior knot has full multiplicity and separates two pieces.</summary>
    FullMultiplicity,
    /// <summary>One of the one-sided first derivatives is too small to define a tangent.</summary>
    StationaryTangent,
    /// <summary>The two first derivative directions differ by more than one degree.</summary>
    Kink,
    /// <summary>A one-sided derivative could not be evaluated.</summary>
    Unmeasured,
}

/// <summary>Represents a knot finding and its available witness.</summary>
/// <param name="Kind">The kind of finding.</param>
/// <param name="Parameter">The original spline parameter of the knot.</param>
/// <param name="Side">The first stationary or unmeasured side, when applicable.</param>
/// <param name="DirectionCosine">The dot product of the two unit tangents, when a kink is found.</param>
public readonly record struct BSplineKnotIssue(BSplineKnotIssueKind Kind, double Parameter, SplineKnotSide? Side = null,
    double? DirectionCosine = null);

public sealed partial class BSplineCurve
{
    private const double KnotValidationZero = 1e-12;
    private const double MinimumKnotDirectionCosine = 0.9998476951563913;

    /// <summary>Finds the first full-multiplicity break or irregular tangent at an interior knot.</summary>
    /// <param name="cancellationToken">Cancels the interior knot scans.</param>
    /// <returns>The first break or tangent issue, or null when the checks pass.</returns>
    /// <remarks>Full-multiplicity knots take precedence. Tangent checks exclude both domain ends
    /// and are skipped for a point-sized control polygon.</remarks>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BSplineKnotIssue? FindFirstKnotContinuityIssue(CancellationToken cancellationToken = default) =>
        FindFirstKnotContinuityIssue(null, cancellationToken);

    internal BSplineKnotIssue? FindFirstKnotContinuityIssue(
        Func<Point3d, Vector3d, SplineKnotSide, Vector3d?>? mapTangent,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var joints = GetJointParameters(DomainStart, DomainEnd);
        if (joints.Length == 0)
            return null;
        foreach (var knot in joints)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var before = SplineBasis.FindSpan(_knots, Degree, knot, SplineKnotSide.Left);
            var after = SplineBasis.FindSpan(_knots, Degree, knot, SplineKnotSide.Right);
            if (after - before > Degree)
                return new(BSplineKnotIssueKind.FullMultiplicity, knot);
        }

        if (IsPointSizedForSplineValidation(ReadSplineValidationControlBounds(cancellationToken)))
            return null;

        foreach (var knot in joints)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (ReadDirection(knot, SplineKnotSide.Left, out var from, out var incoming, out var a) is { } left)
                return left;
            if (ReadDirection(knot, SplineKnotSide.Right, out var to, out var outgoing, out var b) is { } right)
                return right;
            var dot = a.Dot(b);
            if (dot < MinimumKnotDirectionCosine && mapTangent is not null)
            {
                var imageA = mapTangent(from, incoming, SplineKnotSide.Left);
                var imageB = mapTangent(to, outgoing, SplineKnotSide.Right);
                if (imageA is { } mappedA && imageB is { } mappedB &&
                    TryNormalize(mappedA, out var mappedFrom) && TryNormalize(mappedB, out var mappedTo))
                    dot = mappedFrom.Dot(mappedTo);
            }
            if (dot < MinimumKnotDirectionCosine)
                return new(BSplineKnotIssueKind.Kink, knot, DirectionCosine: Math.Clamp(dot, -1, 1));
        }
        return null;

        BSplineKnotIssue? ReadDirection(double knot, SplineKnotSide side, out Point3d point, out Vector3d velocity, out Vector3d unit)
        {
            try
            {
                (point, velocity) = EvaluateWithDerivative(knot, side);
                return TryNormalize(velocity, out unit) ? null : new(BSplineKnotIssueKind.StationaryTangent, knot, side);
            }
            catch (ArithmeticException)
            {
                point = default;
                velocity = default;
                unit = default;
                return new(BSplineKnotIssueKind.Unmeasured, knot, side);
            }
        }

        static bool TryNormalize(Vector3d vector, out Vector3d unit) =>
            vector.TryGetLengthAndDirection(out var length, out unit) && length >= KnotValidationZero;
    }

    private Bounds3d ReadSplineValidationControlBounds(CancellationToken cancellationToken)
    {
        var bounds = Bounds3d.Empty;
        foreach (var point in _controlPoints)
        {
            cancellationToken.ThrowIfCancellationRequested();
            bounds = bounds.Include(point);
        }
        return bounds;
    }

    private static bool IsPointSizedForSplineValidation(Bounds3d bounds) =>
        bounds.MaximumLength < Math.Max(2e-5, KnotValidationZero * (1 + bounds.MaximumMagnitude));
}
