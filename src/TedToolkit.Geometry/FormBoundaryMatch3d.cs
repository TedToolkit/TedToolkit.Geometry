// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/form_match.rs.

namespace TedToolkit.Geometry;

/// <summary>The differential order required of a matched form boundary.</summary>
public enum BoundaryMatchContinuity
{
    /// <summary>Match position.</summary>
    Position,
    /// <summary>Match position and tangent plane.</summary>
    TangentPlane,
    /// <summary>Match position, tangent plane, and curvature.</summary>
    Curvature,
}

/// <summary>A source boundary station and its editing conditions.</summary>
/// <param name="Across">The UV direction across the boundary.</param>
/// <param name="HasDifferential">Whether this station supplies differential constraints.</param>
/// <param name="DirectionSign">The sign used to orient the target tangent.</param>
/// <param name="LocksPosition">Whether all three positional coordinates are constrained.</param>
public readonly record struct BoundaryMatchStation(Vector2d Across, bool HasDifferential, double DirectionSign = 1,
    bool LocksPosition = false);

/// <summary>The target position and differential data for a matched station.</summary>
/// <param name="Position">The target boundary point.</param>
/// <param name="Tangent">The target boundary tangent before orientation.</param>
/// <param name="Normal">The oriented target support normal.</param>
/// <param name="Support">The target surface partial derivatives.</param>
/// <param name="IsCorner">Whether a true corner supplies position alone.</param>
public readonly record struct BoundaryMatchTarget(Point3d Position, Vector3d Tangent, Vector3d Normal,
    SurfaceDerivatives3d Support, bool IsCorner = false);

/// <summary>The measured error of a boundary match.</summary>
/// <param name="Position">The distance between boundary points.</param>
/// <param name="TangentAngleDegrees">The unoriented tangent plane angle in degrees.</param>
/// <param name="RelativeCurvature">The oriented curvature tensor difference divided by its reference magnitude.</param>
public readonly record struct BoundaryMatchResidual(double Position, double TangentAngleDegrees, double RelativeCurvature);

/// <summary>Measures boundary match errors and solves a damped correction in a caller's control basis.</summary>
public static partial class FormBoundaryMatch3d
{
    /// <summary>Continues an outside control using the quadratic finite difference of three inward controls.</summary>
    public static bool TryContinueQuadraticRow(Point3d boundary, Point3d inward, Point3d second, out Point3d continued)
    {
        continued = default;
        if (!boundary.IsFinite || !inward.IsFinite || !second.IsFinite)
            return false;
        var candidate = boundary.OffsetFrom(default).Scale(3).Subtract(inward.OffsetFrom(default).Scale(3))
            .Add(second.OffsetFrom(default)).AsPoint();
        if (!candidate.IsFinite)
            return false;
        continued = candidate;
        return true;
    }

    /// <summary>Tests whether the original target station lies within one tenth of the positional tolerance.</summary>
    public static bool CanRetainStation(Point3d current, Point3d target, double positionTolerance) =>
        current.IsFinite && target.IsFinite && current.OffsetFrom(target).Length <= positionTolerance * .1;

    /// <summary>Finds a candidate closest station on a directed interval of a unit-periodic target.</summary>
    /// <param name="point">The finite query point.</param>
    /// <param name="start">The finite interval start before wrapping.</param>
    /// <param name="sweep">The finite signed interval width.</param>
    /// <param name="evaluate">Evaluates the target at a wrapped station in [0, 1).</param>
    /// <param name="position">Reads the spatial position associated with a target sample.</param>
    /// <returns>The best of the endpoints and the last golden-section candidates.</returns>
    /// <remarks>Exceptions from either callback propagate to the caller.</remarks>
    /// <exception cref="ArgumentException">The query point or interval is nonfinite.</exception>
    /// <exception cref="ArgumentNullException">An evaluation callback is null.</exception>
    public static T FindClosestStation<T>(Point3d point, double start, double sweep, Func<double, T> evaluate,
        Func<T, Point3d> position)
    {
        ArgumentNullException.ThrowIfNull(evaluate);
        ArgumentNullException.ThrowIfNull(position);
        if (!point.IsFinite || !double.IsFinite(start) || !double.IsFinite(sweep) || !double.IsFinite(start + sweep))
            throw new ArgumentException("The query point and interval must be finite.");
        var left = 0d;
        var right = 1d;
        var ratio = (Math.Sqrt(5) - 1) / 2;
        var c = right - ratio * (right - left);
        var d = left + ratio * (right - left);
        var pc = Sample(c);
        var pd = Sample(d);
        for (var i = 0; i < 48; i++)
        {
            if (Distance(pc) <= Distance(pd))
            {
                right = d;
                d = c;
                pd = pc;
                c = right - ratio * (right - left);
                pc = Sample(c);
            }
            else
            {
                left = c;
                c = d;
                pc = pd;
                d = left + ratio * (right - left);
                pd = Sample(d);
            }
        }
        var best = Sample(0);
        Consider(Sample(1));
        Consider(pc);
        Consider(pd);
        return best;

        T Sample(double fraction)
        {
            var wrapped = (start + sweep * fraction) % 1;
            return evaluate(wrapped < 0 ? wrapped + 1 : wrapped);
        }

        double Distance(T sample) => position(sample).OffsetFrom(point).Length;

        void Consider(T sample)
        {
            if (Distance(sample) < Distance(best))
                best = sample;
        }
    }

    /// <summary>Measures position, tangent-plane angle, and relative curvature at one boundary station.</summary>
    /// <param name="source">The current surface derivatives at the source station.</param>
    /// <param name="target">The target position and support derivatives.</param>
    /// <param name="continuity">The requested differential order.</param>
    /// <param name="diagonal">The finite nonnegative form extent used to scale small reference curvatures.</param>
    /// <param name="residual">The requested residuals on success.</param>
    /// <returns>True for a finite positional result and regular requested differential data.</returns>
    public static bool TryMeasureResidual(SurfaceDerivatives3d source, BoundaryMatchTarget target,
        BoundaryMatchContinuity continuity, double diagonal, out BoundaryMatchResidual residual)
    {
        residual = default;
        var distance = source.Position.OffsetFrom(target.Position).Length;
        if (!double.IsFinite(distance) || !(diagonal >= 0 && double.IsFinite(diagonal)) || !IsOrder(continuity))
            return false;
        if (continuity == BoundaryMatchContinuity.Position || target.IsCorner)
        {
            residual = new(distance, 0, 0);
            return true;
        }
        if (!TryGetMatchNormal(source, out var normal) || !FormCurveGeometry3d.TryGetSegmentDirection(target.Normal, out var targetNormal))
            return false;
        var cosine = normal.Dot(targetNormal);
        var angle = Math.Acos(Math.Clamp(Math.Abs(cosine), 0, 1)) * (180 / Math.PI);
        if (continuity == BoundaryMatchContinuity.TangentPlane)
        {
            residual = new(distance, angle, 0);
            return true;
        }
        if (!FormCurveGeometry3d.TryGetSegmentDirection(target.Tangent, out var a) ||
            !FormCurveGeometry3d.TryGetSegmentDirection(targetNormal.Cross(a), out var b) ||
            !TryGetMatchNormal(target.Support, out var supportNormal))
            return false;
        var sourceSign = cosine < 0 ? -1 : 1;
        var targetSign = supportNormal.Dot(targetNormal) < 0 ? -1 : 1;
        var error = 0d;
        var reference = 0d;
        ReadOnlySpan<(Vector3d First, Vector3d Second, int Weight)> measures = [(a, a, 1), (a, b, 2), (b, b, 1)];
        foreach (var (first, second, weight) in measures)
        {
            if (!TryGetMatchCurvature(source, normal, first, second, out var actual) ||
                !TryGetMatchCurvature(target.Support, supportNormal, first, second, out var desired))
                return false;
            var difference = actual * sourceSign - desired * targetSign;
            error += difference * difference * weight;
            reference += desired * desired * weight;
        }
        var curvature = Math.Sqrt(error) / Math.Max(Math.Sqrt(reference), 1 / Math.Max(diagonal, 1e-6));
        if (!double.IsFinite(curvature))
            return false;
        residual = new(distance, angle, curvature);
        return true;
    }

    private static bool IsOrder(BoundaryMatchContinuity order) => order is >= BoundaryMatchContinuity.Position and <= BoundaryMatchContinuity.Curvature;

    private static bool TryGetMatchNormal(SurfaceDerivatives3d jet, out Vector3d normal)
    {
        normal = default;
        var du = jet.DerivativeU;
        var dv = jet.DerivativeV;
        var cross = du.Cross(dv);
        var scale = du.LengthSquared * dv.LengthSquared;
        var norm = cross.LengthSquared;
        if (double.IsNormal(scale) && double.IsNormal(norm))
        {
            if (norm <= 1e-20 * scale)
                return false;
            if (FormCurveGeometry3d.TryGetSegmentDirection(cross, out normal))
                return true;
        }
        if (!du.TryNormalizeDirection(out du) || !dv.TryNormalizeDirection(out dv))
            return false;
        cross = du.Cross(dv);
        return cross.LengthSquared > 1e-20 && cross.TryNormalizeDirection(out normal);
    }

    private static bool TryGetMatchCurvature(SurfaceDerivatives3d jet, Vector3d normal, Vector3d first, Vector3d second, out double curvature)
    {
        curvature = default;
        var du = jet.DerivativeU;
        var dv = jet.DerivativeV;
        var (e, f, g) = (du.LengthSquared, du.Dot(dv), dv.LengthSquared);
        var determinant = e * g - f * f;
        if (!(determinant > 1e-16 * e * g && double.IsFinite(determinant)) || !first.IsFinite || !second.IsFinite)
            return false;
        var a = Coordinates(first);
        var b = Coordinates(second);
        var result = normal.Dot(jet.DerivativeUU.Scale(a.X * b.X)
            .Add(jet.DerivativeUV.Scale(a.X * b.Y + a.Y * b.X)).Add(jet.DerivativeVV.Scale(a.Y * b.Y)));
        if (!double.IsFinite(result))
            return false;
        curvature = result;
        return true;

        Vector2d Coordinates(Vector3d vector)
        {
            var u = vector.Dot(du);
            var v = vector.Dot(dv);
            return new((u * g - v * f) / determinant, (v * e - u * f) / determinant);
        }
    }
}
