// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts point, line, and isoparametric queries in surface/plane/p1.rs.

namespace TedToolkit.Geometry;

/// <summary>A plane witness at one parameter of a line contact.</summary>
/// <param name="LineParameter">The parameter on the original line.</param>
/// <param name="SurfaceParameters">The plane's original U and V coordinates.</param>
/// <param name="Point">The position evaluated on the plane.</param>
/// <param name="Deviation">The distance to the associated point on the line.</param>
public readonly record struct PlanarLineWitness(double LineParameter, Point2d SurfaceParameters, Point3d Point, double Deviation);

/// <summary>A point contact or a contiguous line interval over a planar rectangle.</summary>
/// <param name="Start">The witness at the lower line parameter.</param>
/// <param name="End">The witness at the upper line parameter. A point uses the same witness twice.</param>
public readonly record struct PlanarLineContact(PlanarLineWitness Start, PlanarLineWitness End)
{
    /// <summary>Gets whether the contact spans more than one line parameter.</summary>
    public bool IsOverlap => Start.LineParameter < End.LineParameter;
}

public sealed partial class PlanarSurface3d
{
    /// <summary>Gets the unit direction oriented by U crossed with V.</summary>
    public Vector3d Normal
    {
        get
        {
            var normal = ScaledVector3d.From(AxisU).Cross(ScaledVector3d.From(AxisV));
            return normal.Unit(normal.Length);
        }
    }

    /// <summary>Gets the UV coordinates of the point's perpendicular projection onto the infinite plane.</summary>
    /// <exception cref="ArgumentException">The point is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A projected coordinate exceeds the finite range.</exception>
    public Point2d GetParameters(Point3d point)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The query point must be finite.", nameof(point));
        return ParametersOfOffset(ScaledPosition(point).Subtract(ScaledPosition(Origin)));
    }

    /// <summary>Drops a finite point onto the plane, with optional constraints in the original chart.</summary>
    /// <param name="target">The spatial point to drop.</param>
    /// <param name="drop">The selected witness, or the default value if no drop meets the conditions.</param>
    /// <param name="domain">A finite closed UV rectangle, or null for the infinite plane.</param>
    /// <param name="mode">The geometric acceptance condition.</param>
    /// <param name="distanceTolerance">The finite nonnegative spatial distance for the on-surface or normal test.</param>
    /// <param name="maximumDistance">The optional maximum spatial distance from the target to the witness.</param>
    /// <remarks>Closest mode finds the constrained Euclidean minimum, including on skew parameter axes.
    /// A normal drop whose perpendicular foot falls near an edge can use that edge within tolerance.</remarks>
    /// <exception cref="ArgumentException">The target is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle, mode, or a distance is invalid.</exception>
    /// <exception cref="ArithmeticException">The projected coordinates or distance exceed the finite range.</exception>
    public bool TryDropPoint(Point3d target, out SurfacePointDrop drop, Bounds2d? domain = null,
        SurfacePointDropMode mode = SurfacePointDropMode.Closest, double distanceTolerance = 1e-8, double? maximumDistance = null)
    {
        if (mode is < SurfacePointDropMode.Closest or > SurfacePointDropMode.OnSurface)
            throw new ArgumentOutOfRangeException(nameof(mode));
        ValidateDistance(distanceTolerance, nameof(distanceTolerance));
        if (maximumDistance is { } limit)
            ValidateDistance(limit, nameof(maximumDistance));
        drop = default;
        var uv = GetParameters(target);
        if (domain is { } box)
        {
            ValidateRectangle(box, nameof(domain));
            if (mode == SurfacePointDropMode.Normal &&
                !box.Contains(uv, distanceTolerance / Math.Max(AxisU.Length, AxisV.Length)))
                return false;
            if (!box.Contains(uv))
                uv = ClosestBoundaryParameters(target, box);
        }
        var point = Evaluate(uv.X, uv.Y);
        var distance = ReadDistance(target, point);
        if (mode == SurfacePointDropMode.OnSurface && distance > distanceTolerance ||
            maximumDistance is { } max && distance > max)
            return false;
        drop = new(uv, point, distance, false);
        return true;
    }

    /// <summary>Extracts the exact V-direction line at fixed U as a degree-one spline.</summary>
    /// <param name="u">The fixed plane parameter.</param>
    /// <param name="interval">The finite positive interval in the plane's original V units.</param>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or the interval is invalid.</exception>
    /// <exception cref="ArithmeticException">An evaluated endpoint exceeds the finite range.</exception>
    public BSplineCurve CreateIsoCurveAtU(double u, ParameterInterval interval) => CreateIsoCurve(u, interval, fixedU: true);

    /// <summary>Extracts the exact U-direction line at fixed V as a degree-one spline.</summary>
    /// <param name="v">The fixed plane parameter.</param>
    /// <param name="interval">The finite positive interval in the plane's original U units.</param>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or the interval is invalid.</exception>
    /// <exception cref="ArithmeticException">An evaluated endpoint exceeds the finite range.</exception>
    public BSplineCurve CreateIsoCurveAtV(double v, ParameterInterval interval) => CreateIsoCurve(v, interval, fixedU: false);

    /// <summary>Finds point contact or overlap between a line and a closed planar rectangle.</summary>
    /// <param name="line">The line with finite position and a non-negligible direction.</param>
    /// <param name="domain">The finite closed UV rectangle.</param>
    /// <param name="interval">The optional closed range in the line's own parameters.</param>
    /// <param name="distanceTolerance">The finite nonnegative distance tolerance in model units.</param>
    /// <returns>The bounded contact, or null when no witness meets the domain and distance criteria.</returns>
    /// <exception cref="ArgumentException">The line's origin or direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle, interval, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A required projected coordinate or distance exceeds the finite range.</exception>
    public PlanarLineContact? IntersectLine(Line3d line, Bounds2d domain, ParameterInterval? interval = null,
        double distanceTolerance = 1e-8)
    {
        ValidateRectangle(domain, nameof(domain));
        ValidateDistance(distanceTolerance, nameof(distanceTolerance));
        if (interval is { } range && (range.HasNegativeLength || double.IsNaN(range.Min) || double.IsNaN(range.Max)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (!line.Origin.IsFinite || !line.Direction.TryGetLengthAndDirection(out var speed, out var direction) ||
            speed < Line3d.EffectiveZero)
            throw new ArgumentException("A finite origin and non-negligible line direction are required.", nameof(line));

        var normal = Normal;
        if (Math.Abs(normal.Dot(direction)) >= Math.Sin(Math.PI / 1_800_000))
        {
            var axis = ScaledVector3d.From(normal);
            var offset = ScaledPosition(Origin).Subtract(ScaledPosition(line.Origin));
            var parameter = offset.Dot(axis).Divide(ScaledVector3d.From(line.Direction).Dot(axis)).ToDouble();
            if (!double.IsFinite(parameter) || interval is { } limit && !limit.Contains(parameter))
                return null;
            var contact = ReadLineWitness(line, parameter, domain);
            return contact.Deviation <= distanceTolerance ? new(contact, contact) : null;
        }

        if (!TryClipLine(line, domain, out var clipped) ||
            interval is { } bound && !clipped.TryIntersect(bound, out clipped))
            return null;
        var start = ReadLineWitness(line, clipped.Min, domain);
        var end = clipped.Length == 0 ? start : ReadLineWitness(line, clipped.Max, domain);
        return Math.Max(start.Deviation, end.Deviation) <= distanceTolerance ? new(start, end) : null;
    }

    private BSplineCurve CreateIsoCurve(double fixedParameter, ParameterInterval interval, bool fixedU)
    {
        if (!(interval.Length > 0 && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        var start = fixedU ? Evaluate(fixedParameter, interval.Min) : Evaluate(interval.Min, fixedParameter);
        var end = fixedU ? Evaluate(fixedParameter, interval.Max) : Evaluate(interval.Max, fixedParameter);
        return new(1, [start, end], [interval.Min, interval.Min, interval.Max, interval.Max]);
    }

    private Point2d ClosestBoundaryParameters(Point3d target, Bounds2d bounds)
    {
        Span<Point2d> choices = stackalloc Point2d[4];
        var lo = bounds.Min;
        var hi = bounds.Max;
        choices[0] = AlongEdge(lo.X, bounds.V, fixedU: true);
        choices[1] = AlongEdge(hi.X, bounds.V, fixedU: true);
        choices[2] = AlongEdge(lo.Y, bounds.U, fixedU: false);
        choices[3] = AlongEdge(hi.Y, bounds.U, fixedU: false);
        var best = choices[0];
        var distance = ReadDistance(target, Evaluate(best.X, best.Y));
        foreach (var uv in choices[1..])
        {
            var candidateDistance = ReadDistance(target, Evaluate(uv.X, uv.Y));
            if (candidateDistance < distance)
            {
                best = uv;
                distance = candidateDistance;
            }
        }
        return best;

        Point2d AlongEdge(double fixedValue, ParameterInterval varying, bool fixedU)
        {
            var axis = ScaledVector3d.From(fixedU ? AxisV : AxisU);
            var fixedAxis = ScaledVector3d.From(fixedU ? AxisU : AxisV);
            var offset = ScaledPosition(target).Subtract(ScaledPosition(Origin)).Subtract(fixedAxis.Scale(ScaledNumber.From(fixedValue)));
            var projected = varying.Clamp(offset.Dot(axis).Divide(axis.Dot(axis)).ToDouble());
            return fixedU ? new(fixedValue, projected) : new(projected, fixedValue);
        }
    }

    private Point2d ParametersOfOffset(ScaledVector3d offset)
    {
        var u = ScaledVector3d.From(AxisU);
        var v = ScaledVector3d.From(AxisV);
        var n = u.Cross(v);
        var determinant = n.Dot(n);
        var result = new Point2d(offset.Cross(v).Dot(n).Divide(determinant).ToDouble(),
            u.Cross(offset).Dot(n).Divide(determinant).ToDouble());
        if (!double.IsFinite(result.X) || !double.IsFinite(result.Y))
            throw new ArithmeticException("The projected parameters exceed double precision.");
        return result;
    }

    private PlanarLineWitness ReadLineWitness(Line3d line, double parameter, Bounds2d domain)
    {
        var source = line.Evaluate(parameter);
        var uv = GetParameters(source);
        if (!domain.Contains(uv))
            uv = ClosestBoundaryParameters(source, domain);
        var point = Evaluate(uv.X, uv.Y);
        return new(parameter, uv, point, ReadDistance(point, source));
    }

    private bool TryClipLine(Line3d line, Bounds2d domain, out ParameterInterval result)
    {
        var uv = GetParameters(line.Origin);
        var delta = ParametersOfOffset(ScaledVector3d.From(line.Direction));
        var minimum = double.NegativeInfinity;
        var maximum = double.PositiveInfinity;
        result = default;
        if (!Clip(domain.U, uv.X, delta.X) || !Clip(domain.V, uv.Y, delta.Y) ||
            !double.IsFinite(minimum) || !double.IsFinite(maximum))
            return false;
        result = new(minimum, maximum);
        return true;

        bool Clip(ParameterInterval axis, double from, double step)
        {
            if (step == 0)
                return axis.Contains(from);
            var a = (axis.Min - from) / step;
            var b = (axis.Max - from) / step;
            minimum = Math.Max(minimum, Math.Min(a, b));
            maximum = Math.Min(maximum, Math.Max(a, b));
            return minimum <= maximum;
        }
    }

    private static double ReadDistance(Point3d first, Point3d second)
    {
        var distance = first.OffsetFrom(second).Length;
        return double.IsFinite(distance) ? distance : throw new ArithmeticException("The witness distance exceeds double precision.");
    }

    private static ScaledVector3d ScaledPosition(Point3d point) => ScaledVector3d.From(point.OffsetFrom(default));

    private static void ValidateRectangle(Bounds2d domain, string name)
    {
        if (!(domain.IsValid && domain.IsBounded && double.IsFinite(domain.Width) && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(name);
    }

    private static void ValidateDistance(double value, string name)
    {
        if (!(value >= 0 && double.IsFinite(value)))
            throw new ArgumentOutOfRangeException(name);
    }
}
