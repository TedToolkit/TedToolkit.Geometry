// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the control bounds and polygon measurements in SmHermiteCurve, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct HermiteCurve3d
{
    /// <summary>Bounds the curve on a closed interval using its coordinate extrema.</summary>
    /// <param name="interval">A subinterval of [0, 1]. Null uses the entire curve.</param>
    /// <exception cref="ArgumentOutOfRangeException">The interval is empty or outside [0, 1].</exception>
    /// <exception cref="ArithmeticException">A coordinate extremum exceeds the finite range.</exception>
    public Bounds3d GetBounds(ParameterInterval? interval = null)
    {
        var domain = interval ?? new ParameterInterval(0, 1);
        if (!(0 <= domain.Min && domain.Min <= domain.Max && domain.Max <= 1))
            throw new ArgumentOutOfRangeException(nameof(interval));
        var bounds = new Bounds3d(EvaluateCore(domain.Min), EvaluateCore(domain.Max));
        var (x, y, z) = GetCoordinateDerivatives();
        IncludeExtrema(x, domain, ref bounds);
        IncludeExtrema(y, domain, ref bounds);
        IncludeExtrema(z, domain, ref bounds);
        return bounds;
    }

    /// <summary>Returns the axis-aligned bounds of the four Bézier controls.</summary>
    /// <exception cref="ArithmeticException">A Bézier control exceeds the finite range.</exception>
    public Bounds3d GetControlBounds()
    {
        Span<Point3d> controls = stackalloc Point3d[4];
        CopyBezierControlPoints(controls);
        return new Bounds3d(controls[0], controls[3]).Include(controls[1]).Include(controls[2]);
    }

    /// <summary>Bounds the Bézier controls in a basis aligned to the endpoint chord and start tangent.</summary>
    /// <remarks>A chord of length at most 1e-6 uses the world axes.</remarks>
    /// <exception cref="ArithmeticException">A control, chord, or basis coordinate exceeds the finite range.</exception>
    public PseudoBox3d GetOrientedControlBounds()
    {
        Span<Point3d> controls = stackalloc Point3d[4];
        CopyBezierControlPoints(controls);
        var chord = End.OffsetFrom(Start);
        if (chord.Length <= 1e-6)
            return new(new Bounds3d(Start, End).Include(controls[1]).Include(controls[2]));

        if (!chord.TryNormalizeDirection(out var direction))
            throw new ArithmeticException("The Hermite chord exceeds the finite range.");
        StartDerivative.TryNormalizeDirection(out var reference);
        if (!Frame3d.TryCreateAxes(direction, reference, out var x, out var y, out var z))
            throw new ArithmeticException("The Hermite control-box basis cannot be constructed.");
        var localStart = Project(controls[0]);
        if (!localStart.IsFinite)
            throw new ArithmeticException("A Hermite control-box coordinate exceeds the finite range.");
        var bounds = new Bounds3d(localStart);
        foreach (var control in controls[1..])
        {
            var point = Project(control);
            if (!point.IsFinite)
                throw new ArithmeticException("A Hermite control-box coordinate exceeds the finite range.");
            bounds = bounds.Include(point);
        }
        if (!PseudoBox3d.TryCreate(x, y, z, bounds, out var box))
            throw new ArithmeticException("The Hermite control-box coordinates cannot be represented.");
        return box;

        Point3d Project(Point3d point)
        {
            var vector = point.OffsetFrom(default);
            return new(vector.Dot(x), vector.Dot(y), vector.Dot(z));
        }
    }

    /// <summary>Encloses the directions of the cubic's three derivative control vectors.</summary>
    /// <exception cref="ArithmeticException">A control or control edge exceeds the finite range.</exception>
    public PolarBox3d GetDerivativeDirectionBounds()
    {
        Span<Point3d> controls = stackalloc Point3d[4];
        CopyBezierControlPoints(controls);
        var result = PolarBox3d.Empty;
        for (var i = 1; i < controls.Length; i++)
        {
            var edge = controls[i].OffsetFrom(controls[i - 1]);
            if (!edge.IsFinite)
                throw new ArithmeticException("A Hermite control edge exceeds the finite range.");
            if (edge.Length >= Line3d.EffectiveZero && edge.TryNormalizeDirection(out var unit))
                result = result.Include(unit);
        }
        return result;
    }

    /// <summary>Returns the maximum distance of the two inner controls to the endpoint segment.</summary>
    /// <remarks>For a chord shorter than 1e-12 it returns the length of the control polygon.</remarks>
    /// <exception cref="ArithmeticException">A control point or distance exceeds the finite range.</exception>
    public double GetChordHeight()
    {
        Span<Point3d> controls = stackalloc Point3d[4];
        CopyBezierControlPoints(controls);
        var start = Start;
        var chord = End.OffsetFrom(start);
        var length = chord.Length;
        if (!double.IsFinite(length))
            throw new ArithmeticException("The Hermite chord exceeds the finite range.");
        var height = length < Line3d.EffectiveZero
            ? controls[1].OffsetFrom(Start).Length + controls[2].OffsetFrom(controls[1]).Length + End.OffsetFrom(controls[2]).Length
            : Math.Max(Distance(controls[1]), Distance(controls[2]));
        if (!double.IsFinite(height))
            throw new ArithmeticException("The Hermite chord height exceeds the finite range.");
        return height;

        double Distance(Point3d point)
        {
            var unit = chord.Divide(length);
            var offset = point.OffsetFrom(start);
            var along = offset.Dot(unit);
            return along <= 0 ? offset.Length : along >= length ? offset.Subtract(chord).Length : offset.Cross(unit).Length;
        }
    }

    /// <summary>Returns the sum of turning angles of the nonzero Bézier control edges, in radians.</summary>
    /// <exception cref="ArithmeticException">A control point or control edge exceeds the finite range.</exception>
    public double GetControlPolygonTurn()
    {
        Span<Point3d> controls = stackalloc Point3d[4];
        CopyBezierControlPoints(controls);
        var previous = default(Vector3d);
        var turn = 0d;
        for (var i = 1; i < controls.Length; i++)
        {
            var edge = controls[i].OffsetFrom(controls[i - 1]);
            if (!edge.IsFinite)
                throw new ArithmeticException("A Hermite control edge exceeds the finite range.");
            if (!edge.TryNormalizeDirection(out var unit))
                continue;
            if (previous != default)
                turn += Math.Atan2(previous.Cross(unit).Length, previous.Dot(unit));
            previous = unit;
        }
        return turn;
    }

    private void IncludeExtrema(CoordinateDerivative coordinate, ParameterInterval domain, ref Bounds3d bounds)
    {
        var (c, b, a, _) = coordinate;
        if (a == 0)
        {
            if (b != 0)
                IncludeParameter(-c / b, domain, ref bounds);
            return;
        }

        var product = 4 * a * c;
        var discriminant = Math.FusedMultiplyAdd(b, b, -product) + Math.FusedMultiplyAdd(-4 * a, c, product);
        if (discriminant < 0)
            return;
        var q = -.5 * (b + Math.CopySign(Math.Sqrt(discriminant), b));
        if (q == 0)
            IncludeParameter(-b / (2 * a), domain, ref bounds);
        else
        {
            IncludeParameter(q / a, domain, ref bounds);
            IncludeParameter(c / q, domain, ref bounds);
        }
    }

    private void IncludeParameter(double parameter, ParameterInterval domain, ref Bounds3d bounds)
    {
        if (domain.Min < parameter && parameter < domain.Max)
            bounds = bounds.Include(EvaluateCore(parameter));
    }
}
