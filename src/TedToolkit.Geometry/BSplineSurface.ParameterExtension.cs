// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's surface extension in nurbs/srf_adv/p3.rs and ExpandBoundarySpan in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>Specifies the construction used outside a spline surface's active boundary.</summary>
public enum SurfaceExtensionMode
{
    /// <summary>Continues the endpoint span in homogeneous coordinates.</summary>
    MaximumContinuity,

    /// <summary>Reflects the neighboring control rows and matches the tangent plane at the join.</summary>
    Tangent,

    /// <summary>Appends a straight-generator strip, whose tangent plane can jump for varying rational weights.</summary>
    Ruled,

    /// <summary>Reflects the neighboring control rows with a correction for normal curvature.</summary>
    Reflection,
}

public sealed partial class BSplineSurface
{
    private const int MaximumSurfaceReflectionStages = 256;

    /// <summary>Extends one surface axis toward the supplied parameter.</summary>
    /// <param name="parameter">The finite requested parameter for the new boundary.</param>
    /// <param name="axis">The U or V axis to extend.</param>
    /// <param name="mode">The construction at the extended edge.</param>
    /// <returns>The extended surface, or this instance if the parameter is in the active domain.</returns>
    /// <remarks>
    /// The source domain and transverse knot vector retain their parameterization. The endpoint can
    /// snap to the mirror of a nearby interior knot in the natural and reflected modes. At an
    /// unclamped endpoint, the continuation starts at the active boundary.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The parameter, axis, or mode is invalid.</exception>
    /// <exception cref="ArithmeticException">The control net or a required reflection plane cannot be represented.</exception>
    public BSplineSurface ExtendToParameter(double parameter, SurfaceParameterAxis axis,
        SurfaceExtensionMode mode = SurfaceExtensionMode.MaximumContinuity) =>
        ExtendToParameter(parameter, axis, mode, snapEndSpan: true);

    internal BSplineSurface ContinueEndpointSpanTo(double parameter, SurfaceParameterAxis axis) =>
        ExtendToParameter(parameter, axis, SurfaceExtensionMode.MaximumContinuity, snapEndSpan: false);

    private BSplineSurface ExtendToParameter(double parameter, SurfaceParameterAxis axis, SurfaceExtensionMode mode, bool snapEndSpan)
    {
        if (!double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(axis));
        ValidateSurfaceExtensionMode(mode);

        var alongU = axis == SurfaceParameterAxis.U;
        var domain = alongU ? DomainU : DomainV;
        if (domain.Start <= parameter && parameter <= domain.End)
            return this;

        var atStart = parameter < domain.Start;
        if (!double.IsFinite(atStart ? domain.End - parameter : parameter - domain.Start))
            throw new ArithmeticException("The extended parameter interval exceeds the finite range.");

        var knots = alongU ? _knotsU : _knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        var boundary = atStart ? domain.Start : domain.End;
        if (mode == SurfaceExtensionMode.MaximumContinuity)
        {
            var outside = snapEndSpan ? SnapSurfaceExtension(knots, degree, boundary, parameter).Outside : parameter;
            return EditControlLines(alongU, line => (line.ExtendToParameter(outside), null)).First!;
        }

        var clamped = (atStart ? knots[0] : knots[^1]) == boundary ? this :
            EditControlLines(alongU, line => (line.ClampEndpoint(atStart), null)).First!;
        return mode == SurfaceExtensionMode.Ruled ? clamped.AppendRuledSurfaceExtension(parameter, alongU, atStart) :
            clamped.ExtendReflectedSurface(parameter, alongU, atStart, mode == SurfaceExtensionMode.Reflection);
    }

    private BSplineSurface AppendRuledSurfaceExtension(double parameter, bool alongU, bool atStart)
    {
        var degree = alongU ? DegreeU : DegreeV;
        var axisKnots = alongU ? _knotsU : _knotsV;
        var boundary = atStart ? axisKnots[0] : axisKnots[^1];
        var inner = atStart ? axisKnots[degree + 1] : axisKnots[^(degree + 2)];
        var scale = ScaledNumber.From(Math.Abs(parameter - boundary)).Divide(ScaledNumber.From(Math.Abs(inner - boundary)))
            .Multiply(ScaledNumber.From(degree));
        var count = degree + 1;
        var knots = new double[SurfaceExtensionGridSize(2, count)];
        knots.AsSpan(0, count).Fill(Math.Min(parameter, boundary));
        knots.AsSpan(count).Fill(Math.Max(parameter, boundary));

        var lineCount = alongU ? ControlPointCountV : ControlPointCountU;
        var strip = new SurfaceTaylorControl[SurfaceExtensionGridSize(lineCount, count)];
        for (var line = 0; line < lineCount; line++)
        {
            var (point, weight) = ReadSurfaceExtensionControl(alongU, atStart, line, 0);
            var (adjacent, adjacentWeight) = ReadSurfaceExtensionControl(alongU, atStart, line, 1);
            var origin = ScaledVector3d.From(point.OffsetFrom(default));
            var direction = origin.Subtract(ScaledVector3d.From(adjacent.OffsetFrom(default)));
            var end = origin.Add(direction.Scale(scale)).Scale(adjacentWeight);
            var first = CreateWeightedTaylorControl(point, weight);
            var last = new SurfaceTaylorControl(end.X, end.Y, end.Z, adjacentWeight);
            for (var i = 0; i < count; i++)
                strip[line * count + i] = SurfaceTaylorControl.Blend(first, last, i / (double)degree);
        }

        return JoinSurfaceExtension(alongU, atStart, count, knots, strip).RemoveKnot(alongU, boundary, 1e-7, 1).Surface;
    }

    private BSplineSurface ExtendReflectedSurface(double parameter, bool alongU, bool atStart, bool matchCurvature)
    {
        var domain = alongU ? DomainU : DomainV;
        var boundary = atStart ? domain.Start : domain.End;
        var width = domain.End - domain.Start;
        var stages = new Stack<double>();
        var next = parameter;
        while (Math.Abs(next - boundary) > .9313 * width)
        {
            if (stages.Count == MaximumSurfaceReflectionStages)
                throw new ArithmeticException("The requested extension exceeds the surface reflection stage limit.");
            stages.Push(next);
            var smaller = next + (atStart ? .4671 : -.4671) * width;
            if (smaller == next)
                throw new ArithmeticException("A reflection stage cannot be represented in the parameter domain.");
            next = smaller;
        }

        var surface = AppendReflectedSurfaceExtension(next, alongU, atStart, matchCurvature);
        while (stages.TryPop(out var target))
            surface = surface.AppendReflectedSurfaceExtension(target, alongU, atStart, matchCurvature);
        return surface;
    }

    private BSplineSurface AppendReflectedSurfaceExtension(double parameter, bool alongU, bool atStart, bool matchCurvature)
    {
        var axisKnots = alongU ? _knotsU : _knotsV;
        var boundary = atStart ? axisKnots[0] : axisKnots[^1];
        var degree = alongU ? DegreeU : DegreeV;
        var (inside, outside) = SnapSurfaceExtension(axisKnots, degree, boundary, parameter);
        if (inside == boundary)
            throw new ArithmeticException("The reflected interval cannot be represented.");
        var piece = ExtractAxis(alongU, new(Math.Min(inside, boundary), Math.Max(inside, boundary)));
        var pieceKnots = alongU ? piece._knotsU : piece._knotsV;
        var count = pieceKnots.Length - degree - 1;
        var knots = new double[pieceKnots.Length];
        for (var i = 0; i < knots.Length; i++)
        {
            var mirrored = pieceKnots[^(i + 1)];
            knots[i] = mirrored == inside ? outside : boundary + (boundary - mirrored);
            if (!double.IsFinite(knots[i]) ||
                (i > 0 && mirrored != pieceKnots[^i] && !(knots[i] > knots[i - 1])))
                throw new ArithmeticException("Reflection cannot preserve distinct knots in the parameter domain.");
        }
        var lineCount = alongU ? ControlPointCountV : ControlPointCountU;
        var strip = new SurfaceTaylorControl[SurfaceExtensionGridSize(lineCount, count)];
        for (var line = 0; line < lineCount; line++)
        {
            var (point, weight) = piece.ReadSurfaceExtensionControl(alongU, atStart, line, 0);
            var (adjacent, _) = piece.ReadSurfaceExtensionControl(alongU, atStart, line, 1);
            var origin = ScaledVector3d.From(point.OffsetFrom(default));
            var direction = ScaledVector3d.From(adjacent.OffsetFrom(default)).Subtract(origin);
            if (direction.IsZero)
                throw new ArithmeticException("A stationary control row has no reflection plane.");
            var normal = ScaledVector3d.From(direction.Unit(direction.Length));
            strip[line * count] = CreateWeightedTaylorControl(point, weight);
            for (var i = 1; i < count; i++)
            {
                var (control, controlWeight) = piece.ReadSurfaceExtensionControl(alongU, atStart, line, i);
                var delta = ScaledVector3d.From(control.OffsetFrom(default)).Subtract(origin);
                var reflected = origin.Add(delta.Subtract(normal.Scale(normal.Dot(delta).Multiply(ScaledNumber.From(2)))))
                    .Scale(controlWeight);
                strip[line * count + i] = new(reflected.X, reflected.Y, reflected.Z, controlWeight);
            }
        }

        var first = atStart ? pieceKnots[degree + 1] : pieceKnots[^(degree + 2)];
        var second = atStart ? pieceKnots[degree + 2] : pieceKnots[^(degree + 3)];
        piece.CorrectReflectedSurfaceControls(alongU, atStart, degree, count, lineCount,
            Math.Abs(first - boundary), Math.Abs(second - first), matchCurvature && degree > 1, strip);
        return JoinSurfaceExtension(alongU, atStart, count, knots, strip)
            .RemoveKnot(alongU, boundary, 1e-7, matchCurvature ? 2 : 1).Surface;
    }

    private BSplineSurface JoinSurfaceExtension(bool alongU, bool atStart, int count, double[] knots,
        SurfaceTaylorControl[] outwardControls)
    {
        var degree = alongU ? DegreeU : DegreeV;
        var rational = _weights.Length != 0;
        var lineIndex = 0;
        return EditControlLines(alongU, line =>
        {
            var points = new Point3d[count];
            var weights = rational ? new double[count] : [];
            for (var i = 0; i < count; i++)
            {
                var control = outwardControls[lineIndex * count + (atStart ? count - 1 - i : i)];
                var weight = control.Weight.ToDouble();
                if (!(weight > 0 && double.IsFinite(weight)))
                    throw new ArithmeticException("A surface extension weight is nonpositive or nonfinite.");
                points[i] = control.Project(ScaledNumber.From(1).Divide(control.Weight)).ToVector().AsPoint();
                if (rational)
                    weights[i] = weight;
            }
            lineIndex++;
            var extension = new BSplineCurve(degree, points, knots, weights);
            return (atStart ? BSplineCurve.JoinExtension(extension, line) : BSplineCurve.JoinExtension(line, extension), null);
        }).First!;
    }

    private (Point3d Point, ScaledNumber Weight) ReadSurfaceExtensionControl(bool alongU, bool atStart, int line, int depth)
    {
        var count = alongU ? ControlPointCountU : ControlPointCountV;
        var i = atStart ? depth : count - 1 - depth;
        var index = alongU ? i * _countV + line : line * _countV + i;
        return (_controlPoints[index], ScaledNumber.From(_weights.Length == 0 ? 1 : _weights[index]));
    }

    private SurfaceTaylorControl ReadWeightedSurfaceExtensionControl(bool alongU, bool atStart, int line, int depth)
    {
        var (point, weight) = ReadSurfaceExtensionControl(alongU, atStart, line, depth);
        return CreateWeightedTaylorControl(point, weight);
    }

    private static (double Inside, double Outside) SnapSurfaceExtension(ReadOnlySpan<double> knots, int degree,
        double boundary, double parameter)
    {
        var inside = boundary + (boundary - parameter);
        var nearest = inside;
        var gap = double.PositiveInfinity;
        var end = knots.Length - degree - 1;
        for (var i = degree + 1; i < end; i++)
        {
            var distance = Math.Abs(knots[i] - inside);
            if (distance < gap)
            {
                nearest = knots[i];
                gap = distance;
            }
        }
        return gap < 1e-6 * (knots[end] - knots[degree]) ? (nearest, boundary + (boundary - nearest)) :
            (inside, parameter);
    }

    private static int SurfaceExtensionGridSize(int lines, int count) =>
        (long)lines * count <= Array.MaxLength ? lines * count :
            throw new ArithmeticException("The surface extension control grid exceeds the supported size.");

    private static void ValidateSurfaceExtensionMode(SurfaceExtensionMode mode)
    {
        if (mode is < SurfaceExtensionMode.MaximumContinuity or > SurfaceExtensionMode.Reflection)
            throw new ArgumentOutOfRangeException(nameof(mode));
    }
}
