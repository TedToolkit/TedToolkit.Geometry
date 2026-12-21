// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts wall, frame_extent, bore pairing and cone extension in solidcore/src/eval/hole_stacks.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private const double HoleBoundaryTolerance = 1e-6;
    private const double HoleCoaxialTolerance = 1e-3;
    private const double HoleParallelDot = 1 - 1e-5;

    /// <summary>Reads the round bores and obround slots from this body's analytic faces and trims.</summary>
    /// <param name="cancellationToken">Cancels recognition and pairing of the bore walls.</param>
    /// <returns>Paired round walls, paired slot ends, and full round walls in recognition order.</returns>
    /// <remarks>Material must lie outside the recognized cylindrical wall. Outward countersinks extend the axial range.
    /// A partial wall must have another compatible half wall to form a bore or slot.</remarks>
    /// <exception cref="InvalidOperationException">The body has more than 20,000 faces.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public ImmutableArray<HoleStackBore> GetHoleStackBores(CancellationToken cancellationToken = default)
    {
        if (_faces.Length > 20_000)
            throw new InvalidOperationException("One hole stack body may have at most 20000 faces.");
        cancellationToken.ThrowIfCancellationRequested();
        var sides = ReadMaterialSides(this);
        var samples = new HoleEdgeSample?[_edges.Length];
        var sampled = new bool[_edges.Length];
        List<HoleWall> walls = [];
        List<HoleCone> cones = [];
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = _faces[i];
            if (sides[i] is not { } side)
                continue;
            try
            {
                switch (ReadHoleSupport(face))
                {
                    case CylinderFaceLabel { Radius: > 0 } c when double.IsFinite(c.Radius) &&
                        ReadHoleSpan(face, side, c.Frame, c, cancellationToken) is { } cylinderSpan:
                        if (ReadHoleWall(face, c, cylinderSpan) is { } wall)
                            walls.Add(wall);
                        break;
                    case ConeFaceLabel c when double.IsFinite(c.RadiusAtOrigin) && double.IsFinite(c.HalfAngleRadians) &&
                        ReadHoleSpan(face, side, c.Frame, null, cancellationToken) is { } coneSpan:
                        cones.Add(new(c.Frame.Origin, c.Frame.ZAxis, c.RadiusAtOrigin, Math.Tan(c.HalfAngleRadians), coneSpan));
                        break;
                }
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
            {
                // An unreadable support supplies no wall or opening.
            }
        }

        for (var i = 0; i < walls.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var cone in cones)
                walls[i] = ExtendHoleWall(walls[i], cone);
        }

        var output = ImmutableArray.CreateBuilder<HoleStackBore>();
        var used = new bool[walls.Count];
        PairWalls(joinHalves: true);
        PairWalls(joinHalves: false);
        foreach (var wall in walls)
            if (wall.Opening is null)
                output.Add(new(wall.Point, wall.Axis, 2 * wall.Radius, wall.Span));
        return output.ToImmutable();

        void PairWalls(bool joinHalves)
        {
            for (var i = 0; i < walls.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var first = walls[i];
                if (used[i] || first.Opening is not { } a)
                    continue;
                for (var j = i + 1; j < walls.Count; j++)
                {
                    var second = walls[j];
                    if (used[j] || second.Opening is not { } b || !TryAlignHoleWalls(first, second, out var separation))
                        continue;
                    var diameter = 2 * first.Radius;
                    if (joinHalves)
                    {
                        if (separation.Length > HoleCoaxialTolerance || a.Dot(b) > -.9)
                            continue;
                        output.Add(new(first.Point, first.Axis, diameter, first.Span));
                    }
                    else
                    {
                        if (!separation.TryNormalizeDirection(out var along) || a.Dot(along) < .9 || b.Dot(along) > -.9)
                            continue;
                        output.Add(new(first.Point.Along(separation, .5), first.Axis, diameter, first.Span,
                            new HoleStackSlot(separation.Length + diameter, along)));
                    }
                    used[i] = used[j] = true;
                    break;
                }
            }
        }

        HoleWall? ReadHoleWall(BrepFace face, CylinderFaceLabel cylinder, ParameterInterval span)
        {
            var uses = new SortedDictionary<int, int>();
            foreach (var id in face.Loops)
                foreach (var edge in GetLoop(id).Edges)
                    uses[edge.Edge.Index] = uses.GetValueOrDefault(edge.Edge.Index) + 1;
            var frame = cylinder.Frame;
            var axis = frame.ZAxis;
            var seam = false;
            var sideCount = 0;
            Point3d firstSide = default;
            Point3d secondSide = default;
            Point3d? rim = null;
            foreach (var (edge, count) in uses)
            {
                if (Sample(edge) is not { } sample)
                    return null;
                if (count >= 2)
                {
                    seam = true;
                    continue;
                }
                var chord = sample.End.OffsetFrom(sample.Start);
                var along = chord.Dot(axis);
                if (chord.Subtract(axis.Scale(along)).Length > HoleBoundaryTolerance)
                    rim ??= sample.Middle;
                else if (Math.Abs(along) > HoleBoundaryTolerance && sideCount < 2)
                {
                    if (sideCount++ == 0)
                        firstSide = sample.Start;
                    else
                        secondSide = sample.Start;
                }
            }
            if (seam)
                return new(frame.Origin, axis, cylinder.Radius, span, null);
            if (sideCount < 2 || rim is not { } middle)
                return null;
            var spread = Math.Abs(Angle(firstSide) - Angle(secondSide));
            if (Math.Abs(Math.Min(spread, Math.Tau - spread) - Math.PI) > .6)
                return null;
            var outward = middle.OffsetFrom(frame.Origin);
            var radial = outward.Subtract(axis.Scale(outward.Dot(axis)));
            return radial.TryNormalizeDirection(out var unit) ? new(frame.Origin, axis, cylinder.Radius, span, unit.Scale(-1)) : null;

            double Angle(Point3d point)
            {
                var direction = point.OffsetFrom(frame.Origin);
                return Math.Atan2(direction.Dot(frame.YAxis), direction.Dot(frame.XAxis));
            }
        }

        HoleEdgeSample? Sample(int edge)
        {
            if (sampled[edge])
                return samples[edge];
            sampled[edge] = true;
            var e = _edges[edge];
            try
            {
                var a = e.Curve.Evaluate(e.Interval.Min);
                var b = e.Curve.Evaluate(e.Interval.Max, SplineKnotSide.Left);
                var mid = e.Curve.Evaluate(e.Interval.Min / 2 + e.Interval.Max / 2);
                if (a.IsFinite && b.IsFinite && mid.IsFinite)
                    samples[edge] = new(a, b, mid);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                // Retain the failed sample so another face sees the same refusal.
            }
            return samples[edge];
        }
    }

    private static IBrepFaceLabel? ReadHoleSupport(BrepFace face)
    {
        if (face.SurfaceLabel is not null)
            return face.SurfaceLabel;
        return face.Surface.RecognizeAnalyticSupport(0) switch
        {
            CylinderSurface3d cylinder => new CylinderFaceLabel(cylinder.Frame, cylinder.Radius),
            ConeSurface3d cone => new ConeFaceLabel(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
            _ => null,
        };
    }

    private ParameterInterval? ReadHoleSpan(BrepFace face, BrepFaceUse side, Frame3d frame,
        CylinderFaceLabel? cylinder, CancellationToken cancellationToken)
    {
        var surface = face.Surface;
        var domain = surface.ActiveSurfaceBounds;
        var middle = domain.Midpoint;
        var axis = frame.ZAxis;
        var (point, du, dv) = surface.EvaluateWithDerivatives(middle.X, middle.Y);
        var offset = point.OffsetFrom(frame.Origin);
        var normalSense = du.Cross(dv).Dot(offset.Subtract(axis.Scale(offset.Dot(axis))));
        // ReadMaterialSides supplies the use facing into the region. The bore test uses the outward normal.
        var oriented = side.IsReversed ? normalSense : -normalSense;
        if (!(oriented < 0) || !double.IsFinite(oriented))
            return null;

        if (cylinder is not null)
        {
            if (ReadCylinderCircularRimExtent(face, cylinder) is { } circular)
                return circular;
            // A swapped chart must measure the actual boundary, including the extrema of curved rims.
            if (ReadCylinderAngleInV(face, frame, cancellationToken) == true)
                return ReadCylinderAxialExtent(face, frame, 1e-5, cancellationToken) is { WithinTolerance: true } extent
                    ? extent.Range : null;
        }

        var axialU = Math.Abs(du.Dot(axis) * domain.Width) > Math.Abs(dv.Dot(axis) * domain.Height);
        return ReadChart(axialU) ?? ReadChart(!axialU);

        ParameterInterval? ReadChart(bool alongU)
        {
            var param = alongU ? domain.U : domain.V;
            var low = Level(param.Min);
            var high = Level(param.Max);
            var extent = new ParameterInterval(low, high);
            if (!double.IsFinite(low) || !double.IsFinite(high) || low == high ||
                !HasSeparableHoleLevels(surface, frame, alongU, high > low))
                return null;

            var trimMin = double.PositiveInfinity;
            var trimMax = double.NegativeInfinity;
            foreach (var id in face.Loops)
            {
                var loop = GetLoop(id);
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    var trim = loop.GetTrim(i);
                    if (trim.Edge.HasValue && !Take(trim.ParameterCurve))
                        return extent;
                }
            }
            return trimMin < trimMax ? new ParameterInterval(Level(trimMin), Level(trimMax)) : extent;

            double Level(double t)
            {
                var p = alongU ? surface.Evaluate(t, middle.Y) : surface.Evaluate(middle.X, t);
                return p.GetSignedProjection(frame.Origin, axis);
            }

            bool Take(ICurve3d? curve)
            {
                if (curve is BoundedUvCurve limited)
                    curve = limited.Source;
                switch (curve)
                {
                    case BSplineCurve2d uv:
                        foreach (var p in uv.ControlPoints)
                            if (!Include(alongU ? p.X : p.Y))
                                return false;
                        return true;
                    case HomogeneousBSplineCurve2d uv:
                        foreach (var p in uv.ControlPoints)
                            if (!(p.Weight > 0) || !Include((alongU ? p.Numerator.X : p.Numerator.Y) / p.Weight))
                                return false;
                        return true;
                    case BSplineCurve spline:
                        foreach (var p in spline.ControlPoints)
                            if (!Include(alongU ? p.X : p.Y))
                                return false;
                        return true;
                    case LineSegment3d line:
                        return alongU ? Include(line.Start.X) && Include(line.End.X) : Include(line.Start.Y) && Include(line.End.Y);
                    default:
                        return false;
                }
            }

            bool Include(double value)
            {
                if (!double.IsFinite(value))
                    return false;
                var bounded = Math.Clamp(value, param.Min, param.Max);
                trimMin = Math.Min(trimMin, bounded);
                trimMax = Math.Max(trimMax, bounded);
                return true;
            }
        }
    }

    private static bool HasSeparableHoleLevels(BSplineSurface surface, Frame3d frame, bool alongU, bool ascending)
    {
        var axial = alongU ? surface.ControlPointCountU : surface.ControlPointCountV;
        var around = alongU ? surface.ControlPointCountV : surface.ControlPointCountU;
        var countV = surface.ControlPointCountV;
        var weights = surface.Weights;
        var axis = frame.ZAxis;
        var roundoff = CertifiedGeometry.Gamma(64) * Math.Max(1, frame.Origin.OffsetFrom(default).Length +
            surface.GetControlNetBounds().Size.Length);
        var previous = Level(0);
        var sign = ascending ? 1 : -1;
        for (var a = 0; a < axial; a++)
        {
            var first = Index(a, 0);
            var level = Level(first);
            if (sign * (level - previous) < -roundoff)
                return false;
            previous = level;
            for (var u = 1; u < around; u++)
            {
                var index = Index(a, u);
                if (Math.Abs(Level(index) - level) > roundoff)
                    return false;
                if (!weights.IsEmpty)
                {
                    // The same angular ratios on each axial row let the angular basis cancel.
                    var ratio = weights[index] / weights[first];
                    var reference = weights[Index(0, u)] / weights[0];
                    if (!double.IsFinite(ratio) || !double.IsFinite(reference) ||
                        Math.Abs(ratio - reference) > CertifiedGeometry.Gamma(64) * Math.Max(ratio, reference))
                        return false;
                }
            }
        }
        return true;

        int Index(int a, int u) => alongU ? a * countV + u : u * countV + a;
        double Level(int i) => surface.ControlPoints[i].GetSignedProjection(frame.Origin, axis);
    }

    private static bool TryAlignHoleWalls(HoleWall a, HoleWall b, out Vector3d separation)
    {
        separation = default;
        var cosine = a.Axis.Dot(b.Axis);
        if (Math.Abs(cosine) < HoleParallelDot || Math.Abs(a.Radius - b.Radius) > HoleBoundaryTolerance)
            return false;
        var gap = b.Point.OffsetFrom(a.Point);
        var along = gap.Dot(a.Axis);
        separation = gap.Subtract(a.Axis.Scale(along));
        var secondLow = cosine >= 0 ? b.Span.Min : -b.Span.Max;
        var secondHigh = cosine >= 0 ? b.Span.Max : -b.Span.Min;
        return Math.Abs(a.Span.Min - (secondLow + along)) <= HoleCoaxialTolerance &&
            Math.Abs(a.Span.Max - (secondHigh + along)) <= HoleCoaxialTolerance;
    }

    private static HoleWall ExtendHoleWall(HoleWall wall, HoleCone cone)
    {
        if (Math.Abs(wall.Axis.Dot(cone.Axis)) < HoleParallelDot)
            return wall;
        var off = cone.Point.OffsetFrom(wall.Point);
        if (off.Subtract(wall.Axis.Scale(off.Dot(wall.Axis))).Length > HoleCoaxialTolerance)
            return wall;
        var mapped = new ParameterInterval(
            cone.Point.Along(cone.Axis, cone.Span.Min).GetSignedProjection(wall.Point, wall.Axis),
            cone.Point.Along(cone.Axis, cone.Span.Max).GetSignedProjection(wall.Point, wall.Axis));
        var old = wall.Span;
        var rim = Math.Max(HoleBoundaryTolerance, wall.Radius * 2e-3);
        var lowerRadius = RadiusAt(old.Min);
        var upperRadius = RadiusAt(old.Max);
        if (Math.Abs(lowerRadius - wall.Radius) <= rim && RadiusAt(mapped.Min) >= lowerRadius - rim &&
            Math.Abs(mapped.Max - old.Min) <= HoleCoaxialTolerance && mapped.Min < old.Min)
            return wall with { Span = new(mapped.Min, old.Max) };
        if (Math.Abs(upperRadius - wall.Radius) <= rim && RadiusAt(mapped.Max) >= upperRadius - rim &&
            Math.Abs(mapped.Min - old.Max) <= HoleCoaxialTolerance && mapped.Max > old.Max)
            return wall with { Span = new(old.Min, mapped.Max) };
        return wall;

        double RadiusAt(double t) => cone.Radius + cone.Slope * wall.Point.Along(wall.Axis, t).GetSignedProjection(cone.Point, cone.Axis);
    }

    private readonly record struct HoleEdgeSample(Point3d Start, Point3d End, Point3d Middle);
    private readonly record struct HoleWall(Point3d Point, Vector3d Axis, double Radius, ParameterInterval Span, Vector3d? Opening);
    private readonly record struct HoleCone(Point3d Point, Vector3d Axis, double Radius, double Slope, ParameterInterval Span);
}
