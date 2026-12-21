// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Analytic inward support construction for the annular-sector stock in the native shell/STEP boundary-move regression.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryShellAnnularSectorSphericalCut(BrepFaceId opening, double wall, double tolerance,
        CancellationToken cancellationToken)
    {
        // This construction assigns the original material to the first Boolean operand.
        // Generated lining faces have no source attribute or history correspondence yet.
        if (_vertices.Any(vertex => vertex.MassAttribute is not null) ||
            _edges.Any(edge => edge.MassAttribute is not null) ||
            _faces.Any(face => face.MassAttribute is not null || face.ProceduralBlend is not null ||
                face.ProceduralSweep is not null || face.DraftedSurface is not null ||
                face.ScrewSweepDefinition is not null || face.NativeScrewProvenance is not null ||
                face.SurfaceLabel is CylinderFaceLabel { RoundDefinition: not null }))
            return null;

        try
        {
            var (_, resolution) = ReadPlanarCellFrame(wall, tolerance);
            var planes = new List<(BrepFaceId Face, Point3d Origin, Vector3d Normal)>();
            var cylinders = new List<CylinderSurface3d>();
            SphereSurface3d? sphere = null;
            foreach (var (face, index) in _faces.Select((face, index) => (face, index)))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = new BrepFaceId(index);
                var plane = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0);
                if (plane is null && TryReadPlanarWallSupport(face.Surface, out var boundedPlane, out _, out var shift) &&
                    shift <= resolution)
                    plane = boundedPlane;
                if (plane is not null && face.SurfaceLabel is null)
                {
                    if (!plane.AxisU.TryNormalizeDirection(out var u) || !plane.AxisV.TryNormalizeDirection(out var v) ||
                        !u.Cross(v).TryNormalizeDirection(out var normal))
                        return null;
                    if (ReadOutwardFaceUse(id).IsReversed)
                        normal = normal.Scale(-1);
                    planes.Add((id, plane.Origin, normal));
                    continue;
                }

                var support = face.SurfaceLabel switch
                {
                    null => face.Surface.RecognizeAnalyticSupport(0),
                    CylinderFaceLabel label => new CylinderSurface3d(label.Frame, label.Radius),
                    SphereFaceLabel label => new SphereSurface3d(label.Frame, label.Radius),
                    BallPatchLabel label => new SphereSurface3d(Frame3d.Identity.Translate(label.Center.OffsetFrom(default)), label.Radius),
                    _ => null,
                };
                if (support is null || !face.Surface.LiesOnAnalyticSupport(support))
                    return null;
                if (support is CylinderSurface3d cylinder)
                {
                    cylinders.Add(cylinder);
                }
                else if (support is SphereSurface3d cutSphere)
                {
                    if (sphere is not null && (Math.Abs(sphere.Radius - cutSphere.Radius) > resolution ||
                        sphere.Frame.Origin.OffsetFrom(cutSphere.Frame.Origin).Length > resolution))
                        return null;
                    sphere ??= cutSphere;
                }
                else
                    return null;
            }

            if (sphere is null || cylinders.Count < 2 || planes.Count != 4)
                return null;
            var inner = cylinders.MinBy(cylinder => cylinder.Radius)!;
            var outer = cylinders.MaxBy(cylinder => cylinder.Radius)!;
            var axis = outer.Frame.ZAxis;
            var origin = outer.Frame.Origin;
            if (!(outer.Radius - inner.Radius > 2 * (wall + tolerance)))
                return null;
            foreach (var cylinder in cylinders)
            {
                if (cylinder.Frame.ZAxis.Cross(axis).Length > 1e-12 ||
                    cylinder.Frame.Origin.OffsetFrom(origin).Cross(axis).Length > resolution ||
                    Math.Min(Math.Abs(cylinder.Radius - inner.Radius), Math.Abs(cylinder.Radius - outer.Radius)) > resolution)
                    return null;
            }

            var axial = planes.Where(plane => plane.Normal.Cross(axis).Length <= 1e-12).ToArray();
            var radial = planes.Where(plane => Math.Abs(plane.Normal.Dot(axis)) <= 1e-12 &&
                Math.Abs(plane.Origin.OffsetFrom(origin).Dot(plane.Normal)) <= resolution).ToArray();
            if (axial.Length != 2 || radial.Length != 2 || radial.All(plane => plane.Face != opening))
                return null;
            var stationary = radial.Single(plane => plane.Face == opening);
            var closed = radial.Single(plane => plane.Face != opening);
            if (!TryReadAnnularCapRay(closed.Face, origin, axis, closed.Normal, out var start) ||
                !TryReadAnnularCapRay(stationary.Face, origin, axis, stationary.Normal, out var end))
                return null;
            // The radial cap normal is negative angular at the start and positive
            // angular at the end. Its sign fixes the sense of the reconstructed revolution.
            if (closed.Normal.Dot(axis.Cross(start)) > 0)
                axis = axis.Scale(-1);
            if (stationary.Normal.Dot(axis.Cross(end)) < 1 - 1e-12 ||
                !Frame3d.TryCreateFromStep(origin, axis, start, out var frame))
                return null;

            var sweep = Math.Atan2(axis.Dot(start.Cross(end)), start.Dot(end));
            if (sweep <= 0)
                sweep += Math.Tau;
            var newInner = inner.Radius + wall;
            // The extended opening must stay clear of the closed radial cap through
            // the omitted wedge, including its largest angular extension at the inner wall.
            if (!(sweep > Math.PI && sweep + 2 * Math.Asin(wall / newInner) < Math.Tau))
                return null;
            var firstHeight = axial[0].Origin.OffsetFrom(origin).Dot(axis);
            var secondHeight = axial[1].Origin.OffsetFrom(origin).Dot(axis);
            var low = Math.Min(firstHeight, secondHeight);
            var high = Math.Max(firstHeight, secondHeight);
            var lowCap = firstHeight < secondHeight ? axial[0] : axial[1];
            var highCap = firstHeight < secondHeight ? axial[1] : axial[0];
            if (!(high - low > 2 * (wall + tolerance)) ||
                lowCap.Normal.Dot(axis) > -1 + 1e-12 || highCap.Normal.Dot(axis) < 1 - 1e-12)
                return null;

            // Matching analytic support equations alone does not identify a trimmed
            // material set. The reconstructed stock supplies the expected oriented
            // trims. Compare these directly; intersecting two coincident Boolean
            // operands would itself require a separate contact reconstruction.
            var profile = new Point3d[]
            {
                origin.Along(frame.XAxis, inner.Radius).Along(axis, high),
                origin.Along(frame.XAxis, outer.Radius).Along(axis, high),
                origin.Along(frame.XAxis, outer.Radius).Along(axis, low),
                origin.Along(frame.XAxis, inner.Radius).Along(axis, low),
            };
            var generators = Enumerable.Range(0, profile.Length).Select(index =>
                new LineSegment3d(profile[index], profile[(index + 1) % profile.Length]).ToBSplineCurve()).ToArray();
            var ring = BrepPrimitives.CreateRotationalSweep(generators, origin, axis, sweep * (180 / Math.PI),
                capEnds: true, tolerance: tolerance);
            var rebuilt = Boolean(ring, BrepPrimitives.CreateSphere(sphere.Frame, sphere.Radius),
                BrepBooleanOperation.Difference, tolerance, cancellationToken);
            if (rebuilt.GetMaterialCensus() != (1, 0) ||
                !MatchesAnnularSectorBoundary(rebuilt, Math.Min(Tolerance, tolerance) / 8, cancellationToken))
                return null;

            // The two radial profiles meet their offset supports at authentic
            // circle/line intersections. The stationary opening continues past its
            // original plane, avoiding coincident cavity caps at the shell rim.
            var outerArc = InsetArc(outer.Radius - wall, reversed: false);
            var innerArc = InsetArc(newInner, reversed: true);
            var region = new PlanarProfileRegion(new([outerArc, new ProfileLine(outerArc.End, innerArc.Start),
                innerArc, new ProfileLine(innerArc.End, outerArc.Start)]));
            var prism = BrepPrimitives.CreateProfilePrism(region, frame, low + wall, high - wall,
                joinTolerance: Math.Min(1e-7, tolerance / 8), zoneTolerance: tolerance);
            var grownSphere = BrepPrimitives.CreateSphere(sphere.Frame, sphere.Radius + wall);
            var cavity = Boolean(prism, grownSphere, BrepBooleanOperation.Difference, tolerance, cancellationToken);
            if (!cavity.IsManifoldSolid || cavity.GetMaterialCensus() != (1, 0))
                return null;

            // A strict interior station on the selected cap proves that the cavity
            // actually crosses the opening, including when the enlarged sphere
            // consumes part of that cap.
            var openingPoint = origin.Along(end, double.Lerp(inner.Radius, outer.Radius, .5))
                .Along(axis, double.Lerp(low, high, .5));
            if (!(openingPoint.OffsetFrom(sphere.Frame.Origin).Length > sphere.Radius + wall + tolerance))
                return null;
            cancellationToken.ThrowIfCancellationRequested();
            var openingMaterial = cavity.ClassifyPoint(openingPoint, includeBoundary: false, tolerance: tolerance,
                bodyTolerance: tolerance);
            if (openingMaterial.Region is not { } openingRegion ||
                cavity.GetRegion(openingRegion) is { IsExterior: true } or { IsVoid: true })
                return null;
            var shell = Boolean(this, cavity, BrepBooleanOperation.Difference, tolerance, cancellationToken);
            return shell.GetMaterialCensus() == (1, 0) ? shell : null;

            ProfileArc InsetArc(double radius, bool reversed)
            {
                var a = Math.Asin(wall / radius);
                var b = sweep + a;
                return new(default, radius, reversed ? b : a, reversed ? a - b : b - a);
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            // Unresolved analytic support, material equivalence, or cavity assembly
            // leaves the original operand available for the remaining shell pathways.
            return null;
        }
    }

    private bool MatchesAnnularSectorBoundary(Brep reference, double fit, CancellationToken cancellationToken)
    {
        if (!(fit > 0) || _faces.Length != reference._faces.Length || _vertices.Length != reference._vertices.Length ||
            _edges.Length != reference._edges.Length || _loops.Length != reference._loops.Length ||
            !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !reference.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return false;

        // A one-to-one correspondence of outward charts, ordered loops, shared edge
        // occurrences and vertices certifies the winding of every material face.
        // The full-interval trim comparisons bound the boundary deformation in
        // these charts, including every curved intersection segment.
        var unused = Enumerable.Range(0, reference._faces.Length).ToHashSet();
        var edges = new Dictionary<BrepEdgeId, (BrepEdgeId Edge, bool Reversed)>();
        var vertices = new Dictionary<BrepVertexId, BrepVertexId>();
        for (var index = 0; index < _faces.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(index);
            var a = GetFace(id);
            var matchedIndex = -1;
            List<(BrepTrim Actual, BrepTrim Reference, bool Reversed)>? matchedTrims = null;
            foreach (var candidate in unused)
            {
                var otherId = new BrepFaceId(candidate);
                var b = reference.GetFace(otherId);
                if (a.Loops.Length != b.Loops.Length || a.Loops.IsEmpty)
                    continue;
                var flipped = ReadOutwardFaceUse(id).IsReversed != reference.ReadOutwardFaceUse(otherId).IsReversed;
                if (!TryReadAnnularComparisonChart(a, b, flipped, fit, cancellationToken, out var map, out var uvFit))
                    continue;
                var pairs = MatchLoops(a, b, flipped, map, uvFit);
                if (pairs is null)
                    continue;
                if (matchedIndex >= 0)
                    return false;
                matchedIndex = candidate;
                matchedTrims = pairs;
            }
            if (matchedTrims is null || !unused.Remove(matchedIndex))
                return false;
            foreach (var (actual, predicted, reversed) in matchedTrims)
            {
                if (actual.Edge is { } actualEdge && predicted.Edge is { } predictedEdge)
                {
                    var left = GetEdge(actualEdge);
                    var right = reference.GetEdge(predictedEdge);
                    if (!Bind(edges, actualEdge, (predictedEdge, reversed)) ||
                        !MatchVertex(left.StartVertex, reversed ? right.EndVertex : right.StartVertex) ||
                        !MatchVertex(left.EndVertex, reversed ? right.StartVertex : right.EndVertex))
                        return false;
                }
                else if (!MatchVertex(actual.SingularVertex, predicted.SingularVertex))
                    return false;
            }
        }
        return edges.Count == _edges.Length && vertices.Count == _vertices.Length &&
            edges.Values.Select(pair => pair.Edge).Distinct().Count() == reference._edges.Length;

        List<(BrepTrim Actual, BrepTrim Reference, bool Reversed)>? MatchLoops(BrepFace a, BrepFace b, bool flip,
            Transform3d map, double limit)
        {
            var paired = new List<(BrepTrim, BrepTrim, bool)>();
            var available = Enumerable.Range(0, b.Loops.Length).ToHashSet();
            for (var i = 0; i < a.Loops.Length; i++)
            {
                var left = GetLoop(a.Loops[i]);
                List<(BrepTrim, BrepTrim, bool)>? selected = null;
                var selectedIndex = -1;
                foreach (var j in available)
                {
                    if ((i == 0) != (j == 0))
                        continue;
                    var right = reference.GetLoop(b.Loops[j]);
                    if (left.TrimCount != right.TrimCount || left.TrimCount == 0)
                        continue;
                    for (var start = 0; start < right.TrimCount; start++)
                    {
                        var trial = new List<(BrepTrim, BrepTrim, bool)>(left.TrimCount);
                        for (var k = 0; k < left.TrimCount; k++)
                        {
                            var first = left.GetTrim(k);
                            var second = right.GetTrim((start + (flip ? right.TrimCount - k : k)) % right.TrimCount);
                            var reversed = first.IsReversed ^ second.IsReversed ^ flip;
                            if (first.Edge.HasValue != second.Edge.HasValue ||
                                first.SingularVertex.HasValue != second.SingularVertex.HasValue ||
                                !TrimFits(first.ParameterCurve, second.ParameterCurve, reversed, map, limit, cancellationToken))
                                break;
                            trial.Add((first, second, reversed));
                        }
                        if (trial.Count != left.TrimCount)
                            continue;
                        if (selected is not null)
                            return null;
                        selected = trial;
                        selectedIndex = j;
                    }
                }
                if (selected is null || !available.Remove(selectedIndex))
                    return null;
                paired.AddRange(selected);
            }
            return paired;
        }

        bool MatchVertex(BrepVertexId? a, BrepVertexId? b)
        {
            if (!a.HasValue || !b.HasValue)
                return a.HasValue == b.HasValue;
            return (new RoundedVector3d(GetVertex(a.Value).Point) - new RoundedVector3d(reference.GetVertex(b.Value).Point))
                .ScaledLength().High <= fit && Bind(vertices, a.Value, b.Value);
        }

        static bool Bind<T, TValue>(Dictionary<T, TValue> map, T actual, TValue predicted)
            where T : struct, IEquatable<T> where TValue : struct, IEquatable<TValue>
        {
            if (map.TryGetValue(actual, out var existing))
                return existing.Equals(predicted);
            return !map.ContainsValue(predicted) && map.TryAdd(actual, predicted);
        }
    }

    private static bool TryReadAnnularComparisonChart(BrepFace actual, BrepFace reference, bool flipped, double fit,
        CancellationToken cancellationToken, out Transform3d map, out double uvFit)
    {
        map = default;
        uvFit = 0;
        var a = actual.Surface;
        var b = reference.Surface;
        var firstPlane = actual.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(a, relativeTolerance: 0);
        var secondPlane = reference.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(b, relativeTolerance: 0);
        if ((firstPlane is null) != (secondPlane is null))
            return false;
        if (firstPlane is not null && secondPlane is not null)
        {
            var zero = firstPlane.GetParameters(secondPlane.Origin);
            var u = firstPlane.GetParameters(secondPlane.Origin.Along(secondPlane.AxisU, 1));
            var v = firstPlane.GetParameters(secondPlane.Origin.Along(secondPlane.AxisV, 1));
            map = new(new(zero.X, zero.Y, 0), new(u.X - zero.X, u.Y - zero.Y, 0),
                new(v.X - zero.X, v.Y - zero.Y, 0), new(0, 0, 1));
            if ((map.XAxis.Cross(map.YAxis).Z < 0) != flipped)
                return false;
            var domain = b.ActiveSurfaceBounds;
            foreach (var x in new[] { domain.Min.X, domain.Max.X })
            foreach (var y in new[] { domain.Min.Y, domain.Max.Y })
            {
                var p = new RoundedVector3d(map.Origin) + new RoundedVector3d(map.XAxis) * x +
                    new RoundedVector3d(map.YAxis) * y;
                var actualPoint = new RoundedVector3d(firstPlane.Origin) + new RoundedVector3d(firstPlane.AxisU) * p.X +
                    new RoundedVector3d(firstPlane.AxisV) * p.Y;
                var expectedPoint = new RoundedVector3d(secondPlane.Origin) + new RoundedVector3d(secondPlane.AxisU) * x +
                    new RoundedVector3d(secondPlane.AxisV) * y;
                if ((actualPoint - expectedPoint).ScaledLength().High > fit)
                    return false;
            }
            var speed = new RoundedVector3d(firstPlane.AxisU).ScaledLength().TightAdd(
                new RoundedVector3d(firstPlane.AxisV).ScaledLength());
            uvFit = ((RoundedInterval)fit).TightDivide(speed).Low;
            return uvFit > 0;
        }

        if (a.CoverCoincidentCore(b, b.ActiveSurfaceBounds, fit, flipped, cancellationToken, allowWrappedSeams: false)
            is not { Status: CoincidentSurfaceCoverStatus.Covered, OtherMap: { IsAffine: true } chart } ||
            chart.ReversesOrientation != flipped || chart.TargetDomain != a.ActiveSurfaceBounds)
            return false;
        var min = chart.SourceDomain.Min;
        var p0 = chart.Map(min);
        var pu = chart.Map(new(chart.SourceDomain.Max.X, min.Y));
        var pv = chart.Map(new(min.X, chart.SourceDomain.Max.Y));
        var axisU = new Vector3d((pu.X - p0.X) / chart.SourceDomain.Width, (pu.Y - p0.Y) / chart.SourceDomain.Width, 0);
        var axisV = new Vector3d((pv.X - p0.X) / chart.SourceDomain.Height, (pv.Y - p0.Y) / chart.SourceDomain.Height, 0);
        map = new(new Point3d(p0.X, p0.Y, 0).Along(axisU, -min.X).Along(axisV, -min.Y), axisU, axisV, new(0, 0, 1));
        var mapError = 0d;
        foreach (var x in new[] { min.X, chart.SourceDomain.Max.X })
        foreach (var y in new[] { min.Y, chart.SourceDomain.Max.Y })
        {
            var expected = chart.Map(new(x, y));
            var mapped = new RoundedVector3d(map.Origin) + new RoundedVector3d(map.XAxis) * x +
                new RoundedVector3d(map.YAxis) * y;
            mapError = Math.Max(mapError,
                (mapped - new RoundedVector3d(new Point3d(expected.X, expected.Y, 0))).ScaledLength().High);
        }
        uvFit = ((RoundedInterval)ReadAnnularUvComparisonTolerance(a, fit)).TightSubtract(mapError).Low;
        return uvFit > 0;
    }

    private static double ReadAnnularUvComparisonTolerance(BSplineSurface surface, double fit)
    {
        var origin = new RoundedVector3d(surface.ControlPoints[0]);
        var reach = 0d;
        foreach (var point in surface.ControlPoints)
            reach = Math.Max(reach, (new RoundedVector3d(point) - origin).ScaledLength().High);
        var smallestWeight = 1d;
        var largestWeight = 1d;
        foreach (var weight in surface.Weights)
        {
            smallestWeight = Math.Min(smallestWeight, weight);
            largestWeight = Math.Max(largestWeight, weight);
        }
        // For a centered positive-weight net, the quotient derivative bounds are
        // 4*d*reach*wMax/(minimumSpan*wMin) on both parameter axes.
        var factor = ((RoundedInterval)reach).TightMultiply(4).TightMultiply(largestWeight).TightDivide(smallestWeight);
        var rate = ((RoundedInterval)surface.DegreeU).TightDivide(MinimumSpan(surface.KnotsU))
            .TightAdd(((RoundedInterval)surface.DegreeV).TightDivide(MinimumSpan(surface.KnotsV)));
        return ((RoundedInterval)fit).TightDivide(factor.TightMultiply(rate)).Low;

        static double MinimumSpan(ReadOnlySpan<double> knots)
        {
            var smallest = double.PositiveInfinity;
            for (var i = 1; i < knots.Length; i++)
                if (knots[i] > knots[i - 1])
                    smallest = Math.Min(smallest, ((RoundedInterval)knots[i]).TightSubtract(knots[i - 1]).Low);
            return smallest;
        }
    }

    private static bool TrimFits(ICurve3d? actual, ICurve3d? reference, bool reversed, Transform3d map, double limit,
        CancellationToken cancellationToken)
    {
        if (actual is null || reference is null)
            return false;
        var aRange = new ParameterInterval(actual.DomainStart, actual.DomainEnd);
        var bRange = new ParameterInterval(reference.DomainStart, reference.DomainEnd);
        if (!(aRange.Length > 0 && double.IsFinite(aRange.Length) && bRange.Length > 0 && double.IsFinite(bRange.Length)))
            return false;
        // Pair the cuts of both original clocks. Each side uses its actual knot
        // value where it has one. This provides a continuous, monotone, piecewise
        // affine correspondence without rounding a reparameterized control net.
        var clock = new SortedDictionary<double, (double? First, double? Second)>
        {
            [0] = (aRange.Min, reversed ? bRange.Max : bRange.Min),
            [1] = (aRange.Max, reversed ? bRange.Min : bRange.Max),
        };
        if (!ReadCuts(actual, aRange, first: true) || !ReadCuts(reference, bRange, first: false) || clock.Count > 8192)
            return false;

        var previousA = aRange.Min;
        var previousB = reversed ? bRange.Max : bRange.Min;
        var translation = new RoundedVector3d(map.Origin);
        var axisU = new RoundedVector3d(map.XAxis);
        var axisV = new RoundedVector3d(map.YAxis);
        var axisW = new RoundedVector3d(map.ZAxis);
        foreach (var (fraction, pair) in clock.Skip(1))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = pair.First ?? aRange.Evaluate(fraction);
            var b = pair.Second ?? bRange.Evaluate(reversed ? 1 - fraction : fraction);
            if (a < previousA || (reversed ? b > previousB : b < previousB))
                return false;
            if (!CertifiedCurveSegments.TryRead(actual, new(previousA, a), reversed: false, subdivisionDepth: 0, out var left) ||
                !CertifiedCurveSegments.TryRead(reference, new(Math.Min(previousB, b), Math.Max(previousB, b)),
                    reversed, subdivisionDepth: 0, out var right) || left.Count != 1 || right.Count != 1)
                return false;
            // Apply the affine UV map to the enclosed homogeneous coefficients.
            // This accounts for map, extraction and weight arithmetic together.
            var transformed = right[0];
            for (var i = 0; i < transformed.Length; i++)
            {
                var control = transformed[i];
                var point = translation * control.Weight + axisU * control.X + axisV * control.Y + axisW * control.Z;
                transformed[i] = new(point.X, point.Y, point.Z, control.Weight);
            }
            if (!CurveGapQueries.TryBoundBezierPair(left[0], transformed, cancellationToken, out var bound) || bound > limit)
                return false;
            previousA = a;
            previousB = b;
        }
        return true;

        bool ReadCuts(ICurve3d curve, ParameterInterval range, bool first)
        {
            while (curve is BoundedUvCurve bounded)
                curve = bounded.Source;
            ReadOnlySpan<double> knots = curve switch
            {
                BSplineCurve spline => spline.Knots,
                BSplineCurve2d spline => spline.Knots,
                HomogeneousBSplineCurve spline => spline.Knots,
                HomogeneousBSplineCurve2d spline => spline.Knots,
                Line3d or LineSegment3d or NormalizedCurveSpan => [],
                _ => default,
            };
            if (knots.IsEmpty && curve is not (Line3d or LineSegment3d or NormalizedCurveSpan) || knots.Length > 8192)
                return false;
            foreach (var knot in knots)
            {
                if (!(range.Min < knot && knot < range.Max))
                    continue;
                var fraction = (!first && reversed ? range.Max - knot : knot - range.Min) / range.Length;
                if (!(fraction > 0 && fraction < 1))
                    return false;
                clock.TryGetValue(fraction, out var pair);
                if (first)
                {
                    if (pair.First is { } earlier && earlier != knot)
                        return false;
                    pair.First = knot;
                }
                else
                {
                    if (pair.Second is { } earlier && earlier != knot)
                        return false;
                    pair.Second = knot;
                }
                clock[fraction] = pair;
            }
            return true;
        }
    }

    private bool TryReadAnnularCapRay(BrepFaceId face, Point3d origin, Vector3d axis, Vector3d normal,
        out Vector3d ray)
    {
        if (!normal.Cross(axis).TryNormalizeDirection(out ray))
            return false;
        var sign = 0;
        foreach (var edgeId in GetFaceEdgeIds(face))
        {
            var edge = GetEdge(edgeId);
            foreach (var vertex in new[] { edge.StartVertex, edge.EndVertex })
            {
                if (vertex is not { } id)
                    continue;
                var side = Math.Sign(GetVertex(id).Point.OffsetFrom(origin).Dot(ray));
                if (side == 0 || sign != 0 && side != sign)
                    return false;
                sign = side;
            }
        }
        if (sign < 0)
            ray = ray.Scale(-1);
        return sign != 0;
    }
}
