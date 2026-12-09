// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Covers opposed, boundary-only cap contact from solidcore's booleans gallery #23492 A1.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record OpposedCircularCap(Brep Body, BrepFaceId Face, BrepEdgeId Rim, BrepEdgeId? Chord, int Axis,
        double Station, bool MaterialAbove);

    private static Brep? TryCombineOpposedCircularCaps(Brep first, Brep second, BrepBooleanOperation operation,
        double tolerance, CancellationToken cancellationToken)
    {
        try
        {
            if (FindOpposedCircularCapContact(first, second, cancellationToken) is not { } contact)
                return null;
            return operation == BrepBooleanOperation.Intersection ? CreateEmptyBody(tolerance) :
                TryJoinOpposedCircularCaps(contact.Segment, contact.Disk, tolerance, cancellationToken);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static (OpposedCircularCap Segment, OpposedCircularCap Disk)? FindOpposedCircularCapContact(
        Brep first, Brep second, CancellationToken cancellationToken)
    {
        if (!HasOpposedCapTopology(first) || !HasOpposedCapTopology(second))
            return null;
        var firstCylinder = first._faces.Count(face => face.SurfaceLabel is CylinderFaceLabel);
        var secondCylinder = second._faces.Count(face => face.SurfaceLabel is CylinderFaceLabel);
        if (firstCylinder + secondCylinder != 1)
            return null;
        var (segment, disk) = firstCylinder == 0 ? (first, second) : (second, first);
        foreach (var a in ReadOpposedCaps(segment, fullDisk: false))
        foreach (var b in ReadOpposedCaps(disk, fullDisk: true))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (a.Axis != b.Axis || a.Station != b.Station || a.MaterialAbove == b.MaterialAbove ||
                !BoundaryInClosedCapHalfspace(a, cancellationToken) || !BoundaryInClosedCapHalfspace(b, cancellationToken))
                continue;
            if (segment.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid &&
                disk.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return (a, b);
        }
        return null;
    }

    private static bool HasOpposedCapTopology(Brep body) =>
        body._faces.Length == 3 && body._loops.Length == 3 && body._edges.Length == 3 && body._vertices.Length == 2 &&
        body.GetMaterialCensus() == (1, 0) && body._faces.All(face => face is
        {
            Loops.Length: 1, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null, ScrewSweepDefinition: null,
            SurfaceLabel: null or CylinderFaceLabel,
        });

    private static IEnumerable<OpposedCircularCap> ReadOpposedCaps(Brep body, bool fullDisk)
    {
        var material = ReadMaterialSides(body);
        for (var index = 0; index < body._faces.Length; index++)
        {
            var face = body._faces[index];
            if (face.Plane is not { } plane || material[index] is not { } side)
                continue;
            var loop = body.GetLoop(face.Loops[0]);
            if (loop.TrimCount != (fullDisk ? 1 : 2))
                continue;
            BrepEdgeId? rim = null;
            BrepEdgeId? chord = null;
            var complete = true;
            for (var position = 0; position < loop.TrimCount; position++)
            {
                if (loop.GetTrim(position).Edge is not { } id)
                {
                    complete = false;
                    break;
                }
                var edge = body.GetEdge(id);
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                {
                    complete = false;
                    break;
                }
                if (edge.CurveLabel is Circle3d && (start == end) == fullDisk && rim is null)
                    rim = id;
                else if (edge.Curve is LineSegment3d && start != end && chord is null)
                    chord = id;
            }
            if (!complete || rim is not { } circular || (chord is null) != fullDisk)
                continue;

            var normal = plane.AxisU.Cross(plane.AxisV);
            for (var axis = 0; axis < 3; axis++)
                if (Component(plane.AxisU, axis) == 0 && Component(plane.AxisV, axis) == 0 &&
                    Component(normal, axis) is var direction && direction != 0 && double.IsFinite(direction))
                    yield return new(body, new(index), circular, chord, axis, Coordinate(plane.Origin, axis),
                        (direction < 0) == side.IsReversed);
        }
    }

    private static Brep? TryJoinOpposedCircularCaps(OpposedCircularCap segment, OpposedCircularCap disk,
        double tolerance, CancellationToken cancellationToken)
    {
        var fan = segment.Body;
        var cylinder = disk.Body;
        var reach = Math.Min(tolerance / 128, 1e-8);
        if (!(reach > 0) || segment.Chord is not { } chordId ||
            !CanSewOpposedCap(fan) || !CanSewOpposedCap(cylinder))
            return null;

        var fanRim = fan.GetEdge(segment.Rim);
        var fullRim = cylinder.GetEdge(disk.Rim);
        var chord = fan.GetEdge(chordId);
        if (fanRim.CurveLabel is not Circle3d major || fullRim.CurveLabel is not Circle3d complete ||
            fanRim.StartVertex is not { } fanStart || fanRim.EndVertex is not { } fanEnd ||
            fullRim.StartVertex is not { } cylinderSeam ||
            (new RoundedVector3d(major.Center) - new RoundedVector3d(complete.Center)).ScaledLength().High > reach ||
            ((Interval)major.Radius).TightSubtract(complete.Radius).Magnitude > reach ||
            !(major.Frame.ZAxis.Dot(complete.Frame.ZAxis) > 1 - CertifiedGeometry.Gamma(32)) ||
            !HomogeneousBSplineCurve.TryMeasureConicSweep(fanRim.Curve, major.Frame, major.Radius, major.Radius, out var majorSweep) ||
            !HomogeneousBSplineCurve.TryMeasureConicSweep(fullRim.Curve, complete.Frame, complete.Radius, complete.Radius, out var fullSweep) ||
            !(majorSweep > Math.PI && majorSweep < Math.Tau - 1e-9 && fullSweep >= Math.Tau - 1e-9) ||
            !HasSecantChord(chord, fanStart, fanEnd, major, reach) ||
            !TryReadOpposedCapWall(disk, fullRim, reach, cancellationToken, out var wall, out var rail, out var height) ||
            ReadOpposedRimSpline(fanRim.Curve) is not { } fanSpline ||
            cylinder.SplitFaceByCurves(disk.Face, [chord.Curve], tolerance, cancellationToken) is not { } split ||
            split.Regions.Length != 2 || split.Body._faces.Length != 4 || split.Body._edges.Length != 6 ||
            split.Body._vertices.Length != 4)
            return null;

        var splitCylinder = split.Body;
        var leftEdges = splitCylinder.GetFaceEdgeIds(split.Regions[0].Face);
        var rightEdges = splitCylinder.GetFaceEdgeIds(split.Regions[1].Face);
        if (!((leftEdges.Length == 2 && rightEdges.Length == 3) || (leftEdges.Length == 3 && rightEdges.Length == 2)))
            return null;
        var remainingIndex = leftEdges.Length == 2 ? 0 : 1;
        var residual = remainingIndex == 0 ? leftEdges : rightEdges;
        var covered = remainingIndex == 0 ? rightEdges : leftEdges;
        var capChord = residual.Intersect(covered).ToArray();
        if (capChord is not [var newChord])
            return null;
        var remainingRim = splitCylinder.GetEdge(residual.Single(edge => edge != newChord));
        var coveredRims = covered.Where(edge => edge != newChord).OrderBy(edge => splitCylinder.GetEdge(edge).Interval.Min).ToArray();
        var railFirst = splitCylinder.GetEdge(coveredRims[0]);
        var railLast = splitCylinder.GetEdge(coveredRims[1]);
        if (!ReferenceEquals(remainingRim.Curve, fullRim.Curve) || !ReferenceEquals(railFirst.Curve, fullRim.Curve) ||
            !ReferenceEquals(railLast.Curve, fullRim.Curve) || railFirst.Interval.Min != fullRim.Interval.Min ||
            railLast.Interval.Max != fullRim.Interval.Max || railFirst.Interval.Max != remainingRim.Interval.Min ||
            railLast.Interval.Min != remainingRim.Interval.Max || railFirst.StartVertex != cylinderSeam ||
            railLast.EndVertex != cylinderSeam)
            return null;
        var minor = rail.Extract(remainingRim.Interval);
        if (!HomogeneousBSplineCurve.TryMeasureConicSweep(minor, complete.Frame, complete.Radius, complete.Radius, out var minorSweep) ||
            !(minorSweep > 1e-9 && minorSweep < Math.PI))
            return null;

        var seamPoint = cylinder.GetVertex(cylinderSeam).Point;
        if (!TryFindCapStation(fanRim.Curve, fanRim.Interval, seamPoint, reach, out var fanCut) ||
            !(fanRim.Interval.Min < fanCut && fanCut < fanRim.Interval.Max))
            return null;
        if (!TryRetimeOpposedRim(fanRim.Curve, fanSpline, new(fanRim.Interval.Min, fanCut), wall, rail,
                railLast.Interval, height, reach, cancellationToken, out var firstMap, out var firstGap) ||
            !TryRetimeOpposedRim(fanRim.Curve, fanSpline, new(fanCut, fanRim.Interval.Max), wall, rail,
                railFirst.Interval, height, reach, cancellationToken, out var secondMap, out var secondGap))
            return null;

        var newFanVertex = new BrepVertexId(fan._vertices.Length);
        var (splitFan, fanPieces) = fan.ApplyBoundarySplits(
            [.. fan._vertices, new BrepVertex(fanRim.Curve.Evaluate(fanCut)) { Tolerance = fanRim.Tolerance }],
            new() { [segment.Rim] = [(fanCut, newFanVertex)] }, cancellationToken, preserveMatchedTrimParameters: true);
        var fanEdges = fanPieces[segment.Rim];
        var remainingCap = splitCylinder.GetFace(split.Regions[remainingIndex].Face);
        var capPlane = remainingCap.Plane!;
        var cut = splitCylinder.GetEdge(newChord);
        var forward = chord.Curve.TryBoundCorrespondenceGap(chord.Interval, cut.Curve, cut.Interval, out var forwardGap,
            cancellationToken: cancellationToken) && forwardGap <= reach;
        var reverse = chord.Curve.TryBoundCorrespondenceGap(chord.Interval, cut.Curve, cut.Interval, out var reverseGap,
            reverseSecond: true, cancellationToken: cancellationToken) && reverseGap <= reach;
        if (forward == reverse ||
            SurfaceParameterCurves.OnPlane(capPlane, chord.Curve, chord.Interval) is not ICurve3d projected ||
            BrepCurveGeometry.ReadExactAffineSpline(projected, chord.Interval) is not { } uv ||
            BrepCurveGeometry.ReadExactAffineSpline(chord.Curve, chord.Interval) is not { } spatial ||
            !spatial.TryBoundLiftGap(uv, remainingCap.Surface, out var chordGap, chord.Interval, resolution: reach / 8,
                sufficientBound: reach, cancellationToken: cancellationToken) || chordGap > reach)
            return null;

        var boundary = AssembleBooleanBoundary(splitFan, splitCylinder, CapUnionExterior(fan, segment.Face),
            CapUnionExterior(splitCylinder, split.Regions[1 - remainingIndex].Face),
            [
                new(fanEdges[0], coveredRims[1], false, firstGap, HasIndependentParameterization: true,
                    SecondTrim: firstMap, EndpointTolerance: reach),
                new(fanEdges[1], coveredRims[0], false, secondGap, HasIndependentParameterization: true,
                    SecondTrim: secondMap, EndpointTolerance: reach),
                new(chordId, newChord, reverse, Math.Max(chordGap, forward ? forwardGap : reverseGap),
                    HasIndependentParameterization: true, SecondTrim: uv, EndpointTolerance: reach),
            ],
            tolerance, cancellationToken, planarCuts: [], matchSplineTrimIntervals: true, guardUnionMaterial: true);
        if (boundary._faces.Length != 5 || boundary._edges.Length != 7 || boundary._vertices.Length != 4 ||
            !boundary.IsManifoldSolid || boundary.GetMaterialCensus() != (1, 0) ||
            !boundary.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;
        return boundary;
    }

    private static bool CanSewOpposedCap(Brep body) =>
        body._faces.All(face => face.MassAttribute is null) &&
        body._edges.All(edge => edge.MassAttribute is null && !edge.RayTraversalIsReversed) &&
        body._vertices.All(vertex => vertex.MassAttribute is null) && ReadMaterialSides(body).All(side => side is not null);

    private static BrepFaceUse[] CapUnionExterior(Brep body, BrepFaceId? removed) =>
        [.. ReadMaterialSides(body).Select(side => side!.Value).Where(side => side.Face != removed)
            .Select(side => side with { IsReversed = !side.IsReversed })];

    private static bool HasSecantChord(BrepEdge edge, BrepVertexId a, BrepVertexId b, Circle3d cap, double reach)
    {
        if (edge.Curve is not LineSegment3d || edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
            !edge.Interval.HasSameBounds(edge.Curve.DomainStart, edge.Curve.DomainEnd) ||
            !(start == a && end == b || start == b && end == a))
            return false;
        var first = edge.Curve.Evaluate(edge.Interval.Min);
        var last = edge.Curve.Evaluate(edge.Interval.Max);
        if (!last.OffsetFrom(first).TryNormalizeDirection(out var along))
            return false;
        var across = cap.Frame.ZAxis.Cross(along);
        var centerHeight = (new RoundedVector3d(cap.Center) - new RoundedVector3d(first)).Dot(new(across));
        return (centerHeight.Low > reach || centerHeight.High < -reach) &&
            ((Interval)cap.Radius).TightSubtract(centerHeight.Magnitude).Low > reach;
    }

    private static bool TryReadOpposedCapWall(OpposedCircularCap disk, BrepEdge rim, double reach,
        CancellationToken cancellationToken, out BSplineSurface wall, out BSplineCurve rail, out double height)
    {
        wall = null!;
        rail = null!;
        height = 0;
        var body = disk.Body;
        var uses = body.GetRadialEdgeUses(disk.Rim);
        if (uses is not [var first, var second] || first.Face == second.Face ||
            (first.Face != disk.Face && second.Face != disk.Face))
            return false;
        var owner = first.Face == disk.Face ? second : first;
        var face = body.GetFace(owner.Face);
        wall = face.Surface;
        if (face.SurfaceLabel is not CylinderFaceLabel || wall is not
            { DegreeU: 2, DegreeV: 1, ControlPointCountU: 9, ControlPointCountV: 2 } ||
            !rim.Interval.HasSameBounds(wall.DomainU.Start, wall.DomainU.End))
            return false;
        var trim = body.GetLoop(face.Loops[owner.LoopIndex]).GetTrim(owner.TrimIndex);
        if (BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, rim.Interval) is not { Degree: 1 } uv ||
            uv.ControlPoints is not [var a, var b] || a.X != rim.Interval.Min || b.X != rim.Interval.Max ||
            a.Y != b.Y || a.Y != wall.DomainV.Start && a.Y != wall.DomainV.End ||
            !(uv.Weights.IsEmpty || uv.Weights is [var weight, var otherWeight] &&
                weight == otherWeight && weight > 0 && double.IsFinite(weight)) || a.Z != 0 || b.Z != 0)
            return false;

        height = a.Y;
        rail = wall.CreateIsoCurveAtV(height);
        if (ReadOpposedRimSpline(rim.Curve) is not { } held || !held.Knots.SequenceEqual(rail.Knots) ||
            rail.Weights.Length != 9 || !HasPositiveWeights(rail.Weights))
            return false;
        var begin = rim.Interval.Min;
        foreach (var knot in rail.Knots)
        {
            if (knot <= begin)
                continue;
            cancellationToken.ThrowIfCancellationRequested();
            var cell = new ParameterInterval(begin, knot);
            if (!rim.Curve.TryBoundCorrespondenceGap(cell, rail, cell, out var gap, cancellationToken: cancellationToken) || gap > reach)
                return false;
            begin = knot;
        }
        return begin == rim.Interval.Max;
    }

    private static HomogeneousBSplineCurve? ReadOpposedRimSpline(ICurve3d curve)
    {
        var spline = curve switch
        {
            HomogeneousBSplineCurve homogeneous => homogeneous,
            BSplineCurve cartesian => cartesian.ToHomogeneousCurve(),
            _ => null,
        };
        if (spline is not { Degree: 2 } || spline.ControlPoints.Length != 9)
            return null;
        foreach (var point in spline.ControlPoints)
            if (!(point.Weight > 0 && double.IsFinite(point.Weight)))
                return null;
        return spline;
    }

    private static bool TryFindCapStation(ICurve3d curve, ParameterInterval range, Point3d point, double reach, out double parameter)
    {
        var candidate = curve.DropPoint(point, new(CurvePointQuery.Intersect, reach, range.Midpoint), range).Solution;
        parameter = candidate?.Parameters.Min ?? double.NaN;
        return candidate is { } result && !result.IsRange && result.Distance <= reach && range.Contains(parameter);
    }

    private static bool TryRetimeOpposedRim(ICurve3d guide, HomogeneousBSplineCurve fan, ParameterInterval from,
        BSplineSurface wall, BSplineCurve rail, ParameterInterval to, double height, double reach,
        CancellationToken cancellationToken, out BSplineCurve? parameters, out double gap)
    {
        parameters = null;
        gap = 0;
        var stations = new SortedDictionary<double, double> { [from.Min] = to.Min, [from.Max] = to.Max };
        foreach (var knot in fan.Knots.ToArray().Distinct())
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (from.Min < knot && knot < from.Max &&
                (!TryFindCapStation(rail, to, fan.Evaluate(knot), reach, out var target) || !stations.TryAdd(knot, target)))
                return false;
        }
        foreach (var knot in rail.Knots.ToArray().Distinct())
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (to.Min < knot && knot < to.Max &&
                (!TryFindCapStation(fan, from, rail.Evaluate(knot), reach, out var site) || !stations.TryAdd(site, knot)))
                return false;
        }

        var pairs = stations.ToArray();
        var points = new Point3d[pairs.Length];
        var weights = new double[pairs.Length];
        points[0] = new(to.Min, height, 0);
        weights[0] = 1;
        for (var index = 1; index < pairs.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var station = pairs[index];
            var previous = pairs[index - 1];
            if (!(station.Value > previous.Value))
                return false;
            var a = new ParameterInterval(previous.Key, station.Key);
            var b = new ParameterInterval(previous.Value, station.Value);
            var guideSpan = fan.Extract(a);
            var wallSpan = rail.Extract(b);
            if (guideSpan.ControlPoints.Length != 3 || wallSpan.Weights.Length != 3)
                return false;

            // A fractional-linear change between the paired cells scales quadratic homogeneous
            // controls by (1, ratio, ratio²). Choose the unique positive ratio matching endpoint weights.
            var fw = guideSpan.ControlPoints;
            var cw = wallSpan.Weights;
            var ratio = Math.Sqrt(fw[2].Weight * cw[0] / (fw[0].Weight * cw[2]));
            var weight = weights[index - 1] * ratio;
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;
            weights[index] = weight;
            points[index] = new(station.Value, height, 0);
        }
        var candidate = new BSplineCurve(1, points, [from.Min, .. stations.Keys, from.Max], weights);
        if (!guide.TryBoundLiftGap(candidate, wall, out gap, from, resolution: reach / 8, sufficientBound: reach,
                cancellationToken: cancellationToken) || !(gap <= reach))
            return false;
        parameters = candidate;
        return true;
    }

    private static bool BoundaryInClosedCapHalfspace(OpposedCircularCap cap, CancellationToken cancellationToken)
    {
        foreach (var face in cap.Body._faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (face.Plane is { } plane)
            {
                var u = Component(plane.AxisU, cap.Axis);
                var v = Component(plane.AxisV, cap.Axis);
                var intercept = ((Interval)Coordinate(plane.Origin, cap.Axis)).TightSubtract(cap.Station);
                // The bounded planar region, including any interior, is inside the convex hull
                // of its stored trim curves. Check their lifted homogeneous control hulls.
                var loop = cap.Body.GetLoop(face.Loops[0]);
                if (loop.TrimCount == 0)
                    return false;
                for (var index = 0; index < loop.TrimCount; index++)
                {
                    var trim = loop.GetTrim(index);
                    var curve = trim.ParameterCurve;
                    var stored = curve is BoundedUvCurve bounded ? bounded.Source : curve;
                    if (trim.Edge is null || !PlanarCapTrimInHalfspace(stored, intercept, u, v, cap.MaterialAbove))
                        return false;
                }
            }
            else
            {
                var form = face.Surface;
                if (form is not { DegreeU: 1 or 2, DegreeV: 1 or 2 } || form.ControlPoints.Length > 27 ||
                    !form.Weights.IsEmpty && !HasPositiveWeights(form.Weights))
                    return false;
                // Using the entire modeled rectangle is conservative for an actively trimmed spline.
                foreach (var point in form.ControlPoints)
                    if (!OnSide(((Interval)Coordinate(point, cap.Axis)).TightSubtract(cap.Station), cap.MaterialAbove))
                        return false;
            }
        }
        // A nonconstant linear coordinate achieves each extremum of a bounded solid on its boundary.
        return true;
    }

    private static bool PlanarCapTrimInHalfspace(ICurve3d curve, Interval intercept, double axisU, double axisV, bool above)
    {
        if (curve is LineSegment3d line)
            return Contains(line.Start.X, line.Start.Y, 1) && Contains(line.End.X, line.End.Y, 1);
        if (curve is BSplineCurve cartesian)
        {
            if (cartesian.Degree is not (1 or 2) || cartesian.ControlPoints.Length > 9 ||
                !HasPositiveWeights(cartesian.Weights))
                return false;
            // Cartesian controls themselves bound a positive-weight rational spline.
            foreach (var point in cartesian.ControlPoints)
                if (!Contains(point.X, point.Y, 1))
                    return false;
            return true;
        }
        var homogeneous = curve switch
        {
            BSplineCurve2d polynomial => polynomial.EmbeddedCurve,
            HomogeneousBSplineCurve2d rational => rational.EmbeddedCurve,
            HomogeneousBSplineCurve spatial => spatial,
            _ => null,
        };
        if (homogeneous is not { Degree: 1 or 2 } || homogeneous.ControlPoints.Length > 9)
            return false;
        // Testing the full UV hull also covers a retained subrange. Evaluate the affine plane
        // sign before division so exact contacts do not need a position-space rounding allowance.
        foreach (var control in homogeneous.ControlPoints)
            if (!(control.Weight > 0 && double.IsFinite(control.Weight)) ||
                !Contains(control.Numerator.X, control.Numerator.Y, control.Weight))
                return false;
        return true;

        bool Contains(double x, double y, double weight)
        {
            var offset = intercept.TightMultiply(weight);
            var linear = ((Interval)x).TightMultiply(axisU).TightAdd(((Interval)y).TightMultiply(axisV));
            return OnSide(linear.TightSubtract(new(-offset.High, -offset.Low)), above);
        }
    }

    private static bool HasPositiveWeights(ReadOnlySpan<double> weights)
    {
        foreach (var weight in weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;
        return true;
    }

    private static bool OnSide(Interval bound, bool above) =>
        bound.IsFinite && (above ? bound.Low >= 0 : bound.High <= 0);

    private static double Component(Vector3d vector, int axis) => axis switch { 0 => vector.X, 1 => vector.Y, _ => vector.Z };

    private static double Coordinate(Point3d point, int axis) => axis switch { 0 => point.X, 1 => point.Y, _ => point.Z };
}
