// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the shared-support annular closure in SolidCore's blend/feature_executive/annular.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>Available or sufficient extensions of the two supports bordering a ring groove.</summary>
/// <param name="Lower">Reach along the lower support toward the upper rim.</param>
/// <param name="Upper">Reach along the upper support toward the lower rim.</param>
public readonly record struct BrepRingGrooveReach(double Lower, double Upper);

/// <summary>The supplied reaches and a sufficient pair for retrying a ring groove removal.</summary>
/// <param name="Available">The reaches supplied for the two supports.</param>
/// <param name="Sufficient">Reaches that together cover the interval between the rims.</param>
public readonly record struct BrepRingGrooveReachRefusal(BrepRingGrooveReach Available, BrepRingGrooveReach Sufficient);

public sealed partial class Brep
{
    /// <summary>Restores the cylindrical or tapered wall across a selected annular groove.</summary>
    /// <param name="faces">All distinct faces of the groove in this snapshot.</param>
    /// <param name="cancellationToken">Cancels recognition and solid validation.</param>
    /// <returns>The restored solid with its existing caps and opposite bore wall, if present,
    /// or <see langword="null"/> if the selected groove cannot be closed.</returns>
    /// <remarks>Supports square grooves in cylindrical shafts and bores or a tapered shaft, and V and round grooves
    /// in cylindrical shafts. Incident bands must share a coaxial support or meet on a circular join inside a square shaft groove.
    /// Each rim must cover one complete turn.
    /// Recognition uses the stored spline charts of unlabeled faces.</remarks>
    /// <exception cref="ArgumentException">The selection is empty, too large, or contains a duplicate.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A selected face ID is outside this snapshot.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public Brep? RemoveRingGroove(ReadOnlySpan<BrepFaceId> faces, CancellationToken cancellationToken = default) =>
        RemoveRingGrooveWithSources(faces, cancellationToken)?.Body;

    /// <summary>Restores a square shaft groove using explicit extension reaches along its wall supports.</summary>
    /// <param name="faces">All distinct faces of the groove in this snapshot.</param>
    /// <param name="availableReach">Finite nonnegative reaches in length units along the respective wall generators.</param>
    /// <param name="refusal">The shortfall and sufficient reaches when the recognized supports cannot yet close.</param>
    /// <param name="cancellationToken">Cancels recognition and solid validation.</param>
    /// <returns>The restored solid, or <see langword="null"/> if the groove or reaches cannot close the wall.</returns>
    /// <remarks>On a common cylinder or cone the two reaches can meet at any station. When the wall supports
    /// intersect within the groove, each reach must extend to that support intersection.</remarks>
    /// <inheritdoc cref="RemoveRingGroove(ReadOnlySpan{BrepFaceId}, CancellationToken)" path="/exception"/>
    /// <exception cref="ArgumentOutOfRangeException">A reach is negative or nonfinite.</exception>
    public Brep? RemoveRingGroove(ReadOnlySpan<BrepFaceId> faces, BrepRingGrooveReach availableReach,
        out BrepRingGrooveReachRefusal? refusal, CancellationToken cancellationToken = default)
    {
        if (!(double.IsFinite(availableReach.Lower) && availableReach.Lower >= 0 &&
              double.IsFinite(availableReach.Upper) && availableReach.Upper >= 0))
            throw new ArgumentOutOfRangeException(nameof(availableReach), "Both reaches must be finite and nonnegative.");
        return RemoveRingGrooveWithSources(faces, availableReach, out refusal, cancellationToken)?.Body;
    }

    internal sealed record RingGrooveRemoval(Brep Body, int[][] FaceSources, int[][] EdgeSources)
    {
        public Brep? Extracted { get; init; }
    }

    internal RingGrooveRemoval? RemoveRingGrooveWithSources(ReadOnlySpan<BrepFaceId> faces,
        CancellationToken cancellationToken, bool includeExtractedFeature = false) =>
        RemoveRingGrooveWithSources(faces, null, out _, cancellationToken, includeExtractedFeature);

    private RingGrooveRemoval? RemoveRingGrooveWithSources(ReadOnlySpan<BrepFaceId> faces, BrepRingGrooveReach? availableReach,
        out BrepRingGrooveReachRefusal? refusal, CancellationToken cancellationToken, bool includeExtractedFeature = false)
    {
        refusal = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (faces.Length is < 1 or > 100_000)
            throw new ArgumentException("Supply between one and 100,000 face IDs.", nameof(faces));
        var selected = new HashSet<BrepFaceId>();
        foreach (var face in faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)face.Index >= (uint)_faces.Length)
                throw new ArgumentOutOfRangeException(nameof(faces));
            if (!selected.Add(face))
                throw new ArgumentException("Select each groove face at most once.", nameof(faces));
        }

        var shape = (selected.Count, _faces.Length, _edges.Length, _vertices.Length, _loops.Length) switch
        {
            (1, 5, 7, 4, 5) => RingGrooveShape.RoundShaft,
            (2, 6, 9, 5, 6) => RingGrooveShape.VeeShaft,
            (3, 7, 9, 6, 9) => RingGrooveShape.SquareShaft,
            (3, 8, 12, 8, 12) => RingGrooveShape.SquareBore,
            _ => RingGrooveShape.Unsupported,
        };
        var maximumFaceControls = shape == RingGrooveShape.RoundShaft ? 45 : 32;
        if (shape == RingGrooveShape.Unsupported || (availableReach.HasValue && shape != RingGrooveShape.SquareShaft) ||
            _shells.Length != 2 ||
            !(Tolerance > 0) || GetMaterialCensus() != (1, 0) || !IsManifoldSolid ||
            _faces.Any(face => face.MassAttribute.HasValue || face.SurfaceLabel is not null ||
                face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null ||
                face.ScrewSweepDefinition is not null || face.NativeScrewProvenance is not null ||
                face.Surface.ControlPoints.Length > maximumFaceControls || Math.Max(face.Surface.DegreeU, face.Surface.DegreeV) > 3) ||
            _edges.Any(edge => edge.MassAttribute.HasValue || edge.RayTraversalIsReversed || edge.CurveLabel is not (null or Circle3d) ||
                edge.NativeLineBasis.HasValue || edge.IsNativeBareLine.HasValue ||
                edge.Curve is not (BSplineCurve { Degree: <= 2, ControlPoints.Length: <= 9 } or
                    HomogeneousBSplineCurve { Degree: <= 2, ControlPoints.Length: <= 9 } or LineSegment3d)) ||
            _vertices.Any(vertex => vertex.MassAttribute.HasValue))
            return null;

        try
        {
            var proof = Math.Min(Tolerance, 1e-8);
            var rings = ReadGrooveRings(proof, cancellationToken);
            var boundaries = rings.Where(ring => selected.Contains(ring.First) != selected.Contains(ring.Second)).ToArray();
            if (rings.Length != _vertices.Length || boundaries is not [var a, var b] ||
                ReadGrooveSupport(a, selected, rings) is not { } first ||
                ReadGrooveSupport(b, selected, rings) is not { } second ||
                first.Face == second.Face || first.Band.ContactRow == second.Band.ContactRow)
                return null;

            // The two incident wall charts establish the direction even when edge IDs or ring winding change.
            var (lower, upper) = first.Band.ContactRow == 1 ? (first, second) : (second, first);
            var origin = lower.Far.Circle.Center;
            var axis = lower.Far.Circle.Frame.ZAxis;
            if (lower.Contact.Circle.Center.OffsetFrom(origin).Dot(axis) < 0)
                axis = axis.Scale(-1);
            var radius = lower.Far.Circle.Radius;
            var inward = shape == RingGrooveShape.SquareBore;
            var gap = Height(upper.Contact, lower.Contact, axis);
            if (rings.Any(ring => ring.Circle.Frame.ZAxis.Cross(axis).Length * ring.Circle.Radius > proof ||
                    ring.Circle.Center.OffsetFrom(origin).Cross(axis).Length > proof) ||
                gap <= proof)
                return null;

            ConeSurface3d? taper = null;
            IntersectingGrooveJoin? intersection = null;
            if (Math.Abs(lower.Contact.Circle.Radius - radius) > proof ||
                Math.Abs(upper.Contact.Circle.Radius - radius) > proof || Math.Abs(upper.Far.Circle.Radius - radius) > proof)
            {
                if (shape != RingGrooveShape.SquareShaft)
                    return null;
                taper = ReadTaperedGrooveSupport(lower, upper, axis, proof);
                if (taper is null && (intersection = ReadIntersectingGrooveJoin(lower, upper, axis, proof)) is null)
                    return null;
            }
            else if (!IsGrooveBand(lower.Band, lower.Far, lower.Contact, axis, proof, conical: false) ||
                !IsGrooveBand(upper.Band, upper.Contact, upper.Far, axis, proof, conical: false))
                return null;
            if (!HasGrooveRadialSense(lower.Face, lower.Band, origin, axis, inward) ||
                !HasGrooveRadialSense(upper.Face, upper.Band, origin, axis, inward))
                return null;

            var inside = rings.Where(ring => selected.Contains(ring.First) && selected.Contains(ring.Second)).ToArray();
            var lowSide = lower.Contact.Other(lower.Face);
            var highSide = upper.Contact.Other(upper.Face);
            var matchesMeridian = shape == RingGrooveShape.RoundShaft
                ? lowSide == highSide && inside.Length == 0 &&
                    IsConcaveRoundGroove(lowSide, lower.Contact, upper.Contact, axis, proof, cancellationToken)
                : lowSide != highSide &&
                    IsGrooveMeridian(shape, inside, selected, lowSide, highSide, lower.Contact, upper.Contact, axis, proof, taper, intersection);
            if (!matchesMeridian ||
                !HasGrooveStock(rings, selected, lower, upper, inside, axis, proof, inward) ||
                !CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return null;

            for (var i = 0; i < _edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!TryBoundEdgeTrimGap(new(i), proof, out _, cancellationToken))
                    return null;
            }
            if (availableReach is { } separateReach && intersection is not null)
            {
                if (intersection.RequiredReach is not { } required)
                    return null;
                if (separateReach.Lower < required.Lower || separateReach.Upper < required.Upper)
                {
                    refusal = new(separateReach, required);
                    return null;
                }
            }
            else if (availableReach is { } reach)
            {
                if (!double.IsFinite(gap))
                    return null;

                var lowerScale = 1d;
                var upperScale = 1d;
                if (taper is not null)
                {
                    if (ReadGrooveGenerator(upper, upper.Contact, upper.Far, axis, proof) is not { Surface: ConeSurface3d upperCone })
                        return null;
                    lowerScale = double.Hypot(1, taper.Slope);
                    upperScale = double.Hypot(1, upperCone.Slope);
                }

                var missing = gap - (reach.Lower / lowerScale + reach.Upper / upperScale);
                if (missing > 0)
                {
                    // Share the missing axial distance before converting back to slant lengths.
                    var lowerReach = reach.Lower + (0.5 * missing) * lowerScale;
                    var upperReach = reach.Upper + (0.5 * missing) * upperScale;
                    var lowerAxial = lowerReach / lowerScale;
                    if (lowerAxial + upperReach / upperScale < gap)
                    {
                        var remaining = ((RoundedInterval)gap).TightSubtract(lowerAxial).High;
                        upperReach = ((RoundedInterval)remaining).TightMultiply(upperScale).High;
                    }
                    if (double.IsFinite(lowerReach) && double.IsFinite(upperReach))
                        refusal = new(reach, new(lowerReach, upperReach));
                    return null;
                }
            }
            if (intersection is not null)
                return CloseIntersectingGroove(selected, lower, upper, intersection, axis, proof, includeExtractedFeature, cancellationToken);
            var restored = CloseRingGroove(lower.Face, upper.Face, selected, lower.Band, upper.Band, lower.Far.Circle,
                axis, proof, inward, taper, cancellationToken);
            if (!includeExtractedFeature || restored is null)
                return restored;

            return CreateExtractedRingGroove(selected, lower, upper, axis, proof, taper, cancellationToken) is { } extracted
                ? restored with { Extracted = extracted }
                : null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private enum RingGrooveShape
    {
        Unsupported,
        SquareShaft,
        VeeShaft,
        RoundShaft,
        SquareBore,
    }

    private sealed record GrooveRing(BrepEdgeId Edge, Circle3d Circle, BSplineCurve Curve, BrepFaceId First, BrepFaceId Second)
    {
        public bool HasFace(BrepFaceId face) => First == face || Second == face;

        public BrepFaceId Other(BrepFaceId face) => First == face ? Second : First;
    }

    private sealed record GrooveSupport(BrepFaceId Face, GrooveRing Contact, GrooveRing Far, PeriodicBand Band);

    private GrooveSupport? ReadGrooveSupport(GrooveRing contact, HashSet<BrepFaceId> selected, GrooveRing[] rings)
    {
        var face = selected.Contains(contact.First) ? contact.Second : contact.First;
        if (ReadPeriodicBand(GetFace(face), contact.Edge) is not { Swapped: false } band)
            return null;
        var peer = band.ContactRow == 0 ? band.Top.Edge : band.Bottom.Edge;
        var far = rings.SingleOrDefault(ring => ring.Edge == peer);
        return far is not null && far.HasFace(face) && !selected.Contains(far.Other(face))
            ? new(face, contact, far, band)
            : null;
    }

    private GrooveRing[] ReadGrooveRings(double proof, CancellationToken cancellationToken)
    {
        var rings = new List<GrooveRing>(_vertices.Length);
        for (var i = 0; i < _edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edge = GetEdge(id);
            if (edge.StartVertex is not { } first || edge.EndVertex != first)
                continue;
            cancellationToken.ThrowIfCancellationRequested();
            if (GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face ||
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not
                    { Degree: 2, ControlPoints.Length: 9 } spline ||
                !spline.TryReadOffsetCircle(proof / 8, out var circle, out var sweep) || sweep != Math.Tau ||
                !HomogeneousBSplineCurve.MatchesConic(spline, circle.Frame, circle.Radius, circle.Radius))
                return [];
            // Circle recognition snaps coincident modeled end stations to a full turn.
            // Correspondence with the whole orbit proves this turn and its clock independently.
            var orbit = new CircularArc3d(circle, 0, Math.Tau).ToBSplineCurve();
            if (!spline.TryBoundCorrespondenceGap(edge.Interval, orbit, new(orbit.DomainStart, orbit.DomainEnd),
                    out var gap, cancellationToken: cancellationToken) || gap > proof)
                return [];
            rings.Add(new(id, circle, spline, a.Face, b.Face));
        }
        return rings.ToArray();
    }

    private bool IsGrooveMeridian(RingGrooveShape shape, GrooveRing[] inside, HashSet<BrepFaceId> selected,
        BrepFaceId lowSide, BrepFaceId highSide, GrooveRing lower, GrooveRing upper, Vector3d axis, double proof, ConeSurface3d? taper,
        IntersectingGrooveJoin? intersection)
    {
        if (shape == RingGrooveShape.VeeShaft)
            return inside is [var trough] && trough.HasFace(lowSide) && trough.HasFace(highSide) &&
                Math.Min(lower.Circle.Radius, upper.Circle.Radius) - trough.Circle.Radius > proof &&
                IsBand(lowSide, lower, trough, conical: true) && IsBand(highSide, trough, upper, conical: true);

        if (inside is not [var a, var b])
            return false;
        var (lowerFloor, upperFloor) = a.HasFace(lowSide) ? (a, b) : (b, a);
        if (!lowerFloor.HasFace(lowSide) || !upperFloor.HasFace(highSide))
            return false;
        var floor = lowerFloor.Other(lowSide);
        var sign = shape == RingGrooveShape.SquareBore ? -1 : 1;
        var floorChangesRadius = Math.Abs(lowerFloor.Circle.Radius - upperFloor.Circle.Radius) > proof;
        var clearsSupport = intersection is not null
            ? ClearsIntersectingGrooveRim(intersection, lowerFloor.Circle, proof) && ClearsIntersectingGrooveRim(intersection, upperFloor.Circle, proof)
            : taper is not null
                ? ClearsTaperedGrooveRim(taper, lowerFloor.Circle, proof) && ClearsTaperedGrooveRim(taper, upperFloor.Circle, proof)
                : !floorChangesRadius && sign * (lower.Circle.Radius - lowerFloor.Circle.Radius) > proof &&
                    sign * (upper.Circle.Radius - upperFloor.Circle.Radius) > proof;
        return floor != lowSide && floor != highSide && selected.Contains(floor) && upperFloor.Other(highSide) == floor &&
            clearsSupport &&
            IsGroovePlane(lowSide, lower, lowerFloor, axis, proof) &&
            IsGroovePlane(highSide, upper, upperFloor, axis, proof) &&
            IsBand(floor, lowerFloor, upperFloor, conical: floorChangesRadius);

        bool IsBand(BrepFaceId face, GrooveRing from, GrooveRing to, bool conical) =>
            ReadPeriodicBand(GetFace(face), from.Edge) is { } band && IsGrooveBand(band, from, to, axis, proof, conical);
    }

    private bool HasGrooveStock(GrooveRing[] rings, HashSet<BrepFaceId> selected, GrooveSupport lower, GrooveSupport upper,
        GrooveRing[] inside, Vector3d axis, double proof, bool inward)
    {
        var lowCap = lower.Far.Other(lower.Face);
        var highCap = upper.Far.Other(upper.Face);
        if (new HashSet<BrepFaceId> { lowCap, highCap, lower.Face, upper.Face }.Count != 4)
            return false;
        if (!inward)
            return IsGroovePlane(lowCap, lower.Far, null, axis, proof) &&
                IsGroovePlane(highCap, upper.Far, null, axis, proof);

        var lowBack = ReadCapBack(lowCap, lower.Far);
        var highBack = ReadCapBack(highCap, upper.Far);
        if (lowBack is null || highBack is null || lowBack.Edge == highBack.Edge ||
            Math.Min(lowBack.Circle.Radius, highBack.Circle.Radius) - inside.Max(ring => ring.Circle.Radius) <= proof ||
            Math.Abs(lowBack.Circle.Radius - highBack.Circle.Radius) > proof)
            return false;
        var back = lowBack.Other(lowCap);
        if (back != highBack.Other(highCap) || back == lower.Face || back == upper.Face || selected.Contains(back) ||
            ReadPeriodicBand(GetFace(back), highBack.Edge) is not { } band ||
            !IsGrooveBand(band, highBack, lowBack, axis.Scale(-1), proof, conical: false))
            return false;
        return HasGrooveRadialSense(back, band, lowBack.Circle.Center, axis, inward: false);

        GrooveRing? ReadCapBack(BrepFaceId cap, GrooveRing groovedSide)
        {
            var outer = GetFaceEdgeIds(cap, outerLoopOnly: true);
            if (outer is not [var edge] || edge == groovedSide.Edge)
                return null;
            var backRim = rings.SingleOrDefault(ring => ring.Edge == edge);
            return backRim is not null && backRim.HasFace(cap) && backRim.Circle.Radius - groovedSide.Circle.Radius > proof &&
                IsGroovePlane(cap, backRim, groovedSide, axis, proof) ? backRim : null;
        }
    }

    private bool IsGroovePlane(BrepFaceId face, GrooveRing first, GrooveRing? second, Vector3d axis, double proof)
    {
        var support = GetFace(face);
        var rims = GetFaceEdgeIds(face);
        var outer = second is not null && second.Circle.Radius > first.Circle.Radius ? second : first;
        return support.Loops.Length == (second is null ? 1 : 2) && rims.Length == support.Loops.Length &&
            rims.Contains(first.Edge) && (second is null || rims.Contains(second.Edge)) &&
            GetFaceEdgeIds(face, outerLoopOnly: true) is [var edge] && edge == outer.Edge &&
            support.Loops.ToArray().All(id => GetLoop(id).TrimCount == 1) &&
            AffineSurfaceChart.TryCreate(support.Surface, out var chart) &&
            chart.Frame.ZAxis.Cross(axis).Length * outer.Circle.Radius <= proof &&
            Math.Abs(chart.Frame.ToLocal(first.Circle.Center).Z) <= proof &&
            (second is null || Math.Abs(chart.Frame.ToLocal(second.Circle.Center).Z) <= proof &&
                Math.Abs(Height(second, first, axis)) <= proof);
    }

    private static double Height(GrooveRing to, GrooveRing from, Vector3d axis) =>
        to.Circle.Center.OffsetFrom(from.Circle.Center).Dot(axis);

    private bool IsGrooveBand(PeriodicBand band, GrooveRing from, GrooveRing to, Vector3d axis, double proof, bool conical)
    {
        var length = Height(to, from, axis);
        var surface = band.Surface;
        if (band.Swapped || band.Bottom.Edge != from.Edge || band.Top.Edge != to.Edge || !(length > proof) ||
            !surface.KnotsU.SequenceEqual(from.Curve.Knots) ||
            GetRadialEdgeUses(band.Seam) is not [var a, var b] || a.Face != b.Face || !from.HasFace(a.Face) || !to.HasFace(a.Face))
            return false;

        var radiusChange = to.Circle.Radius - from.Circle.Radius;
        ISurface3d support = new CylinderSurface3d(from.Circle.Frame, from.Circle.Radius);
        if (conical)
        {
            if (!(Math.Abs(radiusChange) > proof) || !Frame3d.TryCreateFromStep(from.Circle.Center,
                    axis.Scale(Math.Sign(radiusChange)), from.Circle.Frame.XAxis, out var frame))
                return false;
            support = new ConeSurface3d(frame, from.Circle.Radius, Math.Atan(Math.Abs(radiusChange) / length));
        }
        if (!surface.LiesOnAnalyticSupport(support))
            return false;

        // Equal axial weights make each ruling affine. A cone also has a single positive radial scale
        // between its two circular rows, proving the finite meridian leg without crossing the apex.
        var displacement = axis.Scale(length);
        var points = surface.ControlPoints;
        var weights = surface.Weights;
        for (var i = 0; i < points.Length; i += 2)
        {
            var expected = conical
                ? displacement.Add(points[i].OffsetFrom(from.Circle.Center).Scale(radiusChange / from.Circle.Radius))
                : displacement;
            if (points[i + 1].OffsetFrom(points[i]).Subtract(expected).Length > proof ||
                !weights.IsEmpty && weights[i] != weights[i + 1])
                return false;
        }
        return true;
    }

    private bool HasGrooveRadialSense(BrepFaceId face, PeriodicBand band, Point3d origin, Vector3d axis, bool inward)
    {
        var uv = band.Surface.ActiveSurfaceBounds.Midpoint;
        var offset = band.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(origin);
        var radial = offset.Subtract(axis.Scale(offset.Dot(axis)));
        return radial.TryNormalizeDirection(out var unit) && TryGetFaceNormalAtUv(ReadOutwardFaceUse(face), uv, out var normal) &&
            (inward ? -1 : 1) * normal.Direction.Dot(unit) > 0.5 + 2 * normal.ErrorBound;
    }

    private RingGrooveRemoval? CloseRingGroove(BrepFaceId lower, BrepFaceId upper, HashSet<BrepFaceId> selected,
        PeriodicBand low, PeriodicBand high, Circle3d referenceRim, Vector3d axis, double proof, bool inward, ConeSurface3d? taper,
        CancellationToken cancellationToken)
    {
        var start = GetEdge(low.Bottom.Edge).StartVertex!.Value;
        var end = GetEdge(high.Top.Edge).StartVertex!.Value;
        var displacement = GetVertex(end).Point.OffsetFrom(GetVertex(start).Point);
        var length = displacement.Dot(axis);
        if (length <= proof || taper is null && displacement.Cross(axis).Length > proof)
            return null;

        var baseline = low.Surface.ActiveSurfaceBounds;
        var bottom = low.Surface.CreateIsoCurveAtV(baseline.V.Min);
        var top = high.Surface.CreateIsoCurveAtV(high.Surface.ActiveSurfaceBounds.V.Max).Reparameterize(baseline.U);
        if (bottom.Degree != top.Degree || !bottom.Knots.SequenceEqual(top.Knots) ||
            !bottom.Weights.SequenceEqual(top.Weights) || taper is not null && !MatchTaperedGrooveRulings(taper, bottom, top, proof))
            return null;
        var controls = new Point3d[2 * bottom.ControlPoints.Length];
        var weights = bottom.Weights.IsEmpty ? [] : new double[controls.Length];
        for (var i = 0; i < bottom.ControlPoints.Length; i++)
        {
            controls[2 * i] = bottom.ControlPoints[i];
            controls[2 * i + 1] = top.ControlPoints[i];
            if (taper is null && controls[2 * i + 1].OffsetFrom(controls[2 * i]).Subtract(displacement).Length > proof)
                return null;
            if (weights.Length != 0)
                weights[2 * i] = weights[2 * i + 1] = bottom.Weights[i];
        }
        var lowerEdge = GetEdge(low.Bottom.Edge);
        var upperEdge = GetEdge(high.Top.Edge);
        var from = baseline.V.Min;
        var oldLength = GetVertex(GetEdge(low.Top.Edge).StartVertex!.Value).Point.OffsetFrom(GetVertex(start).Point).Dot(axis);
        if (!(oldLength > proof))
            return null;
        var to = from + length / oldLength * baseline.V.Length;
        if (!(to > from && double.IsFinite(to)))
            return null;
        var surface = new BSplineSurface(bottom.Degree, 1, controls, bottom.Knots, [from, from, to, to], weights);
        if (!surface.LiesOnAnalyticSupport((ISurface3d?)taper ?? new CylinderSurface3d(referenceRim.Frame, referenceRim.Radius)))
            return null;
        var seam = new BrepEdgeId(_edges.Length);
        var line = new LineSegment3d(GetVertex(start).Point, GetVertex(end).Point);
        var trims = CreatePeriodicBandTrims(surface, false, low.Bottom, high.Top, seam, new(0, 1));
        var faces = (BrepFace[])_faces.Clone();
        var source = GetFace(lower);
        faces[lower.Index] = new BrepFace(surface, [new(_loops.Length)], source.FirstSideIsReversed).WithTolerance(Math.Min(
                source.Tolerance > 0 ? source.Tolerance : Tolerance, GetFace(upper).Tolerance > 0 ? GetFace(upper).Tolerance : Tolerance));
        var keep = Enumerable.Range(0, _faces.Length).Select(index => index != upper.Index && !selected.Contains(new(index))).ToArray();
        var rebuilt = new Brep(_vertices, [.. _edges, new BrepEdge(line, new(0, 1), start, end)],
            [.. _loops, new BrepLoop(trims)], faces, _shells, _regions, tolerance: Tolerance);
        var result = BrepStitcher.KeepFaces(rebuilt, keep, out var mappedEdges, out _);
        if ((result.Faces.Length, result.Edges.Length, result.Vertices.Length) != (inward ? (4, 6, 4) : (3, 3, 2)) ||
            !result.TryBoundEdgeTrimGap(mappedEdges[low.Bottom.Edge], lowerEdge.Tolerance > 0 ? Math.Min(proof, lowerEdge.Tolerance) : proof,
                out _, cancellationToken) ||
            !result.TryBoundEdgeTrimGap(mappedEdges[high.Top.Edge], upperEdge.Tolerance > 0 ? Math.Min(proof, upperEdge.Tolerance) : proof,
                out _, cancellationToken) ||
            !result.TryBoundEdgeTrimGap(mappedEdges[seam], proof, out _, cancellationToken) ||
            !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !result.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            return null;

        // KeepFaces allocates retained faces in input table order. Both stationary bands contribute to the new wall.
        var faceSources = Enumerable.Range(0, keep.Length).Where(index => keep[index]).Select(index => index == lower.Index
            ? new[] { Math.Min(lower.Index, upper.Index), Math.Max(lower.Index, upper.Index) }
            : new[] { index }).ToArray();
        var edgeSources = mappedEdges.OrderBy(pair => pair.Value.Index)
            .Select(pair => pair.Key == seam ? Array.Empty<int>() : new[] { pair.Key.Index }).ToArray();
        return new(result, faceSources, edgeSources);
    }
}
