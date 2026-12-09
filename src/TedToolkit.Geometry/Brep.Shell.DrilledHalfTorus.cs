// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the drilled half torus in solidcore-ops/src/offset/tests.rs and its periodic rim cases.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record DrilledHalfTorus(Frame3d Frame, double Major, double Tube, double DrillStation,
        double DrillRadius, double DrillHeight, BrepFaceId Torus, BrepFaceId Drill, BrepFaceId Ceiling,
        BrepLoopId OuterRim, BrepLoopId InnerRim, BrepLoopId Mouth);

    private sealed record DrilledHalfTorusShell(Brep Body, DrilledHalfTorus Stock, double InsetTube, double InsetDrill,
        DrilledHalfTorusOrigins? Origins);

    private sealed record DrilledHalfTorusOrigins(Brep Cavity, DrilledTorusFloor Floor, double CeilingHeight, double Zone,
        Dictionary<BrepEdgeId, BrepEdgeId> Edges);

    private DrilledHalfTorusShell? TryShellDrilledHalfTorus(BrepFaceId opening, double wall, double tolerance,
        CancellationToken cancellationToken, bool trackOrigins)
    {
        var zone = Math.Min(tolerance, Tolerance);
        try
        {
            if (!(zone > 0) || ReadDrilledHalfTorus(opening, zone, cancellationToken) is not { } stock ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !HasValidDrilledTorusOrientation(stock, construction: null, cancellationToken))
                return null;

            var tube = stock.Tube - wall;
            var drill = stock.DrillRadius + wall;
            var ceiling = stock.DrillHeight + wall;
            var outer = stock.Major + tube;
            var inner = stock.Major - tube;
            var shortSeam = outer - (stock.DrillStation + drill);
            var margin = 8 * zone;
            if (!(tube > ceiling + margin && drill > stock.DrillRadius + margin && ceiling > stock.DrillHeight + margin &&
                  stock.DrillStation - drill > inner + margin && Math.Abs(shortSeam) > margin &&
                  stock.DrillStation - drill < stock.Major + Math.Sqrt((tube - ceiling) * (tube + ceiling)) - margin))
                return null;

            var cavity = BuildDrilledHalfTorusCell(stock.Frame, stock.Major, tube, stock.DrillStation, drill, ceiling, zone,
                cancellationToken);
            if (!cavity.IsManifoldSolid || cavity.GetMaterialCensus() != (1, 0) ||
                !cavity.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                cavity.ReadDrilledTorusFloor(stock.Frame, shortSeam > 0, outer, inner, stock.DrillStation, drill,
                    zone, cancellationToken) is not { } floor)
                return null;

            var complete = AttachDrilledTorusCollars(stock, opening, cavity, floor, zone, cancellationToken, out var edges);
            return complete is not null && complete.IsManifoldSolid && complete.GetMaterialCensus() == (1, 0) &&
                complete.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid
                ? new(complete, stock, tube, drill, trackOrigins ? new(cavity, floor, ceiling, zone, edges!) : null)
                : null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private DrilledHalfTorus? ReadDrilledHalfTorus(BrepFaceId opening, double zone, CancellationToken cancellationToken)
    {
        if (_faces.Length != 4 || _edges.Length is < 8 or > 256 || _vertices.Length > 256 ||
            GetFace(opening).Loops.Length != 3 || _faces.Any(face => face.MassAttribute.HasValue || face.ProceduralBlend is not null ||
                face.ProceduralSweep is not null || face.DraftedSurface is not null || face.ScrewSweepDefinition is not null) ||
            _vertices.Any(vertex => vertex.MassAttribute.HasValue) || _edges.Any(edge => edge.MassAttribute.HasValue ||
                edge.StartVertex is null || edge.EndVertex is null) ||
            ReadSlantedSupportPlane(opening, zone) is not { } bottom ||
            !Frame3d.TryCreateFromStep(bottom.Plane.Origin, bottom.Normal.Scale(-1), bottom.Plane.AxisU, out var planeFrame))
            return null;

        var fit = zone / 32;
        var loops = ReadDrilledTorusRims(opening, planeFrame, fit, cancellationToken);
        if (loops is not [var outside, var firstHole, var secondHole] ||
            PrismCircle(outside.Profile.Segments.AsSpan(), 4 * fit) is not { } outer ||
            PrismCircle(firstHole.Profile.Segments.AsSpan(), 4 * fit) is not { } holeA ||
            PrismCircle(secondHole.Profile.Segments.AsSpan(), 4 * fit) is not { } holeB)
            return null;

        var innerFirst = holeA.Center.DistanceTo(outer.Center) <= fit;
        if (innerFirst == (holeB.Center.DistanceTo(outer.Center) <= fit))
            return null;
        var inner = innerFirst ? holeA : holeB;
        var mouth = innerFirst ? holeB : holeA;
        var openingLoops = GetFace(opening).Loops;
        var innerLoop = openingLoops[innerFirst ? 1 : 2];
        var mouthLoop = openingLoops[innerFirst ? 2 : 1];
        if (DrilledRimWall(opening, mouthLoop) is not { } drill ||
            DrilledRimWall(opening, innerLoop) is not { } torus || DrilledRimWall(opening, openingLoops[0]) != torus ||
            drill == torus || GetFace(drill) is not { SurfaceLabel: CylinderFaceLabel cylinder, Loops.Length: 1 } drillFace ||
            GetFace(torus).Loops.Length != 1 ||
            !drillFace.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
            return null;

        var capIndex = Enumerable.Range(0, _faces.Length).Single(i => i != opening.Index && i != drill.Index && i != torus.Index);
        if (GetFace(new(capIndex)).Loops.Length != 1 || ReadSlantedSupportPlane(new(capIndex), zone) is not { } cap)
            return null;

        var center = planeFrame.ToWorld(new Point3d(outer.Center.X, outer.Center.Y, 0));
        var radial = planeFrame.XAxis.Scale(mouth.Center.X - outer.Center.X).Add(
            planeFrame.YAxis.Scale(mouth.Center.Y - outer.Center.Y));
        if (!Frame3d.TryCreateFromStep(center, planeFrame.ZAxis, radial, out var frame))
            return null;
        var drillCenter = frame.ToLocal(cylinder.Frame.Origin);
        var station = drillCenter.X;
        var height = cap.Plane.Origin.OffsetFrom(frame.Origin).Dot(frame.ZAxis);
        var major = (outer.Radius + inner.Radius) / 2;
        var tube = (outer.Radius - inner.Radius) / 2;
        var margin = 8 * fit;
        var radius = cylinder.Radius;
        if (!(inner.Radius > margin && tube > height + margin && height > margin && radius > margin &&
              station - radius > inner.Radius + margin && station + radius < outer.Radius - margin &&
              Math.Abs(mouth.Radius - radius) <= fit && Math.Abs(drillCenter.Y) <= fit &&
              Math.Abs(station - radial.Length) <= fit && cap.Normal.Dot(frame.ZAxis) < -1 + 1e-12 &&
              cap.Normal.Cross(frame.ZAxis).Length * outer.Radius <= fit &&
              cylinder.Frame.ZAxis.Cross(frame.ZAxis).Length * height <= fit &&
              station - radius < major + Math.Sqrt((tube - height) * (tube + height)) - margin))
            return null;

        var support = new TorusSurface3d(frame, major, tube);
        if (!GetFace(torus).Surface.LiesOnAnalyticSupport(support) ||
            !HasDrilledHalfTorusSeams(torus, frame, inner.Radius, outer.Radius, height, fit) ||
            !HasDrilledHalfTorusIntersections(torus, drill, new(capIndex), frame, major, tube, station, radius, height, fit))
            return null;

        return new(frame, major, tube, station, radius, height, torus, drill, new(capIndex), openingLoops[0], innerLoop, mouthLoop);
    }

    private void ReadDrilledHalfTorusLineage(DrilledHalfTorusShell construction, BrepFaceId opening, ShellLineage lineage,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var stock = construction.Stock;
        var (cavity, floor, insetHeight, zone, edgeMap) = construction.Origins!;
        var fit = zone / 32;
        var frame = stock.Frame;
        if (cavity._faces.Length != 4 || cavity.DrilledRimWall(floor.Face, floor.Inner) is not { } torus ||
            cavity.GetFace(torus).SurfaceLabel is not TorusFaceLabel)
            throw MissingCorrespondence();

        var candidates = Enumerable.Range(0, cavity._faces.Length).Select(i => new BrepFaceId(i))
            .Where(face => face != floor.Face && face != torus).ToArray();
        var drillSupport = new CylinderSurface3d(frame.Translate(frame.XAxis.Scale(stock.DrillStation)), construction.InsetDrill);
        var drills = candidates.Where(face => cavity.GetFace(face) is { SurfaceLabel: CylinderFaceLabel } support &&
            support.Surface.LiesOnAnalyticSupport(drillSupport)).ToArray();
        if (drills is not [var drill])
            throw MissingCorrespondence();
        var ceiling = candidates[0] == drill ? candidates[1] : candidates[0];
        if (cavity.ReadSlantedSupportPlane(ceiling, zone) is not { } plane ||
            !(Math.Abs(plane.Plane.Origin.OffsetFrom(frame.Origin).Dot(frame.ZAxis) - insetHeight) <= fit &&
              plane.Normal.Dot(frame.ZAxis) < -1 + 1e-12 &&
              plane.Normal.Cross(frame.ZAxis).Length * construction.InsetDrill <= fit))
            throw MissingCorrespondence();

        var retained = Enumerable.Repeat(true, _faces.Length + cavity._faces.Length).ToArray();
        retained[opening.Index] = retained[_faces.Length + floor.Face.Index] = false;
        List<int> collars = [opening.Index, opening.Index];
        if (floor.Mouth.HasValue)
            collars.Add(opening.Index);

        var insetFaces = new int[cavity._faces.Length][];
        insetFaces[floor.Face.Index] = [];
        insetFaces[torus.Index] = [stock.Torus.Index];
        insetFaces[drill.Index] = [stock.Drill.Index];
        insetFaces[ceiling.Index] = [stock.Ceiling.Index];
        // The stock rails are copied through the compaction map. The inset uses
        // its actual curve slots to retain identifiable rails through a split.
        var insetEdges = Array.ConvertAll(cavity._edges, _ => Array.Empty<int>());
        CarryWholeRim(stock.InnerRim, floor.Inner);
        if (floor.Mouth is { } mouth)
        {
            CarryWholeRim(stock.OuterRim, floor.Outer);
            CarryWholeRim(stock.Mouth, mouth);
        }
        ReadDividedDrilledTorusEdges(construction, opening, cavity, floor, torus, drill, fit, insetEdges, cancellationToken);
        lineage.ReadRebuiltOpenings(this, cavity, new(insetFaces, insetEdges), retained, collars, edgeMap, construction.Body._edges.Length);

        void CarryWholeRim(BrepLoopId originalLoop, BrepLoopId insetLoop)
        {
            if (GetLoop(originalLoop).Edges is [var sourceUse] && cavity.GetLoop(insetLoop).Edges is [var insetUse] &&
                IsClosed(GetEdge(sourceUse.Edge)) && IsClosed(cavity.GetEdge(insetUse.Edge)))
                insetEdges[insetUse.Edge.Index] = [sourceUse.Edge.Index];
        }

        static bool IsClosed(BrepEdge edge) => edge.StartVertex is { } vertex && edge.EndVertex == vertex;
        static NotSupportedException MissingCorrespondence() => new("The drilled torus shell has no exact inset face correspondence.");
    }

    private void ReadDividedDrilledTorusEdges(DrilledHalfTorusShell construction, BrepFaceId opening, Brep cavity, DrilledTorusFloor floor,
        BrepFaceId insetTorus, BrepFaceId insetDrill, double fit, int[][] origins, CancellationToken cancellationToken)
    {
        var stock = construction.Stock;
        var frame = stock.Frame;
        var drillFrame = frame.Translate(frame.XAxis.Scale(stock.DrillStation));
        MatchRim(stock.InnerRim, floor.Inner, stock.Torus, insetTorus, frame, stock.Major - stock.Tube, stock.Major - construction.InsetTube);
        MatchRim(stock.OuterRim, floor.Outer, stock.Torus, insetTorus, frame, stock.Major + stock.Tube, stock.Major + construction.InsetTube);
        MatchRim(stock.Mouth, floor.Mouth ?? floor.Outer, stock.Drill, insetDrill, drillFrame, stock.DrillRadius, construction.InsetDrill);

        if (Frame3d.TryCreateOrthonormal(frame.Origin.Along(frame.XAxis, stock.Major), frame.XAxis, frame.ZAxis, out var meridian))
        {
            var source = ReadRimSlots(this, stock.Torus, stock.Torus, null);
            var target = ReadRimSlots(cavity, insetTorus, insetTorus, null);
            MatchCircular(source, target, new(meridian, stock.Tube), new(meridian, construction.InsetTube));
        }

        var drillSlots = ReadRimSlots(this, stock.Drill, stock.Drill, null);
        var insetSlots = ReadRimSlots(cavity, insetDrill, insetDrill, null);
        MatchSpans(drillSlots, insetSlots,
            edge => ReadAxialSlot(GetEdge(edge), edge, drillFrame, stock.DrillRadius, fit),
            edge => ReadAxialSlot(cavity.GetEdge(edge), edge, drillFrame, construction.InsetDrill, fit), angular: false);

        void MatchRim(BrepLoopId stockLoop, BrepLoopId cavityLoop, BrepFaceId stockWall, BrepFaceId cavityWall,
            Frame3d circleFrame, double oldRadius, double newRadius) =>
            MatchCircular(ReadRimSlots(this, opening, stockWall, stockLoop), ReadRimSlots(cavity, floor.Face, cavityWall, cavityLoop),
                new(circleFrame, oldRadius), new(circleFrame, newRadius));

        void MatchCircular(BrepEdgeId[] source, BrepEdgeId[] target, Circle3d oldCircle, Circle3d newCircle) =>
            MatchSpans(source, target, edge => ReadCircularSlot(GetEdge(edge), edge, oldCircle, fit),
                edge => ReadCircularSlot(cavity.GetEdge(edge), edge, newCircle, fit), angular: true);

        void MatchSpans(BrepEdgeId[] oldEdges, BrepEdgeId[] newEdges, Func<BrepEdgeId, DrilledEdgeSpan?> readOld,
            Func<BrepEdgeId, DrilledEdgeSpan?> readNew, bool angular)
        {
            if (oldEdges.Length == 0 || newEdges.All(edge => origins[edge.Index].Length != 0))
                return;
            var oldSpans = new List<DrilledEdgeSpan>(oldEdges.Length);
            foreach (var edge in oldEdges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (readOld(edge) is not { } source)
                    return;
                oldSpans.Add(source);
            }
            foreach (var edge in newEdges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (origins[edge.Index].Length != 0 || readNew(edge) is not { } target)
                    continue;
                var matched = oldSpans.Where(source => ContainsDrilledEdgeSpan(source, target, angular)).ToArray();
                if (matched is [var unique])
                    origins[edge.Index] = [unique.Edge.Index];
            }
        }

        BrepEdgeId[] ReadRimSlots(Brep body, BrepFaceId first, BrepFaceId last, BrepLoopId? loop)
        {
            BrepLoopId[] loops = loop is { } rail ? [rail] : body.GetFace(first).Loops.ToArray();
            var slots = new List<BrepEdgeId>();
            foreach (var edge in loops.SelectMany(id => body.GetLoop(id).Edges.ToArray()).Select(use => use.Edge).Distinct())
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (body.GetRadialEdgeUses(edge) is not [var a, var b] ||
                    !(a.Face == first && b.Face == last || a.Face == last && b.Face == first))
                    continue;
                var clock = body.GetEdge(edge).Interval;
                if (first == last && (a.IsUpper == b.IsUpper || a.LoopIndex != b.LoopIndex) ||
                    !SharesClock(a) || !SharesClock(b))
                    return [];
                slots.Add(edge);

                bool SharesClock(BrepEdgeUseReference use)
                {
                    var face = body.GetFace(use.Face);
                    var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                    return trim.Edge == edge && clock.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd);
                }
            }
            return slots.ToArray();
        }
    }

    private readonly record struct DrilledEdgeSpan(BrepEdgeId Edge, ParameterInterval Range, double Roundoff, bool IsWholeTurn = false);

    private static DrilledEdgeSpan? ReadCircularSlot(BrepEdge edge, BrepEdgeId id, Circle3d circle, double fit)
    {
        var spatialRoundoff = DrilledSlotRoundoff(circle.Center, circle.Radius);
        var angularRoundoff = spatialRoundoff / circle.Radius;
        if (!(spatialRoundoff > 0 && spatialRoundoff <= fit && angularRoundoff <= Math.ScaleB(1, -26)))
            return null;
        try
        {
            if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { Degree: 2, ControlPoints.Length: <= 64 } curve ||
                ConicSectionForm.FromSpline(circle, curve) is not { } conic || !(conic.Angles.Length > 4 * angularRoundoff))
                return null;
            var whole = conic.Angles.Length >= Math.Tau - angularRoundoff;
            if (whole != (edge.StartVertex is { } vertex && edge.EndVertex == vertex))
                return null;
            return new(id, conic.Angles, angularRoundoff, whole);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static DrilledEdgeSpan? ReadAxialSlot(BrepEdge edge, BrepEdgeId id, Frame3d frame, double radius, double fit)
    {
        var origin = frame.Origin.Along(frame.XAxis, radius);
        var roundoff = DrilledSlotRoundoff(origin, radius);
        if (!(roundoff > 0 && roundoff <= fit))
            return null;
        try
        {
            if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { Degree: 1, ControlPoints.Length: 2 } line ||
                !line.Weights.IsEmpty && (!(line.Weights[0] > 0) || line.Weights[0] != line.Weights[1]) ||
                !Read(line.ControlPoints[0], out var originHeight) || !Read(line.ControlPoints[1], out var endHeight))
                return null;
            var range = new ParameterInterval(originHeight, endHeight);
            return Math.Abs(range.Min) <= roundoff && range.Length > 4 * roundoff ? new(id, range, roundoff) : null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }

        bool Read(Point3d point, out double height)
        {
            var local = new RoundedVector3d(point) - new RoundedVector3d(origin);
            var axial = local.Dot(new RoundedVector3d(frame.ZAxis));
            height = axial.Low + (axial.High - axial.Low) / 2;
            return axial.IsFinite && axial.High - axial.Low <= roundoff &&
                local.Dot(new RoundedVector3d(frame.XAxis)).Magnitude <= roundoff &&
                local.Dot(new RoundedVector3d(frame.YAxis)).Magnitude <= roundoff;
        }
    }

    private static double DrilledSlotRoundoff(Point3d origin, double radius) =>
        ((RoundedInterval)origin.MaximumMagnitude).TightAdd(radius).TightAdd(1)
            .TightMultiply(CertifiedGeometry.Gamma(128)).High;

    private static bool ContainsDrilledEdgeSpan(DrilledEdgeSpan source, DrilledEdgeSpan target, bool angular)
    {
        if (source.IsWholeTurn)
            return true;
        if (target.IsWholeTurn)
            return false;
        var roundoff = ((RoundedInterval)source.Roundoff).TightAdd(target.Roundoff).High;
        var shift = angular ? Math.Tau * Math.Round((source.Range.Midpoint - target.Range.Midpoint) / Math.Tau) : 0;
        return StartsInside(source.Range.Min, target.Range.Min + shift, sign: 1) &&
            StartsInside(source.Range.Max, target.Range.Max + shift, sign: -1);

        bool StartsInside(double limit, double value, int sign)
        {
            var separation = ((RoundedInterval)value).TightSubtract(limit).TightMultiply(sign);
            if (separation.Low > roundoff || value == limit)
                return true;
            if (separation.Magnitude > roundoff)
                return false;
            if (!angular)
                return Math.Abs(value) <= target.Roundoff && Math.Abs(limit) <= source.Roundoff;

            // The analytic rails share quarter-turn stations in the known support frame.
            // When a clipped endpoint is not at such a station, require separated bounds.
            const double quarter = Math.PI / 2;
            var station = Math.Round(limit / quarter) * quarter;
            return Math.Abs(limit - station) <= source.Roundoff && Math.Abs(value - station) <= target.Roundoff;
        }
    }

    private bool HasValidDrilledHalfTorusOrientation(DrilledHalfTorusShell construction, CancellationToken cancellationToken) =>
        HasValidDrilledTorusOrientation(construction.Stock, construction, cancellationToken);

    private bool HasValidDrilledTorusOrientation(DrilledHalfTorus stock, DrilledHalfTorusShell? construction,
        CancellationToken cancellationToken)
    {
        var body = construction?.Body ?? this;
        var report = body.CheckOutwardSolid(cancellationToken: cancellationToken);
        if (report.IsOutward)
            return true;
        if (report.Status == BrepSolidCheckStatus.VolumeUnavailable)
            return body.HasOutwardWallShells(cancellationToken);
        if (report.Status != BrepSolidCheckStatus.UndecidedVolume || report.Volume is not { } volume)
            return false;
        try
        {
            return ProvesDrilledTorusOrientation(body, stock, construction, volume.GapAllowance, cancellationToken);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private bool ProvesDrilledTorusOrientation(Brep body, DrilledHalfTorus stock, DrilledHalfTorusShell? construction, double gapAllowance,
        CancellationToken cancellationToken)
    {
        var frame = stock.Frame;
        var zone = body.Tolerance;
        var fit = zone / 32;
        var magnitude = ((RoundedInterval)frame.Origin.MaximumMagnitude).TightAdd(stock.Major).TightAdd(stock.Tube);
        var allowance = ((RoundedInterval)zone).TightAdd(fit).TightAdd(magnitude.TightMultiply(CertifiedGeometry.Gamma(128)));
        var outerTube = ((RoundedInterval)stock.Tube).TightSubtract(allowance).Low;
        // On stock, use only the outer quarter of the intact tube, above the blind drill.
        var bandStart = construction is null ? ((RoundedInterval)outerTube).TightMultiply(3d / 4).High :
            ((RoundedInterval)construction.InsetTube).TightAdd(allowance).High;
        var centerlineReach = ((RoundedInterval)stock.Major).TightSubtract(stock.Tube).TightSubtract(allowance);
        var drillRadius = construction?.InsetDrill ?? stock.DrillRadius;
        if (!(fit > 0 && allowance.High > 0 && bandStart > 2 * allowance.High && outerTube > bandStart &&
              centerlineReach.Low > 0 && ((RoundedInterval)stock.DrillStation).TightSubtract(drillRadius).Low > allowance.High &&
              gapAllowance >= 0 && double.IsFinite(gapAllowance)) ||
            body._shells is not [var outside, var inside] || outside.Faces.Length != body._faces.Length ||
            inside.Faces.Length != body._faces.Length)
            return false;

        var original = GetFace(stock.Torus);
        var sourceUse = ReadOutwardFaceUse(stock.Torus);
        var exposed = outside.Faces.ToArray().Where(use => ReferenceEquals(body.GetFace(use.Face).Surface, original.Surface)).ToArray();
        if (exposed is not [var outer] || outer.IsReversed != sourceUse.IsReversed)
            return false;

        var label = new TorusFaceLabel(frame, stock.Major, stock.Tube, 0);
        if (!HasCanonicalDrilledTorusCarrier(original, label, zone, fit) ||
            !HasProtectedDrilledTorusTrims(body, outer.Face, frame, allowance.High, cancellationToken))
            return false;

        var foot = frame.Origin.Along(frame.XAxis, -stock.Major);
        BrepFaceId? innerFace = null;
        if (construction is not null)
        {
            var insetLabel = label with { MinorRadius = construction.InsetTube };
            var inner = Enumerable.Range(0, body._faces.Length).Select(i => new BrepFaceId(i))
                .Where(id => Equals(body.GetFace(id).SurfaceLabel, insetLabel)).ToArray();
            if (inner is not [var inset] ||
                !HasCanonicalDrilledTorusCarrier(body.GetFace(inset), insetLabel, zone, fit) ||
                !HasProtectedDrilledTorusTrims(body, inset, frame, allowance.High, cancellationToken) ||
                !body.TryGetFaceParametersAtPoint(inset, foot.Along(frame.ZAxis, construction.InsetTube), fit, out var insetUv) ||
                !new FaceUvRegion(body, body.GetFace(inset)).IsInterior(insetUv))
                return false;
            innerFace = inset;
        }

        // The other faces must lie below the entire upper tube sector. Its angle is within
        // half a radian of the top, so its relative height is at least 1 - (1/2)^2/2.
        var sectorFloor = ((RoundedInterval)bandStart).TightMultiply(7d / 8).TightSubtract(allowance).Low;
        if (!(sectorFloor > 0 && sectorFloor < outerTube))
            return false;
        var origin = new RoundedVector3d(frame.Origin);
        var up = new RoundedVector3d(frame.ZAxis);
        foreach (var use in outside.Faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (use.Face == outer.Face)
                continue;
            var surface = body.GetFace(use.Face).Surface;
            var axialLimit = use.Face == innerFace ? outerTube : sectorFloor;
            foreach (var weight in surface.Weights)
                if (!(weight > 0))
                    return false;
            foreach (var control in surface.ControlPoints)
                if (!((new RoundedVector3d(control) - origin).Dot(up).High < axialLimit))
                    return false;
        }

        var top = foot.Along(frame.ZAxis, stock.Tube);
        var face = body.GetFace(outer.Face);
        if (!body.TryGetFaceParametersAtPoint(outer.Face, top, fit, out var uv) ||
            !new FaceUvRegion(body, face).IsInterior(uv) ||
            !body.TryGetFaceNormalAtUv(outer, uv, out var normal) ||
            !(new RoundedVector3d(normal.Direction).Dot(up).Low > up.ScaledLength().TightMultiply(normal.ErrorBound).High) ||
            !HasConnectedDrilledTorusShell(body, outer.Face, cancellationToken))
            return false;

        var above = foot.Along(frame.ZAxis, stock.Tube + 4 * allowance.High);
        var wall = foot.Along(frame.ZAxis, double.Lerp(bandStart, outerTube, .5));
        var outwardSite = body.ClassifyPoint(above, tolerance: zone, bodyTolerance: zone).Region;
        var materialSite = body.ClassifyPoint(wall, tolerance: zone, bodyTolerance: zone).Region;
        if (outwardSite is not { } air || !body.GetRegion(air).IsExterior ||
            materialSite is not { } solid || body.GetRegion(solid).IsVoid)
            return false;

        // The one-radian sectors about the opposite azimuth and the tube top avoid
        // the drill and the floor. Inside the allowance, their wall band has Jacobian
        // (major + s cos(v))*s, bounded below by centerlineReach*s.
        var volume = ((RoundedInterval)outerTube).TightSubtract(bandStart)
            .TightMultiply(((RoundedInterval)outerTube).TightAdd(bandStart))
            .TightMultiply(centerlineReach).TightMultiply(.5).TightSubtract(gapAllowance);
        return volume.Low > 0;
    }

    private static bool HasCanonicalDrilledTorusCarrier(BrepFace face, TorusFaceLabel expected, double zone, double fit)
    {
        var carrier = face.NurbsForm;
        // A rotational half-sweep stores half a meridian. Cutting a complete torus
        // instead leaves the whole canonical net and restricts it with face trims.
        var tubeSweep = carrier.ControlPointCountV switch
        {
            5 => Math.PI,
            9 when face.SurfaceLabel is TorusFaceLabel { TubeStartRadians: 0 } => Math.Tau,
            _ => 0,
        };
        return tubeSweep > 0 && FitsSlantedConicNet(carrier,
            SurfaceSplineForm.Create(expected, new(0, 0, Math.Tau, tubeSweep), zone).Spline, fit);
    }

    private static bool HasProtectedDrilledTorusTrims(Brep body, BrepFaceId face, Frame3d frame, double allowance,
        CancellationToken cancellationToken)
    {
        var origin = new RoundedVector3d(frame.Origin);
        var across = new RoundedVector3d(frame.XAxis);
        var up = new RoundedVector3d(frame.ZAxis);
        var visited = new HashSet<BrepEdgeId>();
        foreach (var loop in body.GetFace(face).Loops)
        foreach (var use in body.GetLoop(loop).Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!visited.Add(use.Edge))
                continue;
            var edge = body.GetEdge(use.Edge);
            if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } curve)
                return false;
            foreach (var weight in curve.Weights)
                if (!(weight > 0))
                    return false;

            // A positive spline lies in its control hull. Every boundary stays within
            // the floor band or on the drill side, so no trim cuts the opposite upper chart.
            var isAtFloor = true;
            var isDrillSide = true;
            foreach (var control in curve.ControlPoints)
            {
                var local = new RoundedVector3d(control) - origin;
                isAtFloor &= local.Dot(up).Magnitude <= allowance;
                isDrillSide &= local.Dot(across).Low > allowance;
            }
            if (!isAtFloor && !isDrillSide)
                return false;
        }
        return visited.Count != 0;
    }

    private static bool HasConnectedDrilledTorusShell(Brep body, BrepFaceId start, CancellationToken cancellationToken)
    {
        var pending = new Queue<BrepFaceId>();
        var reached = new HashSet<BrepFaceId> { start };
        pending.Enqueue(start);
        while (pending.TryDequeue(out var face))
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var loop in body.GetFace(face).Loops)
            foreach (var edge in body.GetLoop(loop).Edges)
            foreach (var use in body.GetRadialEdgeUses(edge.Edge))
                if (reached.Add(use.Face))
                    pending.Enqueue(use.Face);
        }
        return reached.Count == body._faces.Length;
    }

    private bool HasDrilledHalfTorusSeams(BrepFaceId torus, Frame3d frame, double inner, double outer, double height, double fit)
    {
        var torusFace = GetFace(torus);
        var seen = new HashSet<BrepEdgeId>();
        var hasLong = false;
        var hasShort = false;
        var loop = GetLoop(torusFace.Loops[0]);
        foreach (var use in loop.Edges)
        {
            if (!seen.Add(use.Edge))
                continue;
            var radial = GetRadialEdgeUses(use.Edge);
            if (radial is not [var a, var b] || a.Face != torus || b.Face != torus || a.IsUpper == b.IsUpper)
                continue;
            var edge = GetEdge(use.Edge);
            if (GetPrismEndpoints(edge) is not { } ends)
                return false;
            var p = frame.ToLocal(ends.Start);
            var q = frame.ToLocal(ends.End);
            if (Math.Abs(p.Y) > fit || Math.Abs(q.Y) > fit)
                return false;
            var (low, high) = p.Z < q.Z ? (p, q) : (q, p);
            if (Math.Abs(low.Z) > fit || high.Z <= fit)
                return false;
            if (!hasLong && Math.Abs(low.X - inner) <= fit && Math.Abs(high.Z - height) <= fit)
                hasLong = true;
            else if (!hasShort && Math.Abs(low.X - outer) <= fit && high.Z < height - fit)
                hasShort = true;
            else
                return false;
        }
        return hasLong && hasShort;
    }

    private bool HasDrilledHalfTorusIntersections(BrepFaceId torus, BrepFaceId drill, BrepFaceId ceiling,
        Frame3d frame, double major, double tube, double station, double drillRadius, double height, double fit)
    {
        var far = station + drillRadius;
        var torusRadius = major + Math.Sqrt((tube - height) * (tube + height));
        var capX = (torusRadius * torusRadius + station * station - drillRadius * drillRadius) / (2 * station);
        var capY = Math.Sqrt((torusRadius - capX) * (torusRadius + capX));
        var radial = far - major;
        var mergerHeight = Math.Sqrt((tube - radial) * (tube + radial));
        if (!(capY > fit && mergerHeight > fit && mergerHeight < height - fit))
            return false;

        Point3d east = new(far, 0, mergerHeight);
        Point3d plus = new(capX, capY, height);
        Point3d minus = new(capX, -capY, height);
        Point3d meridian = new(torusRadius, 0, height);
        var torusDrill = new HashSet<Point3d>();
        var torusCeiling = new HashSet<Point3d>();
        var drillCeiling = false;
        for (var i = 0; i < _edges.Length; i++)
        {
            var edge = new BrepEdgeId(i);
            if (GetRadialEdgeUses(edge) is not [var a, var b])
                return false;
            if (HasFaces(torus, drill, a.Face, b.Face))
            {
                if (!AddSignedMatch(torusDrill, edge, east))
                    return false;
            }
            else if (HasFaces(torus, ceiling, a.Face, b.Face))
            {
                if (!AddSignedMatch(torusCeiling, edge, meridian))
                    return false;
            }
            else if (HasFaces(drill, ceiling, a.Face, b.Face))
            {
                if (drillCeiling || !Matches(edge, plus, minus))
                    return false;
                drillCeiling = true;
            }
        }
        return torusDrill.Count == 2 && torusCeiling.Count == 2 && drillCeiling;

        bool AddSignedMatch(HashSet<Point3d> roots, BrepEdgeId edge, Point3d start) =>
            Matches(edge, start, plus) ? roots.Add(plus) : Matches(edge, start, minus) && roots.Add(minus);

        bool Matches(BrepEdgeId edge, Point3d a, Point3d b)
        {
            if (GetPrismEndpoints(GetEdge(edge)) is not { } ends)
                return false;
            var start = frame.ToLocal(ends.Start);
            var end = frame.ToLocal(ends.End);
            return (Near(start, a) && Near(end, b)) || (Near(start, b) && Near(end, a));
        }

        bool Near(Point3d a, Point3d b) => (new RoundedVector3d(a) - new RoundedVector3d(b)).ScaledLength().High <= 4 * fit;

        static bool HasFaces(BrepFaceId first, BrepFaceId second, BrepFaceId a, BrepFaceId b) =>
            a == first && b == second || a == second && b == first;
    }

    private PrismLoop[]? ReadDrilledTorusRims(BrepFaceId floor, Frame3d frame, double fit, CancellationToken cancellationToken)
    {
        var body = this;
        var loops = GetFace(floor).Loops;
        if (loops.Length < 2)
            return null;
        var ringWall = loops.ToArray().Skip(1).Select(loop => DrilledRimWall(floor, loop))
            .FirstOrDefault(wall => wall is { } id && GetFace(id).SurfaceLabel is TorusFaceLabel);
        if (ringWall is { } torus && GetFace(torus) is
            { SurfaceLabel: TorusFaceLabel { MinorRadius: > 0 } label } carrier && label.MajorRadius > label.MinorRadius &&
            label.Frame.ZAxis.Cross(frame.ZAxis).Length * (label.MajorRadius + label.MinorRadius) <= fit &&
            Math.Abs(label.Frame.Origin.OffsetFrom(frame.Origin).Dot(frame.ZAxis)) <= fit &&
            carrier.Surface.LiesOnAnalyticSupport(new TorusSurface3d(label.Frame, label.MajorRadius, label.MinorRadius)))
        {
            // A sliced annular rim may have many short arcs. Give the circle reader the
            // known support so it can certify their actual curves without a three-point fit.
            var edges = (BrepEdge[])_edges.Clone();
            for (var i = 0; i < loops.Length; i++)
                if (DrilledRimWall(floor, loops[i]) == torus)
                    Seed(loops[i], label.MajorRadius + (i == 0 ? label.MinorRadius : -label.MinorRadius));
            body = new(_vertices, edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);

            void Seed(BrepLoopId loop, double radius)
            {
                var circle = new Circle3d(label.Frame, radius);
                foreach (var use in GetLoop(loop).Edges)
                    edges[use.Edge.Index] = edges[use.Edge.Index] with { CurveLabel = circle };
            }
        }

        return body.ReadPrismCap(new(ReadOutwardFaceUse(floor), 0), new(frame, fit), fit, cancellationToken)?.Loops;
    }

    private BrepFaceId? DrilledRimWall(BrepFaceId floor, BrepLoopId loop)
    {
        BrepFaceId? wall = null;
        foreach (var use in GetLoop(loop).Edges)
        {
            if (GetRadialEdgeUses(use.Edge) is not [var a, var b] || a.Face == b.Face || a.Face != floor && b.Face != floor)
                return null;
            var other = a.Face == floor ? b.Face : a.Face;
            if (wall is { } prior && prior != other)
                return null;
            wall = other;
        }
        return wall;
    }

    private readonly record struct DrilledTorusFloor(BrepFaceId Face, BrepLoopId Outer, BrepLoopId Inner, BrepLoopId? Mouth);

    private DrilledTorusFloor? ReadDrilledTorusFloor(Frame3d frame, bool retainedSeam, double outerRadius, double innerRadius,
        double drillStation, double drillRadius, double zone, CancellationToken cancellationToken)
    {
        var capCount = retainedSeam ? 3 : 2;
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = new BrepFaceId(i);
            if (GetFace(face).Loops.Length != capCount || ReadSlantedSupportPlane(face, zone) is not { } floor ||
                Math.Abs(floor.Plane.Origin.OffsetFrom(frame.Origin).Dot(frame.ZAxis)) > zone / 32 ||
                !(floor.Normal.Dot(frame.ZAxis) < -1 + 1e-12) ||
                ReadDrilledTorusRims(face, frame, zone / 32, cancellationToken) is not { } rims)
                continue;

            var loops = GetFace(face).Loops;
            if (!IsCircle(rims[1], default, innerRadius))
                return null;
            var center = new Point2d(drillStation, 0);
            if (retainedSeam && (!IsCircle(rims[0], default, outerRadius) || !IsCircle(rims[2], center, drillRadius)) ||
                !retainedSeam && !HasNotchRoots(rims[0], outerRadius, center, drillRadius))
                return null;
            return new(face, loops[0], loops[1], retainedSeam ? loops[2] : null);
        }
        return null;

        bool IsCircle(PrismLoop loop, Point2d center, double radius) =>
            PrismCircle(loop.Profile.Segments.AsSpan(), zone / 8) is { } circle &&
            circle.Center.DistanceTo(center) <= zone / 8 && Math.Abs(circle.Radius - radius) <= zone / 8;

        bool HasNotchRoots(PrismLoop loop, double outerRadius, Point2d center, double drillRadius)
        {
            var x = (outerRadius * outerRadius + center.X * center.X - drillRadius * drillRadius) / (2 * center.X);
            var y = Math.Sqrt((outerRadius - x) * (outerRadius + x));
            if (!(y > zone / 8))
                return false;
            var previous = Carrier(loop.Profile.Segments[^1]);
            var hasPlus = false;
            var hasMinus = false;
            foreach (var segment in loop.Profile.Segments)
            {
                var current = Carrier(segment);
                if (current < 0 || previous < 0)
                    return false;
                if (current != previous)
                {
                    if (!hasPlus && segment.Start.DistanceTo(new(x, y)) <= zone / 8)
                        hasPlus = true;
                    else if (!hasMinus && segment.Start.DistanceTo(new(x, -y)) <= zone / 8)
                        hasMinus = true;
                    else
                        return false;
                }
                previous = current;
            }
            return hasPlus && hasMinus;

            int Carrier(PlanarProfileSegment segment) => segment is not ProfileArc arc ? -1 :
                arc.Center.OffsetFrom(default).Length <= zone / 8 && Math.Abs(arc.Radius - outerRadius) <= zone / 8 ? 0 :
                arc.Center.DistanceTo(center) <= zone / 8 && Math.Abs(arc.Radius - drillRadius) <= zone / 8 ? 1 : -1;
        }
    }

    private static Brep BuildDrilledHalfTorusCell(Frame3d frame, double major, double tube, double drillStation, double drill,
        double ceiling, double zone, CancellationToken cancellationToken)
    {
        if (!Frame3d.TryCreateOrthonormal(frame.Origin.Along(frame.XAxis, major), frame.XAxis, frame.ZAxis, out var meridian))
            throw new ArithmeticException("The torus meridian frame cannot be represented.");
        var arc = new CircularArc3d(new(meridian, tube), 0, Math.PI).ToBSplineCurve();
        var radial = new LineSegment3d(arc.Evaluate(arc.DomainEnd), arc.Evaluate(arc.DomainStart)).ToBSplineCurve();
        var half = BrepPrimitives.CreateRotationalSweep([arc, radial], frame.Origin, frame.ZAxis, 360, tolerance: zone);
        var tool = BrepPrimitives.CreateCylinder(frame.Translate(frame.XAxis.Scale(drillStation)), drill, ceiling);
        var cavity = Boolean(half, tool, BrepBooleanOperation.Difference, tolerance: zone, cancellationToken: cancellationToken);

        // The unlabeled sweep uses four azimuth quarters and two tube quarters, from
        // the outer equator. Keep the actual spline clocks and check the complete net
        // against the analytic chart before recording the independently carried label.
        var label = new TorusFaceLabel(frame, major, tube, 0);
        var reference = SurfaceSplineForm.Create(label, new(0, 0, Math.Tau, Math.PI), zone).Spline;
        var support = new TorusSurface3d(frame, major, tube);
        var candidates = Enumerable.Range(0, cavity._faces.Length).Where(i =>
            FitsSlantedConicNet(cavity._faces[i].NurbsForm, reference, zone / 32) &&
            cavity._faces[i].Surface.LiesOnAnalyticSupport(support)).ToArray();
        if (candidates is not [var torus])
            throw new NotSupportedException("The inset torus does not have one certified half-torus chart.");
        var faces = (BrepFace[])cavity._faces.Clone();
        faces[torus] = faces[torus].WithSurfaceLabel(label);
        return new(cavity._vertices, cavity._edges, cavity._loops, faces, cavity._shells, cavity._regions,
            cavity._authoredRadialUses, tolerance: cavity.Tolerance);
    }

    private Brep? AttachDrilledTorusCollars(DrilledHalfTorus stock, BrepFaceId opening, Brep cavity, DrilledTorusFloor floor,
        double zone, CancellationToken cancellationToken, out Dictionary<BrepEdgeId, BrepEdgeId>? edgeMap)
    {
        edgeMap = null;
        var pair = BrepStitcher.Compose([this, cavity]);
        var loops = new List<BrepLoop>(pair._loops);
        var faces = new List<BrepFace>(pair._faces);
        var exterior = new List<BrepFaceUse>(pair._faces.Length + 1);
        var frame = stock.Frame;
        var plane = new PlanarSurface3d(frame.Origin, frame.XAxis, frame.YAxis.Scale(-1));
        var bounds = Bounds2d.Empty;
        for (var i = 0; i < _faces.Length; i++)
            if (i != opening.Index)
                exterior.Add(ReadOutwardFaceUse(new(i)));
        for (var i = 0; i < cavity._faces.Length; i++)
            if (i != floor.Face.Index)
                exterior.Add(new(new(_faces.Length + i), !cavity.ReadOutwardFaceUse(new(i)).IsReversed));

        var sourceFloor = ReadOutwardFaceUse(opening);
        var cavityFloor = cavity.ReadOutwardFaceUse(floor.Face);
        var stockOuter = LiftLoop(this, sourceFloor, stock.OuterRim, edgeOffset: 0, reverse: false);
        var stockInner = LiftLoop(this, sourceFloor, stock.InnerRim, edgeOffset: 0, reverse: false);
        var stockMouth = LiftLoop(this, sourceFloor, stock.Mouth, edgeOffset: 0, reverse: false);
        var cavityOuter = LiftLoop(cavity, cavityFloor, floor.Outer, _edges.Length, reverse: true);
        var cavityInner = LiftLoop(cavity, cavityFloor, floor.Inner, _edges.Length, reverse: true);
        if (stockOuter is null || stockInner is null || stockMouth is null || cavityOuter is null || cavityInner is null)
            return null;

        if (floor.Mouth is { } mouth)
        {
            if (LiftLoop(cavity, cavityFloor, mouth, _edges.Length, reverse: true) is not { } cavityMouth)
                return null;
            AddCollar(stockOuter.Value, cavityOuter.Value);
            AddCollar(cavityMouth, stockMouth.Value);
        }
        else
            AddCollar(stockOuter.Value, cavityOuter.Value, stockMouth.Value);
        AddCollar(cavityInner.Value, stockInner.Value);

        var outward = exterior.ToArray();
        var inward = Array.ConvertAll(outward, use => use with { IsReversed = !use.IsReversed });
        var draft = new Brep(pair._vertices, pair._edges, loops.ToArray(), faces.ToArray(),
            [new(new(0), outward), new(new(1), inward)], [new(true, [new(0)]), new(false, [new(1)])], zone);
        var keep = new bool[faces.Count];
        foreach (var use in outward)
            keep[use.Face.Index] = true;
        return BrepStitcher.KeepFaces(draft, keep, out edgeMap, out _);

        void AddCollar(params BrepLoopId[] boundary)
        {
            // Positive spline weights keep every trim within its control hull.
            var rectangle = new Bounds2d(Math.BitDecrement(bounds.Min.X), Math.BitDecrement(bounds.Min.Y),
                Math.BitIncrement(bounds.Max.X), Math.BitIncrement(bounds.Max.Y));
            if (!rectangle.IsValid || !rectangle.Min.IsFinite || !rectangle.Max.IsFinite)
                throw new ArithmeticException("The annular collar chart cannot enclose its trim controls.");
            exterior.Add(new(new(faces.Count), false));
            faces.Add(new(plane, rectangle, boundary));
        }

        BrepLoopId? LiftLoop(Brep cell, BrepFaceUse cap, BrepLoopId id, int edgeOffset, bool reverse)
        {
            var traversal = cap with { IsReversed = cap.IsReversed ^ reverse };
            var count = cell.GetLoop(id).TrimCount;
            var trims = new BrepEdgeUse[count];
            for (var i = 0; i < count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var use = cell.GetLoopEdgeUse(traversal, id, i);
                var edge = cell.GetEdge(use.Edge);
                if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } curve)
                    return null;
                var controls = new Point3d[curve.ControlPoints.Length];
                for (var j = 0; j < controls.Length; j++)
                {
                    var point = frame.ToLocal(curve.ControlPoints[j]);
                    if (!point.IsFinite || Math.Abs(point.Z) > zone / 32 || !curve.Weights.IsEmpty && !(curve.Weights[j] > 0))
                        return null;
                    controls[j] = new(point.X, -point.Y, 0);
                    bounds = bounds.Include(new(point.X, -point.Y));
                }
                var trim = BSplineCurve.FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights);
                trims[i] = new(new(edgeOffset + use.Edge.Index), use.IsReversed, trim);
            }
            var loop = new BrepLoopId(loops.Count);
            loops.Add(new(trims));
            return loop;
        }
    }
}
