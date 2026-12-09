// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded coplanar body split in solidcore-ops/src/split.rs (SolidCraft #3447).

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private (Brep Negative, Brep Positive)? TrySplitCoplanarShoulder(PlanarSurface3d tool, Bounds2d domain,
        double tolerance, CancellationToken cancellationToken)
    {
        if (CardinalAxis(tool.AxisU) < 0 || CardinalAxis(tool.AxisV) < 0 || CardinalAxis(tool.Normal) < 0 ||
            GetMaterialCensus() != (1, 0))
            return null;

        try
        {
            return new CoplanarShoulderCut(this, tool, domain, tolerance, cancellationToken).Build();
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static int CardinalAxis(Vector3d direction) => direction switch
    {
        { X: 1 or -1, Y: 0, Z: 0 } => 0,
        { X: 0, Y: 1 or -1, Z: 0 } => 1,
        { X: 0, Y: 0, Z: 1 or -1 } => 2,
        _ => -1,
    };

    private sealed class CoplanarShoulderCut(Brep stock, PlanarSurface3d tool, Bounds2d domain,
        double tolerance, CancellationToken cancellationToken)
    {
        private readonly int _axis = CardinalAxis(tool.Normal);
        private readonly double _proofTolerance = tolerance / 8;

        public (Brep Negative, Brep Positive)? Build()
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!stock.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return null;
            var window = domain.Expand(-tolerance);
            // The whole modeled surface net must fit, so a shortened tool cannot fall through
            // to this separation of a complete shoulder.
            foreach (var face in stock._faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!HasPositiveWeights(face.Surface) || face.Surface.ControlPoints.ToArray().Any(point =>
                        !window.Contains(tool.GetParameters(point))))
                    return null;
            }

            var source = ReadSides(stock, out var coincident);
            var crossing = source.Where(face => face.Side == CutSide.Crossing).Select(face => face.Face).ToArray();
            if (coincident != 1 || crossing.Length != 2 || crossing.Any(id => stock.GetFace(id) is not { Plane: not null, Loops.Length: 1 }))
                return null;
            var shared = stock.GetFaceEdgeIds(crossing[0]).Intersect(stock.GetFaceEdgeIds(crossing[1])).ToArray();
            if (shared.Length != 1 || !TryReadStation(shared[0], crossing, out var parameter, out var joint))
                return null;

            var cuts = crossing.Select(face => ReadChord(face, shared[0], joint)).ToArray();
            if (cuts.Any(cut => cut is null) || cuts[0]!.Endpoint == cuts[1]!.Endpoint)
                return null;

            // Split the shared spatial edge once so the two fresh face sections end at the
            // same topological vertex, on the original edge's possibly non-unit clock.
            var splitVertex = new BrepVertexId(stock._vertices.Length);
            var body = stock.ApplyBoundarySplits([.. stock._vertices, new BrepVertex(joint)],
                new() { [shared[0]] = [(parameter, splitVertex)] }, cancellationToken,
                preserveMatchedTrimParameters: true, trimContactTolerance: tolerance).Body;
            foreach (var candidate in cuts)
            {
                var cut = candidate!;
                cancellationToken.ThrowIfCancellationRequested();
                var section = new BrepEdge(cut.Spatial, new(0, 1), cut.Endpoint, splitVertex);
                var inserted = body.InsertFaceSection(cut.Face, section, cut.Trim, tolerance, cancellationToken,
                    mergeEndpointRoundoff: true);
                if (inserted.NewFace is null)
                    return null;
                body = inserted.Body;
            }

            var partition = ReadSides(body, out var remainingCoincident);
            if (remainingCoincident != 1 || partition.Any(face => face.Side == CutSide.Crossing))
                return null;
            var negative = body.RemoveFaces(partition.Where(face => face.Side == CutSide.Positive).Select(face => face.Face).ToArray(),
                cancellationToken);
            var positive = body.RemoveFaces(partition.Where(face => face.Side == CutSide.Negative).Select(face => face.Face).ToArray(),
                cancellationToken);
            var back = ReadFrontier(negative);
            var front = ReadFrontier(positive);
            if (back is null || front is null || !SameFrontiers(back, front))
                return null;

            var sealedNegative = Close(negative, back, joint);
            var sealedPositive = Close(positive, front, joint);
            cancellationToken.ThrowIfCancellationRequested();
            return sealedNegative is not null && sealedPositive is not null ? (sealedNegative, sealedPositive) : null;
        }

        private (BrepFaceId Face, CutSide Side)[] ReadSides(Brep body, out int coincident)
        {
            var sides = body.ReadOutwardSides();
            var result = new (BrepFaceId Face, CutSide Side)[body._faces.Length];
            var toolLevel = Coordinate(tool.Origin);
            var toolSign = Coordinate(tool.Normal);
            coincident = 0;
            for (var i = 0; i < result.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = new BrepFaceId(i);
                var face = body._faces[i];
                if (sides[i] is not { } reversed)
                    throw new NotSupportedException("Each partition face needs an outward use.");
                var axisRange = ReadFaceCoordinate(body, face);
                var signed = axisRange.TightSubtract(toolLevel).TightMultiply(toolSign);
                if (!signed.IsFinite)
                    throw new NotSupportedException("The cut face has no certified enclosure.");
                var scale = Math.Max(1, Math.Max(Math.Abs(toolLevel), axisRange.Magnitude));
                var roundoff = Math.Min(_proofTolerance, scale * CertifiedGeometry.Gamma(512));
                var negative = signed.Low < -roundoff;
                var positive = signed.High > roundoff;
                var side = negative && positive ? CutSide.Crossing : negative ? CutSide.Negative : CutSide.Positive;
                if (!negative && !positive)
                {
                    if (face.Plane is not { } plane || CardinalAxis(plane.Normal) != _axis || Distance(plane.Origin) != 0)
                        throw new NotSupportedException("A face inside the station band must have the exact cutting support.");
                    var outward = reversed ? plane.Normal.Scale(-1) : plane.Normal;
                    side = outward.Dot(tool.Normal) > 0 ? CutSide.Negative : CutSide.Positive;
                    coincident++;
                }
                result[i] = (id, side);
            }
            return result;
        }

        private RoundedInterval ReadFaceCoordinate(Brep body, BrepFace face)
        {
            if (face.Plane is not { } chart)
            {
                if (!HasPositiveWeights(face.Surface))
                    throw new NotSupportedException("A curved face needs a positive-weight enclosure.");
                var bounds = face.Surface.GetControlNetBounds();
                if (bounds.IsInitial)
                    throw new NotSupportedException("The curved face has no certified enclosure.");
                return new(Coordinate(bounds.Min), Coordinate(bounds.Max));
            }

            RoundedInterval origin = Coordinate(chart.Origin);
            var u = Coordinate(chart.AxisU);
            var v = Coordinate(chart.AxisV);
            if (u == 0 && v == 0)
                return origin;

            // An affine coordinate attains its extrema on the boundary of a compact planar
            // face. Use the actual UV trims of this face, including bounded rational segments.
            RoundedInterval? range = null;
            foreach (var loopId in face.Loops)
            {
                var loop = body.GetLoop(loopId);
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var trim = loop.GetTrim(i).ParameterCurve;
                    if (trim is null || !(trim.DomainStart < trim.DomainEnd) || !CurveGapQueries.TryEncloseCurve(trim,
                            new(trim.DomainStart, trim.DomainEnd), out var uv))
                        throw new NotSupportedException("Each varying planar face needs an authored, bounded UV enclosure.");
                    var projected = origin.TightAdd(uv.X.TightMultiply(u)).TightAdd(uv.Y.TightMultiply(v));
                    if (!projected.IsFinite)
                        throw new NotSupportedException("The planar face coordinate is not representable.");
                    range = range is { } bound ? bound.Hull(projected) : projected;
                }
            }
            return range ?? throw new NotSupportedException("A varying planar face has no bounded trim.");
        }

        private bool TryReadStation(BrepEdgeId shared, BrepFaceId[] crossing, out double clock, out Point3d anchor)
        {
            clock = 0;
            anchor = default;
            var edge = stock.GetEdge(shared);
            var radial = stock.GetRadialEdgeUses(shared);
            var affine = edge.Curve is LineSegment3d || edge.Curve is BSplineCurve { Degree: 1, ControlPoints.Length: 2,
                Weights.IsEmpty: true } spline && spline.Knots.SequenceEqual([edge.Interval.Min, edge.Interval.Min,
                    edge.Interval.Max, edge.Interval.Max]);
            if (!affine || edge.StartVertex is null || edge.EndVertex is null || radial.Length != 2 ||
                radial[0].Face == radial[1].Face || !crossing.Contains(radial[0].Face) || !crossing.Contains(radial[1].Face) ||
                !stock.TryBoundEdgeTrimGap(shared, _proofTolerance, out _, cancellationToken))
                return false;
            var first = Distance(edge.Curve.Evaluate(edge.Interval.Min));
            var last = Distance(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left));
            if (!(Math.Min(first, last) < -tolerance && Math.Max(first, last) > tolerance))
                return false;
            clock = edge.Interval.Evaluate(-first / (last - first));
            anchor = edge.Curve.Evaluate(clock);
            return edge.Interval.Min < clock && clock < edge.Interval.Max && Math.Abs(Distance(anchor)) <= _proofTolerance &&
                domain.Contains(tool.GetParameters(anchor));
        }

        private ShoulderChord? ReadChord(BrepFaceId id, BrepEdgeId shared, Point3d anchor)
        {
            var face = stock.GetFace(id);
            var chart = face.Plane!;
            var form = face.Surface;
            if (form.DegreeU != 1 || form.DegreeV != 1 || form.ControlPointCountU != 2 || form.ControlPointCountV != 2 ||
                !form.Weights.IsEmpty)
                return null;
            var chartDebit = BoundEdgeTrimPlaneForm(chart, form);
            var end = chart.GetParameters(anchor);
            ShoulderChord? found = null;
            var vertices = stock.GetFaceEdgeIds(id).SelectMany(edgeId =>
            {
                var edge = stock.GetEdge(edgeId);
                return new[] { edge.StartVertex, edge.EndVertex };
            }).Distinct();
            foreach (var candidate in vertices)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (candidate is not { } vertex)
                    return null;
                var point = stock.GetVertex(vertex).Point;
                if (Math.Abs(Distance(point)) > _proofTolerance || !domain.Contains(tool.GetParameters(point)))
                    continue;
                var start = chart.GetParameters(point);
                var spatial = new LineSegment3d(point, anchor);
                var trim = new LineSegment3d(new(start.X, start.Y, 0), new(end.X, end.Y, 0)).ToBSplineCurve();
                var intervals = stock.ClassifyFaceCurve(id, new CurveOnSurface(form, trim), tolerance, cancellationToken).Intervals;
                if (intervals is not [{ Parameters.Min: 0, Parameters.Max: 1 } interval] ||
                    interval.Midpoint.Classification.Location != BrepFacePointLocation.Interior ||
                    interval.Start.Classification.Vertex != vertex || interval.End.Classification.Edge != shared)
                    continue;

                var firstGap = EndpointGap(chart.Evaluate(start.X, start.Y), point);
                var lastGap = EndpointGap(chart.Evaluate(end.X, end.Y), anchor);
                var lift = Math.BitIncrement(Math.Max(firstGap, lastGap) + chartDebit);
                if (!(lift <= _proofTolerance) || found is not null)
                    return null;
                found = new(id, vertex, spatial, trim);
            }
            return found;
        }

        private LineSegment3d[]? ReadFrontier(Brep open)
        {
            var edges = new List<LineSegment3d>();
            for (var i = 0; i < open._edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = new BrepEdgeId(i);
                if (!open.IsLaminaEdge(id))
                    continue;
                var edge = open._edges[i];
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                    return null;
                var a = open.GetVertex(start).Point;
                var b = open.GetVertex(end).Point;
                var chord = new LineSegment3d(Project(a), Project(b));
                if (!domain.Contains(tool.GetParameters(chord.Start)) || !domain.Contains(tool.GetParameters(chord.End)) ||
                    !edge.Curve.TryBoundCorrespondenceGap(edge.Interval, chord, new(0, 1), out var gap,
                        cancellationToken: cancellationToken) || gap > _proofTolerance ||
                    !open.TryBoundEdgeTrimGap(id, _proofTolerance, out _, cancellationToken))
                    return null;
                edges.Add(chord);
            }
            return edges.Count == 4 ? edges.ToArray() : null;
        }

        private bool SameFrontiers(LineSegment3d[] back, LineSegment3d[] front)
        {
            return back.All(first => front.Count(second => Match(first, second)) == 1) &&
                front.All(first => back.Count(second => Match(first, second)) == 1);

            bool Match(LineSegment3d first, LineSegment3d second) =>
                EndpointGap(first.Start, second.Start) <= _proofTolerance && EndpointGap(first.End, second.End) <= _proofTolerance ||
                EndpointGap(first.Start, second.End) <= _proofTolerance && EndpointGap(first.End, second.Start) <= _proofTolerance;
        }

        private Brep? Close(Brep open, LineSegment3d[] frontier, Point3d joint)
        {
            var cap = BrepPrimitives.CreatePlanarFaces(Array.ConvertAll(frontier, edge => (ICurve3d)edge), tolerance, cancellationToken);
            if (cap.Faces is not [{ Loops.Length: 1, Plane: not null }])
                return null;
            cancellationToken.ThrowIfCancellationRequested();
            var sewn = BrepStitcher.ClosePreparedOpenings([open, cap], tolerance, preserveSourceData: true);
            cancellationToken.ThrowIfCancellationRequested();
            if (!sewn.ProducesSolid || sewn.StitchedEdgeCount != frontier.Length || sewn.Body.GetMaterialCensus() != (1, 0))
                return null;
            if (CoverStationRoundoff(sewn.Body, joint) is not { } body)
                return null;
            return body.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward ? body : null;
        }

        private Brep? CoverStationRoundoff(Brep body, Point3d joint)
        {
            var validation = body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken);
            if (validation.IsValid)
                return body;

            // The retained station may become a sewn vertex with a tiny explicit zone. Only
            // that new station can receive the certified roundoff debit from its incident uses.
            var reach = Math.Min(_proofTolerance, CertifiedGeometry.Gamma(512) * Math.Max(1, joint.MaximumMagnitude));
            var station = Enumerable.Range(0, body._vertices.Length).Where(index =>
                EndpointGap(body._vertices[index].Point, joint) <= reach).ToArray();
            if (station.Length != 1 || validation.Findings.Any(finding => finding.Severity != BrepValidationSeverity.Warning &&
                    (finding.Kind != BrepValidationKind.ToleranceGap || finding.Entity != BrepTopologyEntity.Vertex || finding.Index != station[0])))
                return null;
            var covered = body.WithCoveredSweepSewingVertexRoundoff(_proofTolerance);
            cancellationToken.ThrowIfCancellationRequested();
            return ReferenceEquals(covered, body) ? null : covered;
        }

        private Point3d Project(Point3d point) => _axis switch
        {
            0 => point with { X = tool.Origin.X },
            1 => point with { Y = tool.Origin.Y },
            _ => point with { Z = tool.Origin.Z },
        };

        private double Distance(Point3d point) => point.OffsetFrom(tool.Origin).Dot(tool.Normal);

        private double Coordinate(Point3d point) => _axis == 0 ? point.X : _axis == 1 ? point.Y : point.Z;

        private double Coordinate(Vector3d direction) => _axis == 0 ? direction.X : _axis == 1 ? direction.Y : direction.Z;

        private static double EndpointGap(Point3d first, Point3d last) => first == last ? 0 : first.TryGetDistance(last, out var gap)
            ? Math.BitIncrement(gap.Value + gap.ErrorBound) : double.PositiveInfinity;

        private static bool HasPositiveWeights(BSplineSurface surface) => surface.Weights.IsEmpty ||
            surface.Weights.ToArray().All(weight => weight > 0);

        private sealed record ShoulderChord(BrepFaceId Face, BrepVertexId Endpoint, LineSegment3d Spatial, BSplineCurve Trim);

        private enum CutSide { Negative, Positive, Crossing }
    }
}
