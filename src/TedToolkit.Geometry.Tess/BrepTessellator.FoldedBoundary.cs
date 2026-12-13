namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private static bool HasFixedBoundaryLimit(BrepFaceRefinementLimit limit) =>
            (limit.Reason & FaceRefinementLimitReason.FixedBoundary) != 0;

        private static bool HasFixedChordResidual(BrepFaceRefinementLimit limit) =>
            HasFixedBoundaryLimit(limit) && limit.IsWithinChordTolerance == false;

        private static bool HasFixedIntrinsicChordResidual(BrepFaceRefinementLimit limit) =>
            HasFixedBoundaryLimit(limit) && limit.IsWithinChordTolerance == true && limit.MaximumCriterionRatio > 1;

        private (Dictionary<int, SortedDictionary<double, AdaptiveEdgeSampling.EdgeSample>> Stations,
            ResidualBoundaryTrial? Residual)? StageSharedBoundarySplits(bool tryFolded, bool tryResidual)
        {
            var residuals = _faceLimits.Where(HasFixedChordResidual).Select(limit => limit.Face).ToHashSet();
            var intrinsic = tryResidual ? _faceLimits.Where(HasFixedIntrinsicChordResidual).Select(limit => limit.Face).ToHashSet() : [];
            var foldFaces = tryFolded ? _faceLimits.Where(HasFixedBoundaryLimit).Select(limit => limit.Face).ToHashSet() : [];
            var spans = ReadSharedBoundarySpans(tryFolded ? foldFaces : residuals.Concat(intrinsic).ToHashSet());
            if (spans.Count == 0)
                return null;

            var charts = new PeriodicFaceChart?[body.Faces.Length];
            var folded = new HashSet<PlanarTriangulation.Side>();
            var orientationFolds = new HashSet<PlanarTriangulation.Side>();
            var excessive = tryResidual ? new HashSet<PlanarTriangulation.Side>() : null;
            var excessiveIntrinsic = new HashSet<PlanarTriangulation.Side>();
            for (var i = 0; i < _triangles.Count; i++)
            {
                var triangle = _triangles[i];
                var uv = _triangleParameters![i];
                ReadSide(triangle.A, triangle.B, triangle.C, uv.A, uv.B, uv.C, triangle.Face);
                ReadSide(triangle.B, triangle.C, triangle.A, uv.B, uv.C, uv.A, triangle.Face);
                ReadSide(triangle.C, triangle.A, triangle.B, uv.C, uv.A, uv.B, triangle.Face);
            }

            var requests = folded.Where(HasBothOwners).Select(side => new EdgeSplit(spans[side].Span, .5)).ToArray();
            if (requests.Length > 0)
                return TryStage(requests) is { } foldStations ? (foldStations, null) : null;

            // A short chord can still support an inverted triangle. Use one proved
            // station and require an orientation certificate on both owners after replay.
            if (orientationFolds.Where(HasBothOwners).Take(2).ToArray() is [var fold] &&
                StageSingle(fold, _ => true, isFold: true) is { } foldedTrial)
                return foldedTrial;
            if (excessive is null)
                return null;
            return excessive.Where(HasBothOwners).Take(2).ToArray() switch
            {
                [var residual] => StageSingle(residual, HasFixedChordResidual),
                [] when excessiveIntrinsic.Where(HasBothOwners).Take(2).ToArray() is [var lifted] =>
                    StageSingle(lifted, HasFixedIntrinsicChordResidual),
                _ => null,
            };

            (Dictionary<int, SortedDictionary<double, AdaptiveEdgeSampling.EdgeSample>> Stations,
                ResidualBoundaryTrial? Residual)? StageSingle(PlanarTriangulation.Side side,
                    Func<BrepFaceRefinementLimit, bool> isRepairedLimit, bool isFold = false)
            {
                var span = spans[side];
                if (TryStage([new(span.Span, .5)]) is not { } stations)
                    return null;
                var fractions = Array.ConvertAll(_edges, edge => edge.Fractions);
                var changed = fractions[span.Span.Edge]!;
                var middle = double.Lerp(changed[span.Span.Start], changed[span.Span.Start + 1], .5);
                var remaining = _faceLimits.Where(limit => !span.Owns(limit.Face) || !isRepairedLimit(limit)).ToArray();
                return (stations, new(span, middle, fractions, _samplingLimits.ToArray(), _shapingLimits.ToArray(), remaining, isFold));
            }

            bool HasBothOwners(PlanarTriangulation.Side side) => spans[side] is { Uses: 2, Faces: 3 };

            Dictionary<int, SortedDictionary<double, AdaptiveEdgeSampling.EdgeSample>>? TryStage(EdgeSplit[] splits)
            {
                if (!HasCompleteTriangleIncidence())
                    return null;
                // Preserve every earlier station. Optional additions evaluate the authored spatial edge.
                var staged = new Dictionary<int, SortedDictionary<double, AdaptiveEdgeSampling.EdgeSample>>(_splitSamples);
                foreach (var edge in splits.Select(split => split.Span.Edge).Distinct())
                    if (staged.TryGetValue(edge, out var existing))
                        staged[edge] = new(existing);
                return AddSplitSamples(splits, exact: false, staged) ? staged : null;
            }

            void ReadSide(int a, int b, int c, Point2d uvA, Point2d uvB, Point2d uvC, int face)
            {
                var side = PlanarTriangulation.Side.Of(a, b);
                if (!spans.TryGetValue(side, out var span) || span.Span.Edge < 0)
                    return;
                var owner = face == span.FirstFace ? 1 : face == span.SecondFace ? 2 : 4;
                spans[side] = span with { Uses = span.Uses + 1, Faces = span.Faces | owner };
                var readFold = tryFolded && foldFaces.Contains(face) && !folded.Contains(side);
                var readResidual = residuals.Contains(face) && (tryResidual || readFold);
                var readIntrinsic = intrinsic.Contains(face);
                if (owner == 4 || !readFold && !readResidual && !readIntrinsic)
                    return;
                var entity = body.GetFace(new(face));
                if (entity.Plane is not null)
                    return;
                var surface = entity.Surface;
                var chart = charts[face] ?? PeriodicFaceChart.FromSurface(surface);
                charts[face] = chart;
                var domain = surface.ActiveSurfaceBounds;
                var heldA = new RoundedVector3d(Position(a));
                var heldB = new RoundedVector3d(Position(b));
                var exceedsChord = false;
                if (readResidual || readIntrinsic)
                {
                    var midpoint = chart.Wrap(Lerp(uvA, uvB, .5), domain);
                    if (domain.Contains(midpoint) && surface.TryGetPointBounds(midpoint, out var lift))
                    {
                        exceedsChord = readResidual &&
                            (ReadBounds(lift) - (heldA + heldB) * .5).ScaledLength().Low > options!.ChordTolerance;
                        if (exceedsChord)
                            excessive?.Add(side);

                        // A report can retain an intrinsic chart residual even when the held facet's
                        // normal departure fits. Reproduce the chord of the two surface-lifted endpoints.
                        var first = chart.Wrap(uvA, domain);
                        var last = chart.Wrap(uvB, domain);
                        if (readIntrinsic && domain.Contains(first) && domain.Contains(last) &&
                            surface.TryGetPointBounds(first, out var liftFirst) && surface.TryGetPointBounds(last, out var liftLast) &&
                            (ReadBounds(lift) - (ReadBounds(liftFirst) + ReadBounds(liftLast)) * .5).ScaledLength().Low >
                                options!.ChordTolerance)
                            excessiveIntrinsic.Add(side);
                    }
                }
                if (!readFold)
                    return;

                var center = chart.Wrap(new(uvA.X / 3 + uvB.X / 3 + uvC.X / 3, uvA.Y / 3 + uvB.Y / 3 + uvC.Y / 3), domain);
                var origin = new RoundedVector3d(new Point3d(uvA.X, uvA.Y, 0));
                var directionB = new RoundedVector3d(new Point3d(uvB.X, uvB.Y, 0)) - origin;
                var directionC = new RoundedVector3d(new Point3d(uvC.X, uvC.Y, 0)) - origin;
                var chartArea = directionB.Cross(directionC).Z;
                var reversed = chartArea.High < 0;
                if (!(reversed || chartArea.Low > 0) || !domain.Contains(center) ||
                    !surface.TryGetCertifiedNormal(center, out var normal, reversed) ||
                    !IsOpposed(heldA, heldB, new RoundedVector3d(Position(c)), normal))
                    return;

                // A fold on this chart persists even when its corners use the surface lifts.
                var siteA = chart.Wrap(uvA, domain);
                var siteB = chart.Wrap(uvB, domain);
                var siteC = chart.Wrap(uvC, domain);
                if (domain.Contains(siteA) && domain.Contains(siteB) && domain.Contains(siteC) &&
                    surface.TryGetPointBounds(siteA, out var liftA) && surface.TryGetPointBounds(siteB, out var liftB) &&
                    surface.TryGetPointBounds(siteC, out var liftC) &&
                    IsOpposed(ReadBounds(liftA), ReadBounds(liftB), ReadBounds(liftC), normal))
                    (exceedsChord ? folded : orientationFolds).Add(side);
            }
        }

        private bool AcceptResidualBoundaryTrial(ResidualBoundaryTrial trial, int[] orientations)
        {
            // A budget or accuracy report on another face must not be hidden by this retry.
            var limitReports = trial.IsFold ? _faceLimits.Where(limit => !trial.Span.Owns(limit.Face)) : _faceLimits;
            if (!limitReports.SequenceEqual(trial.RemainingFaceLimits) ||
                !_samplingLimits.SequenceEqual(trial.EdgeLimits) || !_shapingLimits.SequenceEqual(trial.ShapingLimits))
                return false;

            var span = trial.Span.Span;
            for (var edge = 0; edge < _edges.Length; edge++)
            {
                var before = trial.Fractions[edge].AsSpan();
                var after = _edges[edge].Fractions.AsSpan();
                if (edge == span.Edge)
                {
                    var insert = span.Start + 1;
                    if (after.Length != before.Length + 1 || after[insert] != trial.Middle ||
                        !after[..insert].SequenceEqual(before[..insert]) || !after[(insert + 1)..].SequenceEqual(before[insert..]))
                        return false;
                }
                else if (!after.SequenceEqual(before))
                    return false;
            }

            var edgeNodes = _edges[span.Edge].Vertices;
            var left = PlanarTriangulation.Side.Of(edgeNodes[span.Start], edgeNodes[span.Start + 1]);
            var right = PlanarTriangulation.Side.Of(edgeNodes[span.Start + 1], edgeNodes[span.Start + 2]);
            var leftOwners = 0;
            var rightOwners = 0;
            var triangles = new List<MeshTriangle>();
            var parameters = new List<TriangleParameters>();
            for (var i = 0; i < _triangles.Count; i++)
            {
                var triangle = _triangles[i];
                if (!trial.Span.Owns(triangle.Face))
                    continue;
                var owner = triangle.Face == trial.Span.FirstFace ? 1 : 2;
                ReadOwner(triangle.A, triangle.B, owner);
                ReadOwner(triangle.B, triangle.C, owner);
                ReadOwner(triangle.C, triangle.A, owner);
                triangles.Add(triangle);
                parameters.Add(_triangleParameters![i]);
            }
            if (leftOwners != 3 || rightOwners != 3)
                return false;

            var mesh = EvaluateCornerNormals(body, new([.. _vertices], [.. triangles], []), orientations,
                parameters, options!.ChordTolerance);
            if (!mesh.PoleNormalFallbacks.IsEmpty)
                return false;
            for (var i = 0; i < triangles.Count; i++)
            {
                if (mesh.CornerNormals[i] is not { A: { } a, B: { } b, C: { } c })
                    return false;
                var triangle = triangles[i];
                var origin = new RoundedVector3d(Position(triangle.A));
                var first = new RoundedVector3d(Position(triangle.B)) - origin;
                var second = new RoundedVector3d(Position(triangle.C)) - origin;
                var normal = new RoundedVector3d(a) + new RoundedVector3d(b) + new RoundedVector3d(c);
                if (!(first.Cross(second).Dot(normal).Low > 0))
                    return false;
            }
            return true;

            void ReadOwner(int a, int b, int owner)
            {
                var key = PlanarTriangulation.Side.Of(a, b);
                if (key == left)
                    leftOwners |= owner;
                else if (key == right)
                    rightOwners |= owner;
            }
        }

        private bool HasCompleteTriangleIncidence()
        {
            var covered = new bool[body.Faces.Length];
            var sides = new Dictionary<PlanarTriangulation.Side, int>();
            foreach (var triangle in _triangles)
            {
                if (!Add(triangle.A, triangle.B) || !Add(triangle.B, triangle.C) || !Add(triangle.C, triangle.A))
                    return false;
                covered[triangle.Face] = true;
            }
            return covered.All(present => present) && sides.Values.All(sense => sense == 3);

            bool Add(int a, int b)
            {
                if (a == b)
                    return false;
                var side = PlanarTriangulation.Side.Of(a, b);
                var sense = a < b ? 1 : 2;
                var previous = sides.GetValueOrDefault(side);
                if ((previous & sense) != 0)
                    return false;
                sides[side] = previous | sense;
                return true;
            }
        }

        private Dictionary<PlanarTriangulation.Side, SharedBoundarySpan> ReadSharedBoundarySpans(HashSet<int> faces)
        {
            var spans = new Dictionary<PlanarTriangulation.Side, SharedBoundarySpan>();
            for (var edge = 0; edge < _edges.Length; edge++)
            {
                var sampled = _edges[edge];
                if (sampled.Vertices.IsDefaultOrEmpty || sampled.Fractions is null ||
                    body.GetRadialEdgeUses(new(edge)) is not [var first, var second] || first.Face == second.Face ||
                    !(faces.Contains(first.Face.Index) || faces.Contains(second.Face.Index)))
                    continue;

                var vertices = sampled.Vertices.AsSpan();
                for (var i = 1; i < vertices.Length; i++)
                {
                    var side = PlanarTriangulation.Side.Of(vertices[i - 1], vertices[i]);
                    if (!spans.TryAdd(side, new(new(edge, i - 1), first.Face.Index, second.Face.Index, 0, 0)))
                        spans[side] = new(new(-1, -1), -1, -1, 0, 0);
                }
            }
            return spans;
        }

        private static RoundedVector3d ReadBounds(Bounds3d bounds) => new(new(bounds.Min.X, bounds.Max.X),
            new(bounds.Min.Y, bounds.Max.Y), new(bounds.Min.Z, bounds.Max.Z));

        private static bool IsOpposed(RoundedVector3d a, RoundedVector3d b, RoundedVector3d c, CertifiedSurfaceNormal normal)
        {
            var cross = (b - a).Cross(c - a);
            var signed = cross.Dot(new RoundedVector3d(normal.Direction));
            return signed.TightAdd(cross.ScaledLength().TightMultiply(normal.ErrorBound)).High < 0;
        }

        private readonly record struct SharedBoundarySpan(EdgeSpan Span, int FirstFace, int SecondFace, int Uses, int Faces)
        {
            internal bool Owns(int face) => face == FirstFace || face == SecondFace;
        }

        private sealed record ResidualBoundaryTrial(SharedBoundarySpan Span, double Middle, double[]?[] Fractions,
            BrepEdgeSamplingLimit[] EdgeLimits, BrepFaceShapingLimit[] ShapingLimits, BrepFaceRefinementLimit[] RemainingFaceLimits, bool IsFold);
    }
}
