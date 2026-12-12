namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    // Query the classified geometry before snapping stations or inserting working topology.
    internal static void CollectFacePairGeometry(Brep first, BrepFaceId firstFace, Brep second, BrepFaceId secondFace,
        double tolerance, List<BrepBoundaryCurve> curves, List<BrepFacePairPoint> points, CancellationToken cancellationToken,
        bool preferAuthoredCoincidentBoundaries = false)
    {
        var a = (first, firstFace);
        var b = (second, secondFace);
        var pair = preferAuthoredCoincidentBoundaries ? null : TryPrepareSameCylinderBoundarySections(a, b, tolerance, cancellationToken);
        // Coincident faces supply their authored edge directions for the spatial query's directed duplicate rule.
        pair ??= PrepareFacePair(a, b, tolerance, cancellationToken, useAuthoredEdgeTraversal: true);
        var pairPoints = new List<BrepFacePairPoint>();
        var sectionEnds = new List<Point3d>();
        foreach (var (section, coincident) in pair.Sections)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var used = new HashSet<FaceIntersectionStation>();
            var start = 0;
            for (var i = 0; i < section.Pieces.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var piece = section.Pieces[i];
                used.Add(piece.Start);
                used.Add(piece.End);
                sectionEnds.Add(section.Contacts[piece.Start].Guide);
                sectionEnds.Add(section.Contacts[piece.End].Guide);
                if (coincident && (first != second || firstFace != secondFace) && i + 1 < section.Pieces.Count &&
                    IsRedundantBoundaryKnot(section, piece, section.Pieces[i + 1]))
                    continue;
                var interval = new ParameterInterval(section.Pieces[start].Interval.Min, piece.Interval.Max);
                curves.Add(new(firstFace, secondFace, section.Curve, interval, section.FirstTrim, section.SecondTrim, coincident));
                start = i + 1;
            }
            foreach (var (station, contact) in section.Contacts)
                if (!used.Contains(station))
                    AddPoint(contact.Sources);
        }
        foreach (var contact in pair.Points)
            AddPoint(contact);
        points.AddRange(pairPoints.Where(point => !sectionEnds.Any(end => end.OffsetFrom(point.Point).Length <= tolerance)));

        void AddPoint(ProtoEdgeSources contact)
        {
            var firstWitness = contact.First.Witness;
            var secondWitness = contact.Second.Witness;
            if (firstWitness.SurfaceParameters is not { } u || secondWitness.SurfaceParameters is not { } v)
                throw new InvalidOperationException("A classified face intersection lacks paired surface parameters.");
            var point = firstWitness.Point.Midpoint(secondWitness.Point);
            if (!pairPoints.Any(candidate => candidate.Point.OffsetFrom(point).Length <= tolerance))
                pairPoints.Add(new(firstFace, secondFace, point, u, v));
        }
    }

    // The native coincident-face classifier intersects the spatial edge against vertices and
    // spatial edges. A knot inserted only into a linear UV trim is invisible to that operation.
    private static bool IsRedundantBoundaryKnot(PreparedFaceIntersection section, PreparedFaceEdge before, PreparedFaceEdge after)
    {
        if (before.End != after.Start || section.Curve is not BSplineCurve guide ||
            guide.Knots.BinarySearch(before.End.Parameter) >= 0)
            return false;
        var join = section.Contacts[before.End].Sources;
        var a = before.Sources.First;
        var b = before.Sources.Second;
        if (!a.HasSameEntity(join.First) || !a.HasSameEntity(after.Sources.First) ||
            !b.HasSameEntity(join.Second) || !b.HasSameEntity(after.Sources.Second) ||
            join.First.RunsAlongSeam || join.Second.RunsAlongSeam)
            return false;
        return a.IsOnFace && IsRegularOnEdge(b, section.SecondTrim) ||
               b.IsOnFace && IsRegularOnEdge(a, section.FirstTrim);

        bool IsRegularOnEdge(ProtoBoundaryContact source, ICurve2d trace)
        {
            if (source.Witness.Vertex.HasValue || source.Witness.Edge is not { } id || source.Witness.Face is not { } face ||
                source.Body.IsFaceOnBothSidesOfEdge(face, id))
                return false;
            var edge = source.Body.GetEdge(id);
            if (edge.StartVertex is null || edge.EndVertex is null || edge.StartVertex == edge.EndVertex ||
                !edge.Interval.HasSameBounds(guide.DomainStart, guide.DomainEnd) || edge.Curve is not BSplineCurve spatial)
                return false;
            var t = before.End.Parameter;
            var edgeParameter = edge.RayTraversalIsReversed ? edge.Interval.Max - (t - edge.Interval.Min) : t;
            if (spatial.Knots.BinarySearch(edgeParameter) >= 0)
                return false;
            var knots = trace switch
            {
                BSplineCurve2d { Degree: 1 } spline => spline.Knots,
                HomogeneousBSplineCurve2d { Degree: 1 } rational => rational.Knots,
                _ => ReadOnlySpan<double>.Empty
            };
            var i = knots.BinarySearch(t);
            if (i < 2 || i >= knots.Length - 2 || knots[i - 1] == t || knots[i + 1] == t)
                return false;
            // For a degree-one spline the controls sit at the inner knots. Compare the
            // two slopes in (parameter,u,v) exactly, including their parameter speeds.
            Point3d p, q, r;
            if (trace is HomogeneousBSplineCurve2d h)
            {
                var controls = h.ControlPoints;
                var weight = controls[i - 1].Weight;
                if (!(weight > 0) || controls[i - 2].Weight != weight || controls[i].Weight != weight)
                    return false;
                // One positive weight scales both slopes equally, so compare their numerators.
                p = new(knots[i - 1], controls[i - 2].Numerator.X, controls[i - 2].Numerator.Y);
                q = new(t, controls[i - 1].Numerator.X, controls[i - 1].Numerator.Y);
                r = new(knots[i + 1], controls[i].Numerator.X, controls[i].Numerator.Y);
            }
            else
            {
                var controls = ((BSplineCurve2d)trace).ControlPoints;
                p = new(knots[i - 1], controls[i - 2].X, controls[i - 2].Y);
                q = new(t, controls[i - 1].X, controls[i - 1].Y);
                r = new(knots[i + 1], controls[i].X, controls[i].Y);
            }
            return ExactOffset(q, p, out var left) && ExactOffset(r, q, out var right) &&
                FloatingPointExpansion.TryCross(left, right, out var cross) &&
                cross.X.All(x => x == 0) && cross.Y.All(y => y == 0) && cross.Z.All(z => z == 0);
        }

        static bool ExactOffset(Point3d a, Point3d b, out Vector3d difference)
        {
            var x = FloatingPointExpansion.AddWithResidual(a.X, -b.X);
            var y = FloatingPointExpansion.AddWithResidual(a.Y, -b.Y);
            var z = FloatingPointExpansion.AddWithResidual(a.Z, -b.Z);
            difference = new(x.Sum, y.Sum, z.Sum);
            return x.Residual == 0 && y.Residual == 0 && z.Residual == 0;
        }
    }
}
