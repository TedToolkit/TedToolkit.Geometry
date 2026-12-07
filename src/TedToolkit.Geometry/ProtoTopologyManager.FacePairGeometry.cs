namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    // Query the classified geometry before snapping stations or inserting working topology.
    internal static void CollectFacePairGeometry(Brep first, BrepFaceId firstFace, Brep second, BrepFaceId secondFace,
        double tolerance, List<BrepBoundaryCurve> curves, List<BrepFacePairPoint> points, CancellationToken cancellationToken)
    {
        // Coincident faces supply their authored edge directions for the spatial query's directed duplicate rule.
        var pair = PrepareFacePair((first, firstFace), (second, secondFace), tolerance, cancellationToken, useAuthoredEdgeTraversal: true);
        var pairPoints = new List<BrepFacePairPoint>();
        var sectionEnds = new List<Point3d>();
        foreach (var (section, coincident) in pair.Sections)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var used = new HashSet<FaceIntersectionStation>();
            foreach (var piece in section.Pieces)
            {
                used.Add(piece.Start);
                used.Add(piece.End);
                sectionEnds.Add(section.Contacts[piece.Start].Guide);
                sectionEnds.Add(section.Contacts[piece.End].Guide);
                curves.Add(new(firstFace, secondFace, section.Curve, piece.Interval, section.FirstTrim, section.SecondTrim, coincident));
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
}
