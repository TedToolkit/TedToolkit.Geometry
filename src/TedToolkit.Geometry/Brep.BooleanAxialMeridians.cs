// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Applies the material-region selection in boolean/merge/p4.rs to complete coaxial surfaces.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static Brep? TryCombineAxialMeridians(AxialBody first, AxialBody second, BrepBooleanOperation operation,
        double tolerance, CancellationToken cancellationToken, ShellLineage? lineage = null)
    {
        var axis = first.Axis;
        var firstSection = first.Walls[0].Section(first.Interval, first.Interval.Min);
        if (!Radial(firstSection.Evaluate(firstSection.DomainStart)).TryNormalizeDirection(out var phase) ||
            ReadMeridian(first) is not { } a || ReadMeridian(second) is not { } b)
            return null;
        var bounds = Bounds2d.Empty;
        foreach (var point in a.Concat(b))
            bounds = bounds.Include(point);
        var margin = Math.Max(1, Math.Max(bounds.Width, bounds.Height));
        var epsilon = margin * 1e-12;
        var outer = Rectangle(bounds.Min.X - margin, bounds.Min.Y - margin, bounds.Max.X + margin, bounds.Max.Y + margin);
        if (outer.Any(point => !double.IsFinite(point.X) || !double.IsFinite(point.Y)))
            return null;
        var arrangement = new PlanarArrangement([outer], [.. PlanarArrangement.Segments([a, b])], epsilon);
        var borders = new HashSet<(Point2d Start, Point2d End)>();
        var identicalA = true;
        var identicalB = true;
        foreach (var cell in arrangement.Build())
        {
            cancellationToken.ThrowIfCancellationRequested();
            var insideA = PlanarArrangement.Contains(cell.Interior, [a], epsilon, includeBoundary: false);
            var insideB = PlanarArrangement.Contains(cell.Interior, [b], epsilon, includeBoundary: false);
            var keep = operation switch
            {
                BrepBooleanOperation.Union => insideA || insideB,
                BrepBooleanOperation.Intersection => insideA && insideB,
                BrepBooleanOperation.Difference => insideA && !insideB,
                _ => throw new ArgumentOutOfRangeException(nameof(operation)),
            };
            identicalA &= keep == insideA;
            identicalB &= keep == insideB;
            if (!keep)
                continue;
            foreach (var edge in PlanarArrangement.Segments(cell.Loops))
                if (!borders.Remove((edge.End, edge.Start)) && !borders.Add((edge.Start, edge.End)))
                    return null;
        }
        if (borders.Count == 0)
            return CreateEmptyBody(tolerance);
        if (identicalA)
            return first.Body;
        if (identicalB)
            return second.Body;

        var outgoing = new Dictionary<Point2d, Point2d>();
        foreach (var (start, end) in borders)
            if (!outgoing.TryAdd(start, end))
                return null;
        var meridians = new List<PlanarSegment>();
        while (outgoing.Count > 0)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var start = outgoing.Keys.First();
            var point = start;
            var ring = new List<Point2d>();
            do
            {
                ring.Add(point);
                if (!outgoing.Remove(point, out point))
                    return null;
            } while (point != start);
            if (SimplifyMeridian(ring, epsilon) is not { } loop)
                return null;
            meridians.AddRange(PlanarArrangement.Segments([loop]));
        }

        // Each retained meridian segment generates exactly one trimmed face or degenerates onto the axis.
        var profile = meridians.Select(edge => new LineSegment3d(Lift(edge.Start), Lift(edge.End)).ToBSplineCurve()).ToArray();
        var swept = BrepPrimitives.CreateRotationalSweep(profile, axis.Origin, axis.ZAxis, 360, tolerance: epsilon);
        meridians.RemoveAll(edge => edge.Start.Y <= epsilon && edge.End.Y <= epsilon);
        if (swept._faces.Length != meridians.Count)
            return null;
        var exterior = new BrepFaceUse[swept._faces.Length];
        var faces = swept._faces.ToArray();
        var mapped = new bool[meridians.Count];
        var faceSegments = lineage is null ? null : new PlanarSegment[faces.Length];
        for (var i = 0; i < faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = new BrepFaceId(i);
            if (!swept.TryGetFaceInteriorPoint(face, out var sample) ||
                !faces[i].Surface.TryEvaluateNormal(sample.SurfaceParameters.X, sample.SurfaceParameters.Y, out var normal))
                return null;
            var radial = Radial(sample.Point);
            if (!radial.TryNormalizeDirection(out var direction))
                return null;
            Point2d location = new(Height(sample.Point), radial.Length);
            var index = meridians.FindIndex(edge => edge.Contains(location, 8 * epsilon));
            if (index < 0 || mapped[index])
                return null;
            mapped[index] = true;
            if (faceSegments is not null)
                faceSegments[i] = meridians[index];
            var tangent = meridians[index].Direction;
            var outward = axis.ZAxis.Scale(tangent.Y).Add(direction.Scale(-tangent.X));
            var reversed = normal.Dot(outward) < 0;
            exterior[i] = new(face, reversed);
            faces[i] = faces[i].WithLoops(faces[i].Loops.ToArray(), firstSideIsReversed: reversed);
        }
        var edges = swept._edges.ToArray();
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = edges[i];
            var start = edge.Curve.Evaluate(edge.Interval.Min, SplineKnotSide.Right);
            var end = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            var gap = Math.Max(start.OffsetFrom(swept.GetVertex(edge.StartVertex!.Value).Point).Length,
                end.OffsetFrom(swept.GetVertex(edge.EndVertex!.Value).Point).Length);
            if (!(gap <= tolerance))
                return null;
            // The orbit and the seam can round to different endpoints. Use the body zone for an edge
            // that needs an explicit tolerance, so the same zone also applies to its face support.
            if (gap > edge.Tolerance)
                edges[i] = edge with { Tolerance = tolerance };
        }
        var boundary = new Brep(swept._vertices, edges, swept._loops, faces,
            [new(new(0), exterior)], [new(true, [new(0)])], tolerance);
        var solid = BrepStitcher.AssembleSelectedBoundary(boundary, cancellationToken);
        if (!solid.IsManifoldSolid || solid.CheckTopology(cancellationToken).Length != 0)
            throw new InvalidOperationException("The revolved meridian did not assemble into a valid manifold body.");
        if (lineage is not null)
            lineage.ReadAxialMeridians(solid, first, second, a, b, faceSegments!, 8 * epsilon,
                point => new(Height(point), Radial(point).Length), cancellationToken);
        return solid;

        double Height(Point3d point) => point.OffsetFrom(axis.Origin).Dot(axis.ZAxis);
        Vector3d Radial(Point3d point) => point.OffsetFrom(axis.Origin).Subtract(axis.ZAxis.Scale(Height(point)));
        Point3d Lift(Point2d point) => axis.Origin.Along(axis.ZAxis, point.X).Along(phase, point.Y);

        Point2d[]? ReadMeridian(AxialBody source)
        {
            var interval = source.Interval;
            var radii = new double[2, 2];
            for (var i = 0; i < source.Walls.Length; i++)
                for (var row = 0; row < 2; row++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var curve = source.Walls[i].Section(interval, interval.Evaluate(row));
                    var radial = Radial(curve.Evaluate(curve.DomainStart));
                    if (!radial.TryNormalizeDirection(out var direction) || direction.Dot(phase) <= 0 ||
                        direction.Cross(phase).Length > 1e-12)
                        return null;
                    radii[i, row] = radial.Length;
                }
            if (!(radii[0, 0] - radii[1, 0] > tolerance && radii[0, 1] - radii[1, 1] > tolerance))
                return null;
            return [new(interval.Min, radii[1, 0]), new(interval.Max, radii[1, 1]),
                new(interval.Max, radii[0, 1]), new(interval.Min, radii[0, 0])];
        }

        static Point2d[] Rectangle(double x0, double y0, double x1, double y1) =>
            [new(x0, y0), new(x1, y0), new(x1, y1), new(x0, y1)];
    }

    private static Point2d[]? SimplifyMeridian(List<Point2d> ring, double epsilon)
    {
        var i = 0;
        while (i < ring.Count && ring.Count >= 3)
        {
            var a = ring[(i + ring.Count - 1) % ring.Count];
            var b = ring[i];
            var c = ring[(i + 1) % ring.Count];
            var prior = PlanarSegment.Offset(b, a);
            var next = PlanarSegment.Offset(c, b);
            if (PlanarSegment.Dot(prior, next) > 0 && new PlanarSegment(a, c).Contains(b, epsilon))
            {
                ring.RemoveAt(i);
                i = Math.Max(0, i - 1);
            }
            else
                i++;
        }
        return ring.Count >= 3 ? ring.ToArray() : null;
    }
}
