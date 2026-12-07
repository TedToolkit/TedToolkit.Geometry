// Carries the shell copy roles through the axial selection in boolean/merge/p4.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed partial class ShellLineage
    {
        private readonly record struct AxialSliceCut(BrepFaceId Face, BrepFaceId OtherFace, BrepEdgeId Rim, BrepEdgeId OtherRim);
        private sealed record AxialSliceSources(AxialSliceCut LowerCut, AxialSliceCut UpperCut);

        public void ReadConicCells(CappedConic source)
        {
            _outer.ReadConic(source);
            _inner.ReadConic(source);
        }

        public void ReadAxialSlices(AxialBody outer, AxialBody inner)
        {
            var a = outer.Walls[0].Band;
            var b = inner.Walls[0].Band;
            _slices = new(new(outer.Upper.Face, inner.Lower.Face, a.FarRim.Edge, b.ContactRim.Edge),
                new(outer.Lower.Face, inner.Upper.Face, a.ContactRim.Edge, b.FarRim.Edge));
        }

        public void ReadAxialMeridians(Brep result, AxialBody outer, AxialBody inner, Point2d[] a, Point2d[] b,
            PlanarSegment[] segments, double epsilon, Func<Point3d, Point2d> project, CancellationToken cancellationToken)
        {
            var first = ReadSupports(outer, a);
            var second = ReadSupports(inner, b);
            var faces = new (bool Offset, int Source)[segments.Length][];
            var seamSources = new int[]?[segments.Length];
            for (var i = 0; i < faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                // A retained segment lies on an entire source support interval. Shared cap
                // segments inherit the outer cell, which contributes the remaining annulus.
                var segment = segments[i];
                var fromOuter = Array.FindIndex(first, candidate => Contains(candidate.Segment, segment));
                var fromInner = fromOuter < 0 ? Array.FindIndex(second, candidate => Contains(candidate.Segment, segment)) : -1;
                var candidate = fromOuter >= 0 ? first[fromOuter] : fromInner >= 0 ? second[fromInner] :
                    throw new InvalidOperationException("The shell meridian has no source segment.");
                faces[i] = CopyFace(candidate.Face, inner: fromOuter < 0);
                if (candidate.Seam is { } seam)
                    seamSources[i] = (fromOuter < 0 ? _inner : _outer).Edges![seam.Index];
            }
            Faces = faces;

            var edges = new int[result._edges.Length][];
            var outerBand = outer.Walls[0].Band;
            var innerBand = inner.Walls[0].Band;
            (Point2d End, int[] Sources)[] corners =
            [
                (a[2], _outer.Edges![outerBand.FarRim.Edge.Index]),
                (a[3], _outer.Edges[outerBand.ContactRim.Edge.Index]),
                (b[2], _inner.Edges![innerBand.FarRim.Edge.Index]),
                (b[3], _inner.Edges[innerBand.ContactRim.Edge.Index]),
            ];
            for (var i = 0; i < edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = result._edges[i];
                if (edge.StartVertex == edge.EndVertex)
                {
                    var point = project(result.GetVertex(edge.StartVertex!.Value).Point);
                    edges[i] = [..corners.Where(corner => PlanarSegment.LengthOf(PlanarSegment.Offset(point, corner.End)) <= epsilon)
                        .SelectMany(corner => corner.Sources).Distinct().Order()];
                }
                else
                {
                    var uses = result.GetRadialEdgeUses(new(i));
                    edges[i] = uses.Length == 2 && uses[0].Face == uses[1].Face ? seamSources[uses[0].Face.Index] ?? [] : [];
                }
            }
            Edges = edges;

            bool Contains(PlanarSegment candidate, PlanarSegment segment) =>
                candidate.Contains(segment.Start, epsilon) && candidate.Contains(segment.End, epsilon);

            static (PlanarSegment Segment, BrepFaceId Face, BrepEdgeId? Seam)[] ReadSupports(AxialBody source, Point2d[] vertices)
            {
                var wall = source.Walls[0];
                // ReadMeridian orders the upper cap, flank and lower cap after the axis segment.
                return [(new(vertices[1], vertices[2]), source.Upper.Face, null),
                    (new(vertices[2], vertices[3]), wall.Face, wall.Band.Seam),
                    (new(vertices[3], vertices[0]), source.Lower.Face, null)];
            }
        }
    }
}
