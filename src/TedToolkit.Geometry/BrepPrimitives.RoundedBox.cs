// Uses the edge and ball corner constructions in SolidCore's blend/fillet_solver/p2.rs and blend/blend_corner/ball.rs. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Creates a closed rectangular solid with the same rolling-ball radius on all twelve edges.</summary>
    /// <param name="frame">The minimum corner and orthonormal axes of the unrounded box.</param>
    /// <param name="length">The full extent along X.</param>
    /// <param name="width">The full extent along Y.</param>
    /// <param name="height">The full extent along Z.</param>
    /// <param name="radius">The round radius, greater than 1e-12 and leaving more than 1e-12 along each inset span.</param>
    /// <returns>A manifold solid with planar sides, cylindrical edge rounds, and eight spherical corners.</returns>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An extent or radius is nonfinite or outside the supported range.</exception>
    /// <exception cref="ArithmeticException">The patches cannot be represented at the available coordinate precision.</exception>
    public static Brep CreateRoundedBox(Frame3d frame, double length, double width, double height, double radius)
    {
        ValidateFrame(frame);
        RequireSolidDimension(length, nameof(length));
        RequireSolidDimension(width, nameof(width));
        RequireSolidDimension(height, nameof(height));
        var diameter = 2 * radius;
        double[] spans = [length - diameter, width - diameter, height - diameter];
        if (!(radius > SolidEffectiveZero && spans[0] > SolidEffectiveZero &&
            spans[1] > SolidEffectiveZero && spans[2] > SolidEffectiveZero))
            throw new ArgumentOutOfRangeException(nameof(radius));

        Vector3d[] axes = [new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)];
        var boundary = new SolidBoundary();
        var centers = new Point3d[8];
        var contacts = new BrepVertexId[8, 3];
        var sections = new BrepEdgeId[8, 3];
        for (var corner = 0; corner < centers.Length; corner++)
        {
            var center = new Point3d(
                (corner & 1) == 0 ? radius : length - radius,
                (corner & 2) == 0 ? radius : width - radius,
                (corner & 4) == 0 ? radius : height - radius);
            centers[corner] = center;
            var x = (corner & 1) == 0 ? axes[0].Scale(-1) : axes[0];
            var y = (corner & 2) == 0 ? axes[1].Scale(-1) : axes[1];
            var z = (corner & 4) == 0 ? axes[2].Scale(-1) : axes[2];
            if (!center.IsFinite || !BSplineSurface.TryCreateSphericalTriangle(center, radius, z, x, y, out var patch))
                throw new ArithmeticException("A box corner cannot be represented as a spherical patch.");
            if (!TryReadSphericalTriangleOrientation(patch, center, out var inward))
                throw new ArithmeticException("A box corner is degenerate at the available precision.");

            contacts[corner, 0] = boundary.AddVertex(center.Along(x, radius));
            contacts[corner, 1] = boundary.AddVertex(center.Along(y, radius));
            contacts[corner, 2] = boundary.AddVertex(center.Along(z, radius));
            var start = inward ? 1 : 0;
            var end = 1 - start;
            var edges = AddSphericalTriangleFace(boundary, inward ? patch.ReverseU() : patch, new BallPatchLabel(center, radius),
                contacts[corner, 2], contacts[corner, start], contacts[corner, end], poleAtEnd: false);
            // Each section is indexed by the extrusion axis, perpendicular to its two contact directions.
            sections[corner, end] = edges.First;
            sections[corner, start] = edges.Last;
            sections[corner, 2] = edges.Opposite;
        }

        for (var axis = 0; axis < 3; axis++)
        {
            for (var low = 0; low < centers.Length; low++)
            {
                var high = low | (1 << axis);
                if (high != low)
                    AddEdgeRound(axis, low, high);
            }
            AddSide(axis, upper: false);
            AddSide(axis, upper: true);
        }
        // Assemble shared round and corner boundaries in one frame, then place the complete solid.
        var box = boundary.Build();
        if (frame == Frame3d.Identity)
            return box;
        var placed = box.Transform(Transform3d.FromFrame(frame));
        var placedContacts = new HashSet<Point3d>();
        foreach (var vertex in placed.Vertices)
            if (!vertex.Point.IsFinite || !placedContacts.Add(vertex.Point))
                throw new ArithmeticException("A solid corner is nonfinite or collapses at the available coordinate precision.");
        return placed;

        void AddEdgeRound(int axis, int low, int high)
        {
            var bottom = sections[low, axis];
            var top = sections[high, axis];
            var profile = boundary.GetSplineEdge(bottom);
            var direction = axes[axis];
            var (point, tangent) = profile.EvaluateWithDerivative(.5);
            if (!tangent.TryNormalizeDirection(out var unitTangent) || !point.OffsetFrom(centers[low]).TryNormalizeDirection(out var radialAtMid))
                throw new ArithmeticException("The edge round is degenerate at the available precision.");
            var reverse = unitTangent.Cross(direction).Dot(radialAtMid) < 0;
            var a = reverse ? boundary.End(bottom) : boundary.Start(bottom);
            var b = reverse ? boundary.Start(bottom) : boundary.End(bottom);
            var nextAxis = (axis + 1) % 3;
            var otherAxis = (axis + 2) % 3;
            var startAxis = a == contacts[low, nextAxis] ? nextAxis : otherAxis;
            var endAxis = startAxis == nextAxis ? otherAxis : nextAxis;
            var c = contacts[high, endAxis];
            var d = contacts[high, startAxis];
            var span = spans[axis];
            // The corner charts use the same pole convention at the two ends. Extruding a corner's own section
            // keeps both boundary lifts in that section parameter, up to reversal on the opposite end.
            var surface = BSplineSurface.CreateParameterizedExtrusion(reverse ? profile.Reverse() : profile, direction, new(0, span));
            var radial = boundary.GetPoint(a).OffsetFrom(centers[low]);
            if (!Frame3d.TryCreateFromStep(centers[low], direction, radial, out var cylinderFrame))
                throw new ArithmeticException("The edge round cannot be placed at the available precision.");

            Point3d uvA = new(0, 0, 0), uvB = new(1, 0, 0), uvC = new(1, span, 0), uvD = new(0, span, 0);
            boundary.AddLabeledFace(surface, new CylinderFaceLabel(cylinderFrame, radius),
                [SectionUse(bottom, a, uvA, uvB), boundary.LineUse(b, c, uvB, uvC),
                 SectionUse(top, c, uvC, uvD), boundary.LineUse(d, a, uvD, uvA)]);
        }

        BrepEdgeUse SectionUse(BrepEdgeId id, BrepVertexId start, Point3d uvStart, Point3d uvEnd) =>
            boundary.Start(id) == start ? new(id, false, new LineSegment3d(uvStart, uvEnd))
                : new(id, true, new LineSegment3d(uvEnd, uvStart));

        void AddSide(int axis, bool upper)
        {
            var u = (axis + (upper ? 1 : 2)) % 3;
            var v = (axis + (upper ? 2 : 1)) % 3;
            var at = upper ? 1 << axis : 0;
            var alongU = at | (1 << u);
            var alongV = at | (1 << v);
            boundary.AddRectangle(axes[u], axes[v], new(0, 0, spans[u], spans[v]),
                contacts[at, axis], contacts[alongU, axis], contacts[alongU | alongV, axis], contacts[alongV, axis]);
        }
    }
}
