// Adapts the rolling-ball touch circle in SolidCore's blend/fillet_section/definition.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A straight-edge rolling-ball envelope whose radius varies linearly between the end planes.</summary>
public sealed class LinearRadiusRoundPatch
{
    internal LinearRadiusRoundPatch(BSplineSurface surface, ISurface3d support, LineSegment3d centerline,
        LineSegment3d firstRail, LineSegment3d secondRail, double startRadius, double endRadius)
    {
        Surface = surface;
        Support = support;
        Centerline = centerline;
        FirstRail = firstRail;
        SecondRail = secondRail;
        StartRadius = startRadius;
        EndRadius = endRadius;
    }

    /// <summary>Gets the exact rational envelope. U is distance along the sharp edge and V runs from the first rail to the second on [0, 1].</summary>
    public BSplineSurface Surface { get; }

    /// <summary>Gets the containing cone or cylinder. A slope below the cone type's angular resolution uses the exact spline.</summary>
    public ISurface3d Support { get; }

    /// <summary>Gets the segment between the ball centers at the two end stations.</summary>
    public LineSegment3d Centerline { get; }

    /// <summary>Gets the first planar contact line in increasing U order.</summary>
    public LineSegment3d FirstRail { get; }

    /// <summary>Gets the second planar contact line in increasing U order.</summary>
    public LineSegment3d SecondRail { get; }

    /// <summary>Gets the ball radius at the start station.</summary>
    public double StartRadius { get; }

    /// <summary>Gets the ball radius at the end station.</summary>
    public double EndRadius { get; }

    internal IBrepFaceLabel? Label => Support switch
    {
        CylinderSurface3d cylinder => new CylinderFaceLabel(cylinder.Frame, cylinder.Radius),
        ConeSurface3d cone => new ConeFaceLabel(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
        _ => null,
    };

    /// <summary>Creates an open sheet with the contact lines and planar ends, including a singular trim at a zero-radius end.</summary>
    public Brep ToBrep() => BrepPrimitives.CreateRoundEnvelopeSheet(Surface, Label);
}

public static partial class ExactRoundBuilder
{
    /// <summary>Rounds a single edge of a rectangular solid with a radius linear along that edge.</summary>
    /// <param name="body">The unrounded rectangular B-rep.</param>
    /// <param name="edge">The edge ID in the input snapshot.</param>
    /// <param name="startRadius">The model-space radius at the edge's start vertex. Zero closes the round at that vertex.</param>
    /// <param name="endRadius">The model-space radius at the edge's end vertex. Zero closes the round at that vertex.</param>
    /// <param name="rounded">The closed solid on success, with the original planar end supports.</param>
    /// <param name="tolerance">The finite positive model-space tolerance.</param>
    /// <returns>False for a nonrectangular body, insufficient trim clearance, or a degenerate envelope.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An edge ID or tolerance is invalid, or a radius is nonfinite or is neither zero nor greater than 1e-12.</exception>
    public static bool TryRoundEdge(Brep body, BrepEdgeId edge, double startRadius, double endRadius,
        [NotNullWhen(true)] out Brep? rounded, double tolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(body);
        if ((uint)edge.Index >= (uint)body.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        if (!(startRadius == 0 || startRadius > 1e-12 && double.IsFinite(startRadius)))
            throw new ArgumentOutOfRangeException(nameof(startRadius));
        if (!(endRadius == 0 || endRadius > 1e-12 && double.IsFinite(endRadius)))
            throw new ArgumentOutOfRangeException(nameof(endRadius));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        rounded = null;
        var minimum = Math.Min(startRadius, endRadius);
        if (Math.Max(startRadius, endRadius) <= tolerance || (minimum > 0 && minimum <= tolerance))
            return false;
        if (startRadius == endRadius)
            return TryRoundEdges(body, [edge], startRadius, out rounded, tolerance);

        Span<int> masks = stackalloc int[8];
        Span<BrepFaceId> faces = stackalloc BrepFaceId[6];
        try
        {
            if (!TryReadRoundBox(body, edge, tolerance, masks, faces, out var frame, out var size) ||
                !(Math.Min(size.X, size.Y) - Math.Max(startRadius, endRadius) > tolerance))
                return false;
            if (minimum == 0)
                return TryRoundEdgesWithLinearRadius(body, [new(edge, startRadius, endRadius)], out rounded, tolerance);
            var first = new PlanarSurface3d(frame.Origin, frame.YAxis, frame.ZAxis);
            var second = new PlanarSurface3d(frame.Origin, frame.ZAxis, frame.XAxis);
            if (!TryCreateLinearRadiusRound(new(first, startRadius), new(second, startRadius), frame.Origin,
                    frame.Origin.Along(frame.ZAxis, size.Z), endRadius, out var patch, tolerance))
                return false;
            var result = BrepPrimitives.CreateMixedBoxRounds(frame, size, [4, 0, 0, 0, 4, 0, 0, 0],
                [startRadius, 0, 0, 0, endRadius, 0, 0, 0], tolerance, patch.Surface, patch.Label);
            if (!result.IsManifoldSolid || result.Faces.Length != 7)
                return false;
            rounded = CopyRoundBoxMassAttributes(body, result, frame, size, faces, tolerance);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }

    /// <summary>Builds the exact linearly varying rolling-ball round between two intersecting planes.</summary>
    /// <param name="first">The first plane and the signed starting radius on its contact side.</param>
    /// <param name="second">The second plane and the signed starting radius of the same magnitude.</param>
    /// <param name="startHint">A point whose projection onto the sharp edge gives the first station.</param>
    /// <param name="endHint">A point whose projection onto the sharp edge gives the last station.</param>
    /// <param name="endRadius">The finite nonnegative ball radius at the last station.</param>
    /// <param name="patch">The exact envelope clipped by planes normal to the sharp edge at the two stations.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the interval and contact lines.</param>
    /// <returns>False when the planes, station interval, or projected envelope are degenerate.</returns>
    /// <exception cref="ArgumentException">A hint is nonfinite or the starting offsets do not have the same positive finite magnitude.</exception>
    /// <exception cref="ArgumentNullException">A support surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is nonpositive or nonfinite, or the final radius is negative or nonfinite.</exception>
    public static bool TryCreateLinearRadiusRound(RollingBallSupport first, RollingBallSupport second, Point3d startHint, Point3d endHint,
        double endRadius, [NotNullWhen(true)] out LinearRadiusRoundPatch? patch, double tolerance = 1e-8)
    {
        var startRadius = ValidateRoundOffsets(first, second, tolerance);
        if (!(endRadius >= 0 && double.IsFinite(endRadius)))
            throw new ArgumentOutOfRangeException(nameof(endRadius));
        if (!startHint.IsFinite || !endHint.IsFinite)
            throw new ArgumentException("Both station hints must be finite.");
        patch = null;
        if (!TryReadSupport(first, out var a) || !a.IsPlane || !TryReadSupport(second, out var b) || !b.IsPlane ||
            !TryReadSpine(a with { Offset = 0 }, b with { Offset = 0 }, startHint, out var sharp))
            return false;

        var signedLength = endHint.OffsetFrom(startHint).Dot(sharp.Direction);
        var length = Math.Abs(signedLength);
        if (!(length > tolerance && double.IsFinite(length)))
            return false;
        var direction = sharp.Direction.Scale(Math.Sign(signedLength));
        var inwardA = a.Direction.Scale(Math.Sign(a.Offset));
        var inwardB = b.Direction.Scale(Math.Sign(b.Offset));
        var opening = 1 + inwardA.Dot(inwardB);
        if (!(opening > AngularRoundoff))
            return false;
        var inward = inwardA.Add(inwardB).Divide(opening);
        var rate = (endRadius - startRadius) / length;
        var motion = direction.Add(inward.Scale(rate));
        if (!motion.TryNormalizeDirection(out var axis))
            return false;
        var tilt = rate / motion.Length;
        var smallCircle = Math.Sqrt((1 - tilt) * (1 + tilt));
        if (!(smallCircle > 0 && double.IsFinite(smallCircle)))
            return false;
        var tiltOffset = axis.Scale(tilt);
        var from = tiltOffset.Subtract(inwardA);
        var to = tiltOffset.Subtract(inwardB);
        var angle = Math.Atan2(axis.Dot(from.Cross(to)), from.Dot(to));
        if (!(Math.Abs(angle) > MinimumSectionAngle && Math.Abs(angle) < Math.PI - MinimumSectionAngle) ||
            !Frame3d.TryCreateFromStep(tiltOffset.Scale(-1).AsPoint(), axis.Scale(Math.Sign(angle)), from, out var sectionFrame))
            return false;

        var center0 = sharp.Origin.Along(inward, startRadius);
        var center1 = sharp.Origin.Along(direction, length).Along(inward, endRadius);
        if (!center0.IsFinite || !center1.IsFinite)
            return false;
        try
        {
            var section = new CircularArc3d(new(sectionFrame, smallCircle), 0, Math.Abs(angle)).ToBSplineCurve();
            var count = section.ControlPoints.Length;
            Span<Point3d> points = stackalloc Point3d[2 * count];
            Span<double> weights = stackalloc double[2 * count];
            for (var i = 0; i < count; i++)
            {
                // The generator through c + r n has derivative c' + r' n. Intersect it
                // with both end planes. The projective denominator is shared across them.
                var n = section.ControlPoints[i].OffsetFrom(default);
                var h = direction.Dot(n);
                var denominator = 1 + rate * h;
                if (!(denominator > AngularRoundoff && double.IsFinite(denominator)))
                    return false;
                var projected = n.Subtract(motion.Scale(h)).Divide(denominator);
                points[i] = center0.Along(projected, startRadius);
                points[count + i] = center1.Along(projected, endRadius);
                var weight = section.Weights[i] * denominator;
                if (!points[i].IsFinite || !points[count + i].IsFinite || !(weight > 0 && double.IsFinite(weight)))
                    return false;
                weights[i] = weights[count + i] = weight;
            }
            if (points[0] == points[count - 1] || (endRadius > 0 && points[count] == points[^1]) ||
                points[0] == points[count] || points[count - 1] == points[^1])
                return false;
            var surface = new BSplineSurface(1, section.Degree, points, [0, 0, length, length], section.Knots, weights);
            var firstRail = new LineSegment3d(points[0], points[count]);
            var secondRail = new LineSegment3d(points[count - 1], points[^1]);
            if (!(Math.Abs(a.Distance(firstRail.Start)) <= tolerance && Math.Abs(a.Distance(firstRail.End)) <= tolerance &&
                  Math.Abs(b.Distance(secondRail.Start)) <= tolerance && Math.Abs(b.Distance(secondRail.End)) <= tolerance))
                return false;
            var supportOrigin = center0.Along(tiltOffset, -startRadius);
            if (!Frame3d.TryCreateFromStep(supportOrigin, axis, from, out var supportFrame))
                return false;
            var halfAngle = Math.Atan2(tilt, smallCircle);
            ISurface3d support = rate == 0 ? new CylinderSurface3d(supportFrame, startRadius) :
                Math.Abs(halfAngle) >= 1e-12 ? new ConeSurface3d(supportFrame, startRadius * smallCircle, halfAngle) : surface;
            if (!ReferenceEquals(support, surface) && !surface.LiesOnAnalyticSupport(support))
                return false;
            patch = new(surface, support, new(center0, center1), firstRail, secondRail, startRadius, endRadius);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}
